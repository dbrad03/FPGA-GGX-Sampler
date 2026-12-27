#!/bin/bash
# Copies the path tracer to the board and runs something there. Stops at the first
# problem, and runs nothing unless every file arrived whole: the board once lost power
# halfway through a copy and came back with a damaged bitstream.
#
#   sw/pt_deploy.sh USER@BOARD NAME check pt/out/check.npz [ROUNDS [MHZ]]    against the simulation
#   sw/pt_deploy.sh USER@BOARD NAME serve [MHZ]                             for pt/view.py
#
# NAME is a bitstream in deploy/. Loading it replaces whatever the PL holds: look first
# whether anyone is using the board. sudo's password comes from ZYBO_PW in ~/.zybo_env.
set -euo pipefail
[ $# -ge 3 ] || { sed -n '2,12p' "$0"; exit 2; }
host=$1 name=$2 what=$3; shift 3
cd "$(dirname "$0")/.."
files=(sw/pt_server.py sw/pt_check.py pt/board.py "deploy/$name.bit" "deploy/$name.hwh" "deploy/$name.json")
opts=(-o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
case $what in
  check) [ -f "$1" ] || { echo "no $1"; exit 2; }; run="sw/pt_check.py run deploy/$name.bit /dev/shm/pt_check.npz ${2:-3} ${3:-}"; limit=200 ;;
  serve) run="sw/pt_server.py deploy/$name.bit ${1:-}"; limit=0 ;;
  *) echo "check or serve"; exit 2 ;;
esac
boot() { ssh "${opts[@]}" "$host" cat /proc/sys/kernel/random/boot_id; }
before=$(boot)
sums=$(sha256sum "${files[@]}")
tar c "${files[@]}" | ssh "${opts[@]}" "$host" 'mkdir -p ptracer && tar x -C ptracer && sync'
[ "$what" = check ] && { scp -q "${opts[@]}" "$1" "$host:/dev/shm/pt_check.npz"; sums+=$'\n'"$(sha256sum < "$1" | cut -d' ' -f1)  /dev/shm/pt_check.npz"; }
ssh "${opts[@]}" "$host" 'cd ptracer && sha256sum -c --quiet' <<< "$sums"
[ "$(boot)" = "$before" ] || { echo "the board restarted during the copy; nothing was loaded"; exit 1; }
echo "copied and checked; loading $name"
. ~/.zybo_env
ssh "${opts[@]}" "$host" "cd ptracer && sudo -S -p '' bash -c '
  [ \"\$(cat /proc/sys/kernel/random/boot_id)\" = $before ] || { echo restarted, not loading; exit 1; }
  . /etc/profile.d/xrt_setup.sh; exec timeout $limit /usr/local/share/pynq-venv/bin/python3 -u $run'" <<< "$ZYBO_PW"
