#!/usr/bin/env python3
"""A rehearsal of sw/pt_deploy.sh on this PC: python sim/test_pt_deploy.py

The board is a real sshd on localhost whose commands run in a namespace with their own home,
/dev/shm and boot id, a sudo that wants a made-up password, and a pretend PYNQ that answers
the check with what the simulation found (pt/out/check.npz). Then things go wrong on it.
The password file of the real board is not read.
"""
import getpass
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

proj = Path(__file__).resolve().parent.parent
SCRIPT = os.environ.get("SCRIPT", str(proj / "sw/pt_deploy.sh"))
PASSWORD = "not the real one"

PYNQ = '''
import atexit, os, time
import numpy as np
from types import SimpleNamespace
BOARD = os.environ["PRETEND"]
def log(*a): print(*a, file=open(BOARD + "/log", "a"))
buffers, tracer = {}, []
atexit.register(lambda: log("left", "busy" if tracer and tracer[0][0] & 1 else "idle"))

class Buffer(np.ndarray):
    def flush(self): pass
    def invalidate(self): pass

def allocate(shape, dtype, cacheable):
    b = np.zeros(shape, dtype).view(Buffer)
    b.device_address = 0x10000000 + len(buffers) * 0x1000000
    buffers[b.device_address] = b
    return b

class Registers(dict):
    def __init__(self):
        self.until, self.runs = 0, 0
        path = "/dev/shm/pt_check.npz"
        self.data = np.load(path) if os.path.exists(path) else None
    def __getitem__(self, i): return {0: int(time.monotonic() < self.until), 1: 2700000, 2: 230400, 6: 0x50543031}[i]
    def __setitem__(self, i, v):
        dict.__setitem__(self, i, int(v))
        if i: return
        self.until = time.monotonic() + .015
        if self.data is None: return
        n = self.runs % int(self.data["frames"]); self.runs += 1
        buffers[self.get(3)][:] = self.data[f"state_{n}"]
        buffers[self.get(4)].view("<u4")[:] = self.data[f"picture_{n}"]
        if os.path.exists(BOARD + "/one_wrong") and self.runs == 2: buffers[self.get(4)][400] ^= 1

class Clocks: fclk0_mhz = 60.
class Overlay:
    def __init__(self, bit, download=True):
        assert os.path.getsize(bit) > 1e6
        self.clock_dict = {0: {"enable": 1, "divisor0": 6, "divisor1": 1}}
    def download(self):
        Clocks.fclk0_mhz = 1000 / self.clock_dict[0]["divisor0"]
        log(f"loaded at {Clocks.fclk0_mhz:.0f} MHz")
        tracer.append(Registers())
        self.pt_0 = SimpleNamespace(mmio=SimpleNamespace(array=tracer[0]))
'''

SUDO = '''#!/bin/bash
[ "$1 $2 $3" = "-S -p " ] || { echo "sudo: $*" >&2; exit 1; }
IFS= read -r given
[ "$given" = "$PRETEND_PASSWORD" ] || { echo "sudo: wrong password" >&2; exit 1; }
shift 3; exec "$@"
'''

TAR = '''#!/bin/bash
# the board's side of the copy, and what may befall it
/usr/bin/tar "$@" --no-same-owner; r=$?        # the namespace makes us root, the board does not
case "$(cat $PRETEND/trouble 2>/dev/null)" in
  damaged) truncate -s 2000000 ptracer/deploy/pt_166.bit ;;
  cut)     truncate -s 2000000 ptracer/deploy/pt_166.bit; kill -9 $(cat $PRETEND/session); sleep 5 ;;
  restart) echo second-boot > $PRETEND/boot ;;
esac
exit $r
'''

SESSION = '''#!/bin/bash
# what sshd runs for every command
export PRETEND={d}/board PRETEND_PASSWORD='{password}'
echo $PPID > $PRETEND/session
export HOME=$PRETEND/home COMMAND="$SSH_ORIGINAL_COMMAND"
exec unshare -rm bash -c '
  mount --bind $PRETEND/shm /dev/shm
  mount --bind $PRETEND/boot /proc/sys/kernel/random/boot_id
  mount -t tmpfs t /etc/profile.d && echo "export XRT=1" > /etc/profile.d/xrt_setup.sh
  mount -t tmpfs t /usr/local/share && mkdir -p /usr/local/share/pynq-venv/bin
  printf "#!/bin/bash\\n[ -n \\"\\$XRT\\" ] || exit 9\\nPYTHONPATH=$PRETEND/lib exec {python} \\"\\$@\\"\\n" > /usr/local/share/pynq-venv/bin/python3
  chmod +x /usr/local/share/pynq-venv/bin/python3
  export PATH=$PRETEND/bin:/usr/bin:/bin; cd $HOME
  case "$COMMAND" in *sftp*) exec /usr/lib/openssh/sftp-server ;; *) exec bash -c "$COMMAND" ;; esac'
'''


def main():
    d = Path(tempfile.mkdtemp())
    board, pc = d / "board", d / "pc"
    for p in "home", "shm", "bin", "lib": (board / p).mkdir(parents=True)
    (pc / "bin").mkdir(parents=True)
    def tool(path, text): path.write_text(text); path.chmod(0o755)
    tool(board / "bin/sudo", SUDO); tool(board / "bin/tar", TAR); (board / "lib/pynq.py").write_text(PYNQ)
    tool(d / "session", SESSION.replace("{d}", str(d)).replace("{password}", PASSWORD).replace("{python}", sys.executable))
    for k in "host", "me": subprocess.run(["/usr/bin/ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-f", d / k], check=True)
    with socket.create_server(("127.0.0.1", 0)) as s: port = s.getsockname()[1]
    (d / "sshd").write_text(f"ListenAddress 127.0.0.1\nPort {port}\nHostKey {d}/host\nAuthorizedKeysFile {d}/me.pub\nStrictModes no\nUsePAM no\nPasswordAuthentication no\n"
                            f"PidFile none\nForceCommand {d}/session\nSubsystem sftp internal-sftp\n")
    (d / "ssh").write_text(f"Host board\n  HostName 127.0.0.1\n  Port {port}\n  User {getpass.getuser()}\n  IdentityFile {d}/me\n  IdentitiesOnly yes\n  StrictHostKeyChecking no\n  UserKnownHostsFile {d}/known\n  LogLevel ERROR\n")
    for k in "ssh", "scp": tool(pc / "bin" / k, f'#!/bin/bash\nexec /usr/bin/{k} -F {d}/ssh "$@"\n')
    sshd = subprocess.Popen(["/usr/sbin/sshd", "-D", "-e", "-f", d / "sshd"], stderr=open(d / "sshd.log", "w"))
    env = {**os.environ, "HOME": str(pc), "PATH": f"{pc}/bin:/usr/bin:/bin"}
    env.pop("LD_PRELOAD", None)

    def reset(trouble="", password=PASSWORD):
        subprocess.run(["rm", "-rf", board / "home/ptracer", board / "log", board / "one_wrong", board / "shm/pt_check.npz"])
        (board / "boot").write_text("first-boot\n"); (board / "trouble").write_text(trouble)
        (pc / ".zybo_env").write_text(f"ZYBO_PW='{password}'\n")

    def start(*args): return subprocess.Popen(["bash", SCRIPT, "board", "pt_166", *args], env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)

    def log(): return (board / "log").read_text().split("\n")[:-1] if (board / "log").exists() else []

    def servers(): return subprocess.run(["pgrep", "-f", "pt_server.py deploy/pt_166.bit"], capture_output=True, text=True).stdout.split()

    failed = []

    def expect(name, ok, seen):
        print(("ok      " if ok else "WRONG   ") + name, flush=True)
        if not ok: failed.append(name); print("        " + "\n        ".join(str(seen).strip().split("\n")[-6:]))

    check = "check", str(proj / "pt/out/check.npz")
    try:
        time.sleep(.5)
        for name, args, trouble, password, code, says, loads in (
                ("a check at 50 MHz", (*check, "2", "50"), "", PASSWORD, 0, "agree on every pixel", ["loaded at 50 MHz", "left idle"]),
                ("a check at full speed", (*check, "1"), "", PASSWORD, 0, "agree on every pixel", ["loaded at 167 MHz", "left idle"]),
                ("one wrong pixel is reported", (*check, "1"), "one_wrong", PASSWORD, 1, "1 PIXELS WRONG", ["loaded at 167 MHz", "left idle"]),
                ("a damaged file: nothing loaded", check, "damaged", PASSWORD, 1, "FAILED", []),
                ("the link breaks during the copy: nothing loaded", check, "cut", PASSWORD, 1, "", []),
                ("a restart during the copy: nothing loaded", check, "restart", PASSWORD, 1, "restarted during the copy", []),
                ("a wrong password: nothing loaded", check, "", "guess", 1, "wrong password", []),
                ("no such bitstream file to check", ("check", "nowhere.npz"), "", PASSWORD, 1, "no nowhere.npz", [])):
            reset(trouble, password)
            if trouble == "one_wrong": (board / "one_wrong").touch()
            p = start(*args); out = p.communicate(timeout=90)[0]
            expect(name, bool(p.returncode) == bool(code) and says in out and log() == loads, f"exit {p.returncode}, {log()}\n{out}")

        # restarts after the last look, before the load: sudo is where the script looks again
        reset(); tool(board / "bin/sudo", SUDO.replace("shift 3;", "echo second-boot > $PRETEND/boot; shift 3;"))
        p = start(*check); out = p.communicate(timeout=90)[0]
        expect("a restart just before the load: nothing loaded", p.returncode and "restarted, not loading" in out and not log(), f"{log()}\n{out}")
        tool(board / "bin/sudo", SUDO)

        for name, stop in (("a second run is refused; Ctrl-C ends the server on the board, between frames", lambda p: os.killpg(p.pid, signal.SIGINT)),
                           ("so does the PC going away", lambda p: os.killpg(p.pid, signal.SIGKILL))):
            reset(); p = start("serve", "100")
            until = time.monotonic() + 30
            while not log() and time.monotonic() < until: time.sleep(.1)
            time.sleep(1)
            up = len(servers()) > 0
            if not up: expect(name, False, f"no server; exit {p.poll()}"); continue
            with socket.create_connection(("127.0.0.1", 5170), 5) as link:        # a viewer, so that frames are running
                sys.path[:0] = [str(proj / "pt")]
                import json, struct
                from board import MESSAGE, SCENE, VIEW, VIEW_TAIL
                about = json.dumps({"order": [0, 0, 40, 360, 222, 23]}).encode()
                link.sendall(MESSAGE.pack(SCENE, len(about)) + about + MESSAGE.pack(VIEW, 128 + VIEW_TAIL.size) + bytes(128) + VIEW_TAIL.pack(0, 16., bytes(16)))
                got = len(link.recv(1 << 16)) > 0
                second = start(*check); told = second.communicate(timeout=60)[0]
                twice = second.returncode and "already running" in told and len(log()) == 1
                stop(p); p.wait(20); time.sleep(3)
            left = servers()
            expect(name, up and got and twice and not left and log() == ["loaded at 100 MHz", "left idle"], f"up {up}, pictures {got}, second run refused {twice}, still running {left}, {log()}\n{p.stdout.read() if not left else ''}")
            for pid in left: os.kill(int(pid), signal.SIGKILL)                    # ours: this PC runs no other
    finally:
        sshd.terminate()
        sshd.wait()
        subprocess.run(["rm", "-rf", d])
    if failed: raise SystemExit(f"{len(failed)} of the rehearsals went wrong")
    print("the script does what it should")


if __name__ == "__main__":
    main()
