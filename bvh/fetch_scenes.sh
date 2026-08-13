#!/usr/bin/env bash
# Fetch the study's scenes into bvh/assets/ (gitignored).
#
# The URLs and checksums are tracked; the bytes are not. Roughly 26 MB of OBJ,
# which has no business being in a repo whose deliverable is a bitstream.
#
# Both scenes are all-triangle already, so the loader's fan triangulation is
# exercised only by whatever gets dropped in here later.
#
#   bvh/fetch_scenes.sh          # fetch anything missing, verify everything
#
# Re-running is cheap: a file that already matches its checksum is not
# re-downloaded. A file that exists and does NOT match is an error, not a
# silent re-fetch -- a scene changing under a published nodes-per-ray number
# is exactly the kind of thing that should stop the script.

set -euo pipefail

ASSETS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/assets"
mkdir -p "$ASSETS"

# name | sha256 | triangles | url
SCENES=(
  "sponza.obj|ec7b65b793692db211e3011d71f8b02f3d3b57ec5c7da90e5805360ce44f452b|262267|https://raw.githubusercontent.com/jimmiebergmann/Sponza/master/sponza.obj"
  "bunny.obj|1eb35d1e21ce99e5ce911353b6be278990713448dd9e8f5c9387f9de39b32205|69451|https://raw.githubusercontent.com/alecjacobson/common-3d-test-models/master/data/stanford-bunny.obj"
)

fail=0
for entry in "${SCENES[@]}"; do
    IFS='|' read -r name want tris url <<< "$entry"
    path="$ASSETS/$name"

    if [[ -f "$path" ]]; then
        got=$(sha256sum "$path" | cut -d' ' -f1)
        if [[ "$got" == "$want" ]]; then
            printf '  ok       %-12s (%s tri, cached)\n' "$name" "$tris"
            continue
        fi
        printf '  MISMATCH %-12s\n           have %s\n           want %s\n' "$name" "$got" "$want" >&2
        printf '           delete it and re-run if you meant to replace the scene\n' >&2
        fail=1
        continue
    fi

    printf '  fetch    %-12s (%s tri) ...\n' "$name" "$tris"
    if ! curl -sSL --max-time 300 -o "$path.part" "$url"; then
        printf '  FAILED   %-12s download\n' "$name" >&2
        rm -f "$path.part"
        fail=1
        continue
    fi

    got=$(sha256sum "$path.part" | cut -d' ' -f1)
    if [[ "$got" != "$want" ]]; then
        printf '  BAD SUM  %-12s\n           got  %s\n           want %s\n' "$name" "$got" "$want" >&2
        rm -f "$path.part"
        fail=1
        continue
    fi
    mv "$path.part" "$path"
    printf '  ok       %-12s\n' "$name"
done

exit "$fail"
