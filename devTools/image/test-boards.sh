#!/usr/bin/env bash
# Tests our program on the real images of the supported boards, under ARM emulation.
#
#   devTools/image/test-boards.sh <folder with base images> <that-otter-nav-...-linuxarm64.jar> [board...]
#
# For each board in boards.txt (all, or the ones named) it takes a copy of PhotonVision's base image,
# installs our program with scripts/armrunner.sh as build.yml does, and checks it with test-board.sh:
# self-test, logins over SSH, the program started with the image's own service command, its web page
# and, if DATASET is a recording in the EuRoC layout, VIO. The base images are only read.
#
# The programs run on each board's own system and processor type. Its kernel, start-up, cameras,
# GPU and NPU are not emulated.
#
# Needs Docker with arm64 emulation, on Linux or WSL. Results go to build/board-tests/. Environment:
# JOBS (boards at the same time, default 3), DATASET.
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
usage="usage: test-boards.sh <folder with base images> <that-otter-nav-...-linuxarm64.jar> [board...]"
IMAGES=$(realpath "${1:?$usage}") JAR=$(realpath "${2:?$usage}"); shift 2
OUT=$REPO/build/board-tests
mkdir -p "$OUT"
[ -f "$JAR" ] || { echo "no jar: $JAR" >&2; exit 2; }

docker build -q -t that-otter-nav-board-test - > /dev/null << 'DOCKER'
FROM ubuntu:24.04
RUN apt-get update -qq && apt-get install -y -qq --no-install-recommends \
    xz-utils fdisk gdisk parted e2fsprogs openssh-client sshpass curl python3-websocket python3-msgpack
DOCKER

test_one() {
    read -r name image platform cpu root free <<< "$1"
    local log=$OUT/$name.log t0=$SECONDS
    if docker run --rm --privileged --hostname thatotternav \
        -v "$IMAGES:/images:ro" -v "$REPO:/repo:ro" -v "$JAR:/jar/$(basename "$JAR"):ro" \
        ${DATASET:+-v "$DATASET:/dataset:ro"} \
        that-otter-nav-board-test bash /repo/devTools/image/test-board.sh \
        "$name" "$image" "$platform" "$cpu" "$root" "$free" > "$log" 2>&1; then r=PASS; else r=FAIL; fi
    echo "$r  $name ($((SECONDS - t0)) s)"
    grep '^FAIL' "$log" | sed 's/^/        /' || true
    [ $r = PASS ]
}
export -f test_one; export IMAGES REPO JAR OUT DATASET="${DATASET:-}"

grep -v '^#' "$HERE/boards.txt" | tr -d '\r' \
    | { if [ $# -gt 0 ]; then grep -E "^($(IFS='|'; echo "$*")) "; else cat; fi; } \
    | xargs -P "${JOBS:-3}" -d '\n' -I{} bash -c 'test_one "$1"' _ {}
