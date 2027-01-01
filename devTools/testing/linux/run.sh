#!/usr/bin/env bash
# photonvision-vio: run the test suites in Linux containers. Works from WSL2 or Git Bash with
# Docker Desktop (WSL2 backend), or any Linux host with Docker.
#
#   devTools/testing/linux/run.sh [amd64|arm64] [java] [cpp] [python] [smoketest]
#
# amd64 runs natively. arm64 runs under QEMU user-mode emulation (binfmt; Docker Desktop
# registers it) and is functional only: expect it to be 10-50x slower.
# Results go to build/linux-tests/<platform>/ (summary.txt, per-suite logs, JUnit XML, coverage).
# Environment: JAVA_TASKS replaces the Gradle tasks of the java suite; SMOKE_PLATFORM sets the
# smoketest's --platform (default LINUX_RK3588_64 on arm64, auto-detect on amd64); QEMU_CPU sets
# the emulated CPU on arm64 (default cortex-a76, the Orange Pi 5's big cores). GRADLE_HOME_MOUNT is
# a folder to use as Gradle's home instead of the Docker volume.
set -euo pipefail

PLATFORM=${1:-amd64}
shift || true
case "$PLATFORM" in amd64 | arm64) ;; *) echo "platform must be amd64 or arm64" >&2; exit 2 ;; esac

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
OUT="$REPO/build/linux-tests/$PLATFORM"
IMAGE="photonvision-vio-test:$PLATFORM"
mkdir -p "$OUT"

# Git Bash would rewrite the container-side paths below; turn that off.
export MSYS_NO_PATHCONV=1
# Docker needs a Windows-style path for bind mounts from Git Bash.
if command -v cygpath > /dev/null; then
    REPO_MOUNT=$(cygpath -m "$REPO"); OUT_MOUNT=$(cygpath -m "$OUT"); CONTEXT=$(cygpath -m "$HERE")
else
    REPO_MOUNT=$REPO; OUT_MOUNT=$OUT; CONTEXT=$HERE
fi

# QEMU's default CPU has SVE and SME, which the RK3588S lacks, and NumPy's OpenBLAS returns wrong
# matrix products on its emulated SME.
CPU_ARGS=()
[ "$PLATFORM" = arm64 ] && CPU_ARGS=(-e "QEMU_CPU=${QEMU_CPU:-cortex-a76}")

docker build --platform "linux/$PLATFORM" -t "$IMAGE" "$CONTEXT"
docker run --rm --platform "linux/$PLATFORM" \
    -v "$REPO_MOUNT:/src:ro" \
    -v "$OUT_MOUNT:/out" \
    -v "photonvision-vio-work-$PLATFORM:/work" \
    -v "${GRADLE_HOME_MOUNT:-photonvision-vio-gradle-$PLATFORM}:/root/.gradle" \
    ${CPU_ARGS[@]+"${CPU_ARGS[@]}"} \
    ${SMOKE_PLATFORM+-e SMOKE_PLATFORM="$SMOKE_PLATFORM"} \
    ${JAVA_TASKS+-e JAVA_TASKS="$JAVA_TASKS"} \
    "$IMAGE" bash /src/devTools/testing/linux/in-container.sh "$@"
