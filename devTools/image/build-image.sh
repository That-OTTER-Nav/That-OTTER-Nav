#!/usr/bin/env bash
# photonvision-vio: builds the fork's Orange Pi 5B image from PhotonVision's released image.
#
#   devTools/image/build-image.sh <photonvision_opi5b.img.xz> [jar] [output.img.xz]
#
# Takes PhotonVision's Orange Pi 5B release image (built by PhotonVision/photon-image-modifier from
# Ubuntu 24.04 for Rockchip), swaps in the fork's arm64 jar and turns the radios off
# (customize-opi5b.sh), then checks the result (verify-image.sh). Runs in a privileged Docker
# container that loop-mounts the image; works from Git Bash or WSL with Docker Desktop, or Linux.
#
# jar defaults to the newest build/linux-tests/arm64/photonvision-*-linuxarm64.jar, which
#   devTools/testing/linux/run.sh arm64 smoketest
# builds. Output defaults to build/os-images/photonvision-vio_opi5b.img.xz.
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
BASE=${1:?usage: build-image.sh <photonvision_opi5b.img.xz> [jar] [output.img.xz]}
JAR=${2:-$(ls -t "$REPO"/build/linux-tests/arm64/photonvision-*-linuxarm64.jar 2> /dev/null | head -1 || true)}
OUT=${3:-$REPO/build/os-images/photonvision-vio_opi5b.img.xz}
[ -f "$BASE" ] || { echo "no base image: $BASE" >&2; exit 2; }
[ -f "$JAR" ] || { echo "no linuxarm64 jar; build one with devTools/testing/linux/run.sh arm64 smoketest" >&2; exit 2; }
if ! unzip -l "$JAR" 2> /dev/null | grep -c " web/index.html$" > /dev/null; then
    echo "$JAR has no web UI. Build it on the host (./gradlew photon-server:buildAndCopyUI), then" >&2
    echo "rebuild the jar (devTools/testing/linux/run.sh arm64 smoketest)." >&2
    exit 2
fi
VERSION=$(basename "$JAR" | sed -E 's/^photonvision-(.*)-linuxarm64\.jar$/\1/')

# Before MSYS_NO_PATHCONV: Windows git needs Git Bash to translate the /f/... path.
COMMIT_SHA=$(git -C "$REPO" rev-parse HEAD 2> /dev/null || echo unknown)
export MSYS_NO_PATHCONV=1
win() { if command -v cygpath > /dev/null; then cygpath -m "$1"; else echo "$1"; fi; }
mkdir -p "$(dirname "$OUT")"
BASE_DIR=$(cd "$(dirname "$BASE")" && pwd); OUT_DIR=$(cd "$(dirname "$OUT")" && pwd)
JAR_DIR=$(cd "$(dirname "$JAR")" && pwd)

docker run --rm --privileged -e COMMIT_SHA="$COMMIT_SHA" \
    -v "$(win "$BASE_DIR"):/base" -v "$(win "$OUT_DIR"):/out" -v "$(win "$JAR_DIR"):/jar:ro" \
    -v "$(win "$HERE"):/tools:ro" \
    ubuntu:24.04 bash -euo pipefail -c "
        apt-get update -qq > /dev/null && apt-get install -y -qq --no-install-recommends xz-utils fdisk > /dev/null
        base=/base/$(basename "$BASE"); raw=\${base%.xz}
        [ -f \"\$raw\" ] || { echo '== decompressing base image'; xz -dkT0 \"\$base\"; }
        img=/out/$(basename "${OUT%.xz}")
        cp --sparse=always \"\$raw\" \"\$img\"
        # The root filesystem is the largest partition.
        start=\$(sfdisk -d \"\$img\" | awk -F'[=,]' '/start=/{gsub(/ /,\"\",\$2); gsub(/ /,\"\",\$4); if (\$4+0 > max) {max=\$4+0; s=\$2}} END{print s}')
        mkdir -p /r && mount -o loop,offset=\$((start * 512)) \"\$img\" /r
        trap 'umount /r 2> /dev/null || true' EXIT
        echo '== base image, before changes:'
        bash /tools/verify-image.sh /r | grep FAIL || true
        bash /tools/customize-opi5b.sh /r /jar/$(basename "$JAR") '$VERSION' '$(basename "$BASE")'
        echo '== result:'
        bash /tools/verify-image.sh /r /jar/$(basename "$JAR") | tee /out/verify-opi5b.txt
        umount /r; trap - EXIT
        echo '== compressing'
        rm -f \"\$img.xz\"; xz -T0 -6 \"\$img\"
        ls -la \"\$img.xz\"
    "
echo "== image: $OUT"
