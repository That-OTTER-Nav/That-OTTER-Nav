#!/usr/bin/env bash
# photonvision-vio: emulated smoketest of a PhotonVision OS image, like upstream CI's
# photon-image-runner step, without loop devices or privileged containers.
#
#   devTools/testing/linux/image-smoketest.sh <image.img.xz|image.img> [platform] [jar]
#
# 1. Decompresses the image (cached next to it) and extracts the root partition's files with 7-Zip
#    in a helper container.
# 2. Imports that root filesystem as a linux/arm64 Docker image.
# 3. Runs `java -jar <jar> --smoketest --platform=<platform>` inside it under QEMU, with the
#    image's own Java and libraries.
#
# platform defaults to LINUX_RK3588_64 (Orange Pi 5 family). jar defaults to the newest
# photon-server/build/libs/photonvision-*-linuxarm64.jar (build it with
# `./gradlew photon-server:shadowJar -PArchOverride=linuxarm64`, or let the arm64 container run's
# smoketest suite build one).
set -euo pipefail

IMG=${1:?usage: image-smoketest.sh <image.img.xz|image.img> [platform] [jar]}
PLATFORM=${2:-LINUX_RK3588_64}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
JAR=${3:-$(ls -t "$REPO"/photon-server/build/libs/photonvision-*-linuxarm64.jar 2> /dev/null | head -1 || true)}
[ -f "$JAR" ] || { echo "no linuxarm64 jar found; pass one as the third argument" >&2; exit 2; }

export MSYS_NO_PATHCONV=1
win() { if command -v cygpath > /dev/null; then cygpath -m "$1"; else echo "$1"; fi; }

IMG_DIR=$(cd "$(dirname "$IMG")" && pwd)
IMG_NAME=$(basename "$IMG")
TAG="photonvision-vio-image:$(echo "${IMG_NAME%%.img*}" | tr -c 'a-zA-Z0-9_.-\n' '_')"
JAR_DIR=$(cd "$(dirname "$JAR")" && pwd)
JAR_NAME=$(basename "$JAR")

if ! docker image inspect "$TAG" > /dev/null 2>&1; then
    echo "== extracting root filesystem from $IMG_NAME"
    docker run --rm -v "$(win "$IMG_DIR"):/img" ubuntu:24.04 bash -euo pipefail -c "
        apt-get update -qq && apt-get install -y -qq --no-install-recommends xz-utils 7zip fdisk > /dev/null
        cd /img
        raw='${IMG_NAME%.xz}'
        [ -f \"\$raw\" ] || xz -dkT0 '$IMG_NAME'
        # The root filesystem is the largest Linux partition.
        read -r start sectors < <(sfdisk -d \"\$raw\" | awk -F'[=,]' '/start=/{s=\$2; z=\$4; gsub(/ /,\"\",s); gsub(/ /,\"\",z); if (z+0 > max) {max=z+0; best=s\" \"z}} END{print best}')
        dd if=\"\$raw\" of=/tmp/root.ext4 bs=512 skip=\"\$start\" count=\"\$sectors\" status=none
        mkdir -p /tmp/root && cd /tmp/root && 7zz x -y -bso0 -bsp0 /tmp/root.ext4 || true
        rm -rf /tmp/root/'[SYS]' /tmp/root/lost+found
        tar -C /tmp/root --numeric-owner -cf /img/rootfs.tar .
    "
    docker import --platform linux/arm64 "$(win "$IMG_DIR")/rootfs.tar" "$TAG"
    rm -f "$IMG_DIR/rootfs.tar"
fi

echo "== smoketest: $JAR_NAME --platform=$PLATFORM in $TAG"
docker run --rm --platform linux/arm64 -v "$(win "$JAR_DIR"):/jar:ro" "$TAG" \
    /bin/bash -c "cd /tmp && java -jar /jar/$JAR_NAME --smoketest --platform=$PLATFORM" 2>&1 | tee "$IMG_DIR/smoketest-${IMG_NAME%%.img*}.log"
grep -q "smoketest complete" "$IMG_DIR/smoketest-${IMG_NAME%%.img*}.log"
echo "== PASS"
