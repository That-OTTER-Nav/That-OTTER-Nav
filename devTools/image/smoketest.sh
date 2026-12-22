#!/usr/bin/env bash
# photonvision-vio: emulated smoketest of an Orange Pi image, like upstream CI's photon-image-runner
# step: runs the image's own Java and jar under QEMU, plus checks that need the image's own tools.
#
#   devTools/image/smoketest.sh <image.img.xz|image.img> [platform]
#
# 1. Loop-mounts the root partition (privileged helper container) and imports it as a linux/arm64
#    Docker image.
# 2. In it: `java -jar /opt/photonvision/photonvision.jar --smoketest --platform=<platform>`
#    (default LINUX_RK3588_64), and asks the image's own modprobe what loading the radio drivers
#    would do (expects the fork's refusal).
set -euo pipefail
IMG=${1:?usage: smoketest.sh <image.img.xz|image.img> [platform]}
PLATFORM=${2:-LINUX_RK3588_64}
export MSYS_NO_PATHCONV=1
win() { if command -v cygpath > /dev/null; then cygpath -m "$1"; else echo "$1"; fi; }
DIR=$(cd "$(dirname "$IMG")" && pwd); NAME=$(basename "$IMG")
TAG="photonvision-vio-image:$(echo "${NAME%%.img*}" | tr -c 'a-zA-Z0-9_.\n-' '_')"
LOG="$DIR/smoketest-${NAME%%.img*}.log"

echo "== importing root filesystem of $NAME as $TAG"
docker run --rm --privileged -v "$(win "$DIR"):/img" ubuntu:24.04 bash -euo pipefail -c "
    apt-get update -qq > /dev/null && apt-get install -y -qq --no-install-recommends xz-utils fdisk > /dev/null
    img=/img/$NAME
    case \$img in *.xz) [ -f \"\${img%.xz}\" ] || xz -dkT0 \"\$img\"; img=\${img%.xz} ;; esac
    start=\$(sfdisk -d \"\$img\" | awk -F'[=,]' '/start=/{gsub(/ /,\"\",\$2); gsub(/ /,\"\",\$4); if (\$4+0 > max) {max=\$4+0; s=\$2}} END{print s}')
    mkdir -p /r && mount -o ro,loop,offset=\$((start * 512)) \"\$img\" /r
    tar -C /r --numeric-owner -cf /img/.rootfs.tar .
    umount /r
" > /dev/null
docker rmi -f "$TAG" > /dev/null 2>&1 || true
docker import --platform linux/arm64 "$(win "$DIR")/.rootfs.tar" "$TAG" > /dev/null
rm -f "$DIR/.rootfs.tar"

echo "== smoketest in $TAG (QEMU)"
docker run --rm --platform linux/arm64 "$TAG" /bin/bash -c "
    kver=\$(ls /lib/modules | head -1)
    echo \"-- modprobe -n -v bcmdhd (kernel \$kver):\"; modprobe -S \"\$kver\" -n -v bcmdhd 2>&1
    echo \"-- modprobe -n -v hci_uart:\"; modprobe -S \"\$kver\" -n -v hci_uart 2>&1
    echo '-- photonvision:'
    cd /opt/photonvision && java -jar photonvision.jar --smoketest --platform=$PLATFORM 2>&1
" 2>&1 | tee "$LOG"
fail=0
grep -q "smoketest complete" "$LOG" || { echo "== FAIL: PhotonVision didn't finish its smoketest"; fail=1; }
if grep -q "OsImageData.*ERROR\|ERROR.*OsImageData" "$LOG"; then echo "== FAIL: PhotonVision couldn't read image-version.json"; fail=1; fi
if [ -z "${ALLOW_RADIO:-}" ] && grep -E "^insmod .*/(wireless|bluetooth)/" "$LOG"; then
    echo "== FAIL: radio modules above would load (set ALLOW_RADIO=1 for a stock image)"; fail=1
fi
[ $fail -eq 0 ] || exit 1
echo "== PASS (log: $LOG)"
