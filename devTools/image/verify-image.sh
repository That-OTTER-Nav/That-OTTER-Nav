#!/usr/bin/env bash
# photonvision-vio: checks a mounted Orange Pi 5 root filesystem. Every check prints PASS or FAIL;
# exits non-zero if any fails.
#
#   verify-image.sh <root> [expected-jar] [boot]
#
# boot: the first partition, mounted, with cloud-init's settings for the first start.
set -uo pipefail
ROOT=${1:?root} JAR=${2:-} BOOT=${3:-}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
fails=0
check() { # check <description> <command...>
    local d=$1; shift
    if "$@" > /dev/null 2>&1; then echo "PASS  $d"; else echo "FAIL  $d"; fails=$((fails + 1)); fi
}
masked() { [ "$(readlink "$ROOT/etc/systemd/system/$1")" = /dev/null ]; }
not_enabled() { ! ls "$ROOT"/etc/systemd/system/*.wants/"$1" > /dev/null 2>&1; }
kver=$(ls "$ROOT/lib/modules" | head -1)

echo "-- board"
check "Ubuntu 24.04 base" grep -q 'VERSION_ID="24.04"' "$ROOT/etc/os-release"
check "kernel $kver is a Rockchip kernel" test -n "$(echo "$kver" | grep rockchip)"
check "Orange Pi 5 device tree present" test -f "$ROOT/lib/firmware/$kver/device-tree/rockchip/rk3588s-orangepi-5.dtb"
check "boot menu uses the device-tree directory (U-Boot picks the board's tree)" grep -q "fdtdir /lib/firmware/$kver/device-tree" "$ROOT/boot/extlinux/extlinux.conf"
check "installer present (ubuntu-rockchip-install, copies to NVMe)" test -x "$ROOT/usr/bin/ubuntu-rockchip-install"

echo "-- PhotonVision"
check "photonvision.service enabled" test -L "$ROOT/etc/systemd/system/multi-user.target.wants/photonvision.service"
check "photonvision.service may use all cores (AllowedCPUs=0-7)" grep -q '^AllowedCPUs=0-7' "$ROOT/etc/systemd/system/photonvision.service.d/cores.conf"
check "compute.json puts VIO on the fast cores, its searches on the small ones" grep -q '"vioCores": "big", "backgroundCores": "little"' "$ROOT/opt/photonvision/photonvision_config/compute.json"
check "Java 17 present" test -x "$ROOT/usr/lib/jvm/java-17-openjdk-arm64/bin/java"
if [ -n "$JAR" ]; then
    check "photonvision.jar is the fork's jar" cmp -s "$JAR" "$ROOT/opt/photonvision/photonvision.jar"
    check "image-version.json marks the fork" grep -q '"image_source": "photonvision-vio, from' "$ROOT/opt/photonvision/image-version.json"
    check "image-version.json records the commit" grep -qE '"commit_sha": "[0-9a-f]{40}"' "$ROOT/opt/photonvision/image-version.json"
    check "image-version.json has only PhotonVision's fields" test "$(grep -cE '^\s*"[a-z_]+":' "$ROOT/opt/photonvision/image-version.json")" -eq 5
fi

echo "-- hostname, login, banner"
check "hostname is thatotternav" grep -qx thatotternav "$ROOT/etc/hostname"
[ -z "$BOOT" ] || check "cloud-init sets the same hostname at the first start" grep -qx 'hostname: thatotternav' "$BOOT/user-data"
[ -z "$BOOT" ] || check "cloud-init adds no login at the first start" bash -c "! grep -q 'name: ubuntu' '$BOOT/user-data'"
check "login otter exists, with a password" grep -qE '^otter:\$6\$' "$ROOT/etc/shadow"
check "login otter may use sudo" grep -qE '^sudo:.*[:,]otter(,|$)' "$ROOT/etc/group"
check "home of otter exists" test -d "$ROOT/home/otter"
check "no login photon or pi" test -z "$(grep -E '^(photon|pi):' "$ROOT/etc/passwd" "$ROOT/etc/shadow" "$ROOT/etc/group" -h)"
check "SSH shows our banner" cmp -s "$HERE/issue.txt" "$ROOT/etc/issue.net"

echo "-- radios off"
check "Wi-Fi driver bcmdhd (AP6275P, as on the 5B) refused" grep -q '^install bcmdhd /bin/false' "$ROOT"/etc/modprobe.d/photonvision-vio-no-radio.conf
check "Wi-Fi driver brcmfmac refused" grep -q '^install brcmfmac /bin/false' "$ROOT"/etc/modprobe.d/photonvision-vio-no-radio.conf
check "Bluetooth (hci_uart, bluetooth) refused" grep -q '^install hci_uart /bin/false' "$ROOT"/etc/modprobe.d/photonvision-vio-no-radio.conf
check "kernel command line blacklists bcmdhd (boot now)" grep -q 'append .*modprobe.blacklist=.*bcmdhd' "$ROOT/boot/extlinux/extlinux.conf"
check "kernel command line blacklists bcmdhd (after kernel upgrades)" grep -q 'modprobe.blacklist=.*bcmdhd' "$ROOT/etc/kernel/cmdline"
check "rfkill starts radios blocked" grep -q 'default_state=0' "$ROOT/etc/modprobe.d/rfkill.conf"
for svc in wpa_supplicant.service bluetooth.service ap6275p-bluetooth.service; do
    check "$svc masked" masked "$svc"
    check "$svc not enabled" not_enabled "$svc"
done
check "NetworkManager ignores Wi-Fi" grep -q 'unmanaged-devices=type:wifi' "$ROOT/etc/NetworkManager/conf.d/photonvision-vio-no-wifi.conf"

echo "-- $fails failure(s)"
[ "$fails" -eq 0 ]
