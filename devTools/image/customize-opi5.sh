#!/usr/bin/env bash
# photonvision-vio: customizes a mounted PhotonVision Orange Pi 5 root filesystem.
#
#   customize-opi5.sh <root> <jar> <version> <base-image-name>
#
# File changes only (no chroot, no arm64 programs), so a build is deterministic and needs no
# emulation. verify-image.sh checks every change made here.
set -euo pipefail
ROOT=${1:?root} JAR=${2:?jar} VERSION=${3:?version} BASE=${4:?base image name}
[ -f "$ROOT/etc/os-release" ] || { echo "not a root filesystem: $ROOT" >&2; exit 1; }

# Wireless and Bluetooth drivers the Orange Pi 5 family can load. The Orange Pi 5 has no onboard
# radio, but an M.2 or USB adapter can add one; the 5B's AP6275P module uses the Rockchip vendor
# driver bcmdhd on this kernel (upstream's newer Armbian script blacklists brcmfmac but not bcmdhd).
# The rest cover mainline drivers and common PCIe/USB radios.
RADIO_MODULES="bcmdhd brcmfmac brcmutil rtw88_core rtw88_pci rtw88_usb rtw89_core rtw89_pci \
mt7921e mt7921u iwlwifi bluetooth btbcm btintel btrtl btqca btusb hci_uart"

echo "== PhotonVision jar -> $VERSION"
install -m 0644 "$JAR" "$ROOT/opt/photonvision/photonvision.jar"
echo "$VERSION" > "$ROOT/opt/photonvision/image-version"
# Only the fields PhotonVision's OsImageData.ImageMetadata knows: its reader rejects unknown ones.
cat > "$ROOT/opt/photonvision/image-version.json" << JSON
{
  "build_date": "$(date -u +%Y-%m-%dT%H:%M:%SZ)",
  "commit_sha": "${COMMIT_SHA:-unknown}",
  "commit_tag": "$VERSION",
  "image_name": "opi5",
  "image_source": "photonvision-vio, from $BASE"
}
JSON

echo "== PhotonVision may use the small cores (A55) too"
# The base image allows only 4-7, the big ones, and leaves the others idle. A drop-in, so that an
# update of the service file keeps it. AllowedCPUs adds up; the empty one clears the earlier list.
mkdir -p "$ROOT/etc/systemd/system/photonvision.service.d"
cat > "$ROOT/etc/systemd/system/photonvision.service.d/cores.conf" << 'CORES'
[Service]
AllowedCPUs=
AllowedCPUs=0-7
CORES
# VIO on the fast cores; its searches for tags and places, and recording, on the small ones
mkdir -p "$ROOT/opt/photonvision/photonvision_config"
echo '{"vioCores": "big", "backgroundCores": "little", "opencvThreads": 4}' \
    > "$ROOT/opt/photonvision/photonvision_config/compute.json"

echo "== radios off (FRC rules forbid wireless on the robot)"
{
    echo "# photonvision-vio: no wireless or Bluetooth on an FRC robot."
    echo "# 'install ... /bin/false' also stops explicit and dependency loads, which blacklist alone allows."
    for m in $RADIO_MODULES; do
        echo "blacklist $m"
        echo "install $m /bin/false"
    done
} > "$ROOT/etc/modprobe.d/photonvision-vio-no-radio.conf"

# Belt and braces: also refuse them on the kernel command line, which covers the initramfs too.
# /etc/kernel/cmdline feeds u-boot-update (kernel upgrades); extlinux.conf is what boots now.
blacklist_arg="modprobe.blacklist=$(echo $RADIO_MODULES | tr ' ' ',')"
if [ -f "$ROOT/etc/kernel/cmdline" ] && ! grep -q "modprobe.blacklist=" "$ROOT/etc/kernel/cmdline"; then
    sed -i "1 s|\$| $blacklist_arg|" "$ROOT/etc/kernel/cmdline"
fi
if ! grep -q "modprobe.blacklist=" "$ROOT/boot/extlinux/extlinux.conf"; then
    sed -i "s|^\(\s*append .*\)\$|\1 $blacklist_arg|" "$ROOT/boot/extlinux/extlinux.conf"
fi

# Radios that still appear start soft-blocked.
echo "options rfkill default_state=0" > "$ROOT/etc/modprobe.d/rfkill.conf"

# Services: mask (link to /dev/null) and drop their enablement links.
for svc in wpa_supplicant.service bluetooth.service ap6275p-bluetooth.service; do
    ln -sfn /dev/null "$ROOT/etc/systemd/system/$svc"
    rm -f "$ROOT"/etc/systemd/system/*.wants/"$svc"
done
rm -f "$ROOT/etc/systemd/system/dbus-fi.w1.wpa_supplicant1.service"

# NetworkManager leaves any Wi-Fi device alone.
mkdir -p "$ROOT/etc/NetworkManager/conf.d"
cat > "$ROOT/etc/NetworkManager/conf.d/photonvision-vio-no-wifi.conf" << 'NM'
# photonvision-vio: never manage Wi-Fi.
[keyfile]
unmanaged-devices=type:wifi;interface-name:wlan*
NM

echo "== done"
