###
# Alternative ARM Runner installer to setup PhotonVision JAR
# for ARM based builds such as Raspberry Pi, Orange Pi, etc.
# This assumes that the image provided to arm-runner-action contains
# the servicefile needed to auto-launch PhotonVision.
###
set -e
NEW_JAR=$(realpath $(find . -name that-otter-nav\*-linuxarm64.jar))
echo "Using jar: " $(basename $NEW_JAR)

DEST_PV_LOCATION=/opt/photonvision
sudo mkdir -p $DEST_PV_LOCATION
sudo cp $NEW_JAR ${DEST_PV_LOCATION}/photonvision.jar

# The Orange Pi 5 also gets its radios turned off and VIO on its fast cores
if [ "${1:-}" = orangepi5 ]; then
    VERSION=$(basename "$NEW_JAR" | sed -E 's/^that-otter-nav-(.*)-linuxarm64\.jar$/\1/')
    sudo env COMMIT_SHA="${GITHUB_SHA:-unknown}" bash devTools/image/customize-opi5.sh / "$NEW_JAR" "$VERSION" photonvision_opi5.img.xz
fi

# Our hostname, login and logon banner. On the Orange Pi images the first partition has cloud-init's
# settings for the first start. The runner names the image's loop device in $loopdev.
BOOT=/tmp/image-boot
sudo mkdir -p $BOOT
if [ -n "${loopdev:-}" ] && sudo mount "${loopdev}p1" $BOOT; then
    sudo bash devTools/image/set-identity.sh / $BOOT
    sudo umount $BOOT
else
    sudo bash devTools/image/set-identity.sh /
fi
