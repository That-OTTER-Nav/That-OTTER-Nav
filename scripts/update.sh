#!/bin/bash
# Replaces the installed program with the one from our latest release.
set -e

RELEASE_REPO="That-OTTER-Nav/That-OTTER-Nav"

if [ "$(id -u)" != "0" ]; then
   echo "This script must be run as root" 1>&2
   exit 1
fi

case "$(uname -m)" in
    aarch64) ARCH=linuxarm64 ;;
    x86_64) ARCH=linuxx64 ;;
    *) echo "There is no release for $(uname -m)" 1>&2; exit 1 ;;
esac

URL=$(curl -fsSL "https://api.github.com/repos/$RELEASE_REPO/releases/latest" |
    grep -o "\"browser_download_url\": *\"[^\"]*-$ARCH\.jar\"" | cut -d '"' -f 4 | head -n 1) || true
if [ -z "$URL" ]; then
    echo "Found no release of That OTTER Nav to install. Is this device on the Internet? Nothing was changed." 1>&2
    exit 1
fi

echo "Downloading $URL"
cd /opt/photonvision
# The installed one stays until the new one is complete
trap 'rm -f photonvision.jar.new' EXIT
curl -fL -o photonvision.jar.new "$URL"

echo "Installing"
systemctl stop photonvision
mv photonvision.jar.new photonvision.jar
systemctl start photonvision

echo "That OTTER Nav was updated"
