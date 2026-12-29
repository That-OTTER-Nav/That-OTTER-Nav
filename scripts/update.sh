#!/bin/bash

# PLACEHOLDER: the GitHub repository (owner/name) that our releases come from.
# Until it is set, this script stops here, so that it can't replace photonvision-vio with the
# original PhotonVision.
RELEASE_REPO="OWNER/REPO"
if [ "$RELEASE_REPO" = "OWNER/REPO" ]; then
    echo "photonvision-vio has no published releases yet, so there is nothing to update to. Nothing was changed." 1>&2
    exit 1
fi

# Check for root
if [ "$(id -u)" != "0" ]; then
   echo "This script must be run as root" 1>&2
   exit 1
fi

# Check for internet connection
wget -q --spider http://google.com
if [ $? -eq 0 ]; then
    echo "Internet connection OK"
else
    echo "This script requires an Internet connection! Exiting"
    exit 1
fi

echo "Stopping PhotonVision service"
systemctl stop photonvision

echo "Downloading and installing latest stable release of PhotonVision..."
cd /opt/photonvision
rm photonvision.jar
curl -sk https://api.github.com/repos/$RELEASE_REPO/releases/latest |
    grep "browser_download_url.*jar" |
    cut -d : -f 2,3 |
    tr -d '"' |
    wget -qi - -O photonvision.jar

echo "Starting PhotonVision service"
systemctl start photonvision

echo "PhotonVision update successful!"
