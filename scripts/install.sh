#!/bin/bash
# This downloads and runs the install script, which is kept in a separate repository.

# PLACEHOLDER: address of our own install script. The original project's script installs the
# original PhotonVision. Until this is set, this script stops here.
INSTALL_SCRIPT_URL=""
if [ -z "$INSTALL_SCRIPT_URL" ]; then
    echo "photonvision-vio has no install script yet. Nothing was changed." 1>&2
    exit 1
fi

wget -q "$INSTALL_SCRIPT_URL" -O ./real_install.sh
chmod +x ./real_install.sh
./real_install.sh "$@"
rm ./real_install.sh
