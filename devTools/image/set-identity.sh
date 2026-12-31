#!/usr/bin/env bash
# Gives an image made by PhotonVision/photon-image-modifier our hostname, login and logon banner.
#
#   set-identity.sh <root> [boot]
#
# root: the root filesystem, mounted (or / when running inside the image). boot: the first partition,
# mounted, if it holds cloud-init's user-data, which sets the hostname when the board first starts.
#
# - hostname thatotternav, so the web UI is at http://thatotternav.local:5800
# - PhotonVision's login "photon" becomes "otter", with its own password (shown in issue.txt)
# - PhotonVision's second login, "pi" with a well-known password, is removed. Raspberry Pi OS needs it
#   for its first start, so it stays there
# - cloud-init no longer adds the login "ubuntu" when an Orange Pi first starts
# - issue.txt is shown before the login, on a screen and over SSH
#
# File changes only, so it needs no arm64 programs. verify-image.sh checks the result.
set -euo pipefail
ROOT=${1:?root} BOOT=${2:-}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
NAME=thatotternav
# openssl passwd -6 -salt thatotternav <password>. The banner shows the password, so this is no secret
HASH='$6$thatotternav$/fbUJaArEmhSw77CGzP4hxv25f1cgoU.6hOVAQCN.Y7UpIESrN0VIPI04ni9AWQI7xjiG23md9amv2YkfVzYM/'

# Rewrites a file in place, which keeps its owner and permissions: rewrite <file> <awk arguments...>
rewrite() {
    local f=$1 out; shift
    [ -f "$f" ] || return 0
    out=$(mktemp)
    awk "$@" "$f" > "$out"
    cat "$out" > "$f"
    rm -f "$out"
}

grep -qE '^(photon|otter):' "$ROOT/etc/passwd" || { echo "no login 'photon' to rename in $ROOT" >&2; exit 1; }

echo "== hostname $NAME"
echo "$NAME" > "$ROOT/etc/hostname"
rewrite "$ROOT/etc/hosts" -v n="$NAME" '
    $1 == "127.0.1.1" { next }
    { print }
    END { print "127.0.1.1\t" n }'
if [ -n "$BOOT" ] && [ -f "$BOOT/user-data" ]; then
    # It would also add a login "ubuntu", password "ubuntu"
    rewrite "$BOOT/user-data" -v n="$NAME" '
        /^[a-z_]+:/ { skip = /^(users|chpasswd):/ }
        /^users:/ { print "users: []" }
        /^hostname:/ { print "hostname: " n; next }
        /^#/ || !skip { print }'
fi

# Some images, such as the Luma P1's, come with saved settings, and the program would set their hostname
DB=$ROOT/opt/photonvision/photonvision_config/photon.sqlite
if [ -f "$DB" ] && grep -aqE '"hostname" *: *"photonvision"' "$DB"; then
    echo "== hostname in the saved settings"
    python3 - "$DB" "$NAME" << 'PY'
import json
import sqlite3
import sys

db = sqlite3.connect(sys.argv[1])
row = db.execute("SELECT contents FROM global WHERE filename = 'networkConfig'").fetchone()
if row and row[0]:
    config = json.loads(row[0])
    if config.get("hostname") == "photonvision":
        config["hostname"] = sys.argv[2]
        text = json.dumps(config, indent=2)
        db.execute("UPDATE global SET contents = ? WHERE filename = 'networkConfig'", (text,))
        db.commit()
        db.execute("VACUUM")
db.close()
PY
fi

echo "== login otter instead of photon"
rewrite "$ROOT/etc/passwd" -F: -v OFS=: '$1 == "photon" { $1 = "otter"; $6 = "/home/otter" } { print }'
rewrite "$ROOT/etc/shadow" -F: -v OFS=: -v h="$HASH" '$1 == "photon" { $1 = "otter" } $1 == "otter" { $2 = h } { print }'
for f in subuid subgid; do
    rewrite "$ROOT/etc/$f" -F: -v OFS=: '$1 == "photon" { $1 = "otter" } { print }'
done
if [ -d "$ROOT/home/photon" ]; then mv "$ROOT/home/photon" "$ROOT/home/otter"; fi
rm -f "$ROOT/etc/sudoers.d/010_photon-nopasswd"
echo 'otter ALL=(ALL) NOPASSWD: ALL' > "$ROOT/etc/sudoers.d/010_otter-nopasswd"
chmod 0440 "$ROOT/etc/sudoers.d/010_otter-nopasswd"

drop=
if [ ! -e "$ROOT/etc/rpi-issue" ] && grep -q '^pi:' "$ROOT/etc/passwd"; then
    echo "== login pi removed"
    drop=pi
    for f in passwd shadow subuid subgid; do rewrite "$ROOT/etc/$f" -F: '$1 != "pi" { print }'; done
    rm -rf "$ROOT/home/pi" "$ROOT/etc/sudoers.d/010_pi-nopasswd"
fi
# The groups' own names, and the members listed in the last field
for f in group gshadow; do
    rewrite "$ROOT/etc/$f" -F: -v OFS=: -v drop="$drop" '
        drop != "" && $1 == drop { next }
        $1 == "photon" { $1 = "otter" }
        {
            n = split($NF, m, ","); s = ""
            for (i = 1; i <= n; i++) {
                if (m[i] == "photon") m[i] = "otter"
                if (m[i] != "" && m[i] != drop) s = s (s == "" ? "" : ",") m[i]
            }
            $NF = s; print
        }'
done

echo "== logon banner"
# agetty reads \ in /etc/issue as the start of a code, so there it is doubled. sshd shows the file as it is
sed 's/\\/\\\\/g' "$HERE/issue.txt" > "$ROOT/etc/issue"
cat "$HERE/issue.txt" > "$ROOT/etc/issue.net"
rm -f "$ROOT/etc/ssh/sshd_config.d/90_PhotonVisionBanner.conf"
mkdir -p "$ROOT/etc/ssh/sshd_config.d"
echo "Banner /etc/issue.net" > "$ROOT/etc/ssh/sshd_config.d/90_ThatOtterNavBanner.conf"
