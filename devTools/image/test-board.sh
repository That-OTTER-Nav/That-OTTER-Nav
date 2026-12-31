#!/usr/bin/env bash
# Runs in test-boards.sh's container: installs our program on one board's image and checks it.
#
#   test-board.sh <name> <base image> <platform> <processor> <partition=N|offset=N> <free MB>
set -uo pipefail
NAME=$1 IMAGE=$2 PLATFORM=$3 CPU=$4 ROOTLOC=$5 FREE=$6
fails=0
pass() { echo "PASS  $1"; }
fail() { echo "FAIL  $1"; fails=$((fails + 1)); }
check() { local d=$1; shift; if "$@" > /dev/null 2>&1; then pass "$d"; else fail "$d"; fi; }
stop() { echo "FAIL  $1"; exit 1; }
mkdir -p /w /r; cd /w
JAR=$(ls /jar/*.jar) VERSION=$(basename /jar/*.jar | sed -E 's/^that-otter-nav-(.*)-linuxarm64\.jar$/\1/')

echo "== $NAME: $IMAGE, $PLATFORM, $CPU"
case $IMAGE in
    *.tar.xz) # The Rubik Pi's image is a folder of files to flash; the system is the largest
        tar -xJf "/images/$IMAGE" -C /w || stop "unpacking"
        img=$(find /w -type f -name '*.img' -printf '%s %p\n' | sort -n | tail -1 | cut -d' ' -f2-) ;;
    *) xz -dcT2 "/images/$IMAGE" > /w/disk.img || stop "unpacking"; img=/w/disk.img ;;
esac

# Loop devices are shared with the host. Its device files show the partitions; the container's don't
mkdir -p /hostdev && mount -t devtmpfs none /hostdev
truncate -s "+${FREE}M" "$img"
unmount() { umount -R -l /r 2> /dev/null; [ -n "${loop:-}" ] && losetup -d "$loop" 2> /dev/null; }
trap unmount EXIT
for _ in 1 2 3 4 5; do
    if [ "${ROOTLOC%%=*}" = partition ]; then
        loop=$(losetup --find --show --partscan "$img") && break
    else
        loop=$(losetup --find --show --offset "${ROOTLOC#*=}" "$img") && break
    fi
    sleep 1
done
[ -n "${loop:-}" ] || stop "no loop device"
part=/hostdev/$(basename "$loop")
if [ "${ROOTLOC%%=*}" = partition ]; then
    n=${ROOTLOC#*=}
    sgdisk -e "$part" > /dev/null 2>&1
    parted --script "$part" resizepart "$n" 100% || echo "note: not resized"
    part=${part}p$n
    sleep 1
    e2fsck -pf "$part" > /dev/null; resize2fs "$part" > /dev/null 2>&1
fi
mount "$part" /r || stop "mounting the root file system"
df -m /r | tail -1
mount -t proc proc /r/proc; mount -t sysfs sys /r/sys; mount -t tmpfs tmpfs /r/run
mount --rbind /hostdev /r/dev; mkdir -p /r/dev/pts; mount -t devpts devpts /r/dev/pts 2> /dev/null
mount -t tmpfs tmpfs /r/dev/shm 2> /dev/null
grep PRETTY_NAME /r/etc/os-release

echo "== installing, as build.yml does"
mkdir -p /r/tmp/build/devTools
cp -r /repo/scripts /r/tmp/build/; cp -r /repo/devTools/image /r/tmp/build/devTools/; cp "$JAR" /r/tmp/build/
find /r/tmp/build -type f ! -name '*.jar' -exec sed -i 's/\r$//' {} +
chmod +x /r/tmp/build/scripts/*.sh
before=$(sha256sum /r/opt/photonvision/photonvision.jar | cut -c1-12)
chroot /r env loopdev="$loop" bash -c "cd /tmp/build && ./scripts/armrunner.sh $NAME" > /w/install.log 2>&1
rc=$?; cat /w/install.log
[ $rc = 0 ] && pass "installs" || fail "installs"
rm -rf /r/tmp/build
echo "   PhotonVision's jar was $before"

echo "== files"
check "our jar is in place" cmp "$JAR" /r/opt/photonvision/photonvision.jar
check "the service starts with the board" test -L /r/etc/systemd/system/multi-user.target.wants/photonvision.service
check "hostname" grep -qx thatotternav /r/etc/hostname
check "cloud-init, if there, keeps the hostname" bash -c "
    mkdir -p /b; mount ${loop/dev/hostdev}p1 /b 2> /dev/null || exit 0
    ! grep -s '^hostname:' /b/user-data | grep -qv 'hostname: thatotternav'; r=\$?; umount /b; exit \$r"
check "no account photon" bash -c "! grep -qE '^photon:' /r/etc/passwd /r/etc/shadow /r/etc/group"
check "nothing starts as photon" bash -c "! grep -rsqE '^(User|Group)=photon$' /r/etc/systemd/system"
if grep -q '^pi:' /r/etc/passwd; then
    if [ -e /r/etc/rpi-issue ]; then echo "note: login pi stays, Raspberry Pi OS needs it"; else fail "login pi removed"; fi
fi

export QEMU_CPU=$CPU
in_board() { chroot /r /usr/bin/env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    HOME=/root LANG=C.UTF-8 QEMU_CPU="$CPU" "$@"; }

echo "== first start"
mkdir -p /b
if mount "${loop/dev/hostdev}p1" /b 2> /dev/null; then
    if [ -f /b/user-data ]; then
        # cloud-init's own handling of the image's settings, but only the parts for names and logins.
        # It gets them as files, or it could find those of a board tested at the same time
        mkdir -p /r/var/lib/cloud/seed/nocloud
        cp /b/user-data /b/meta-data /r/var/lib/cloud/seed/nocloud/
        cat > /r/etc/cloud/cloud.cfg.d/zz-board-test.cfg << 'CFG'
cloud_init_modules: [set_hostname, users_groups, ssh, set_passwords]
network: {config: disabled}
datasource: {NoCloud: {fs_label: null}}
CFG
        { in_board cloud-init init --local; in_board cloud-init init; } > /w/cloud-init.log 2>&1
        grep -A15 Traceback /r/var/log/cloud-init.log
        check "cloud-init used the image's settings" test -e /r/run/cloud-init/cloud-id-nocloud
        check "hostname after the first start" grep -qx thatotternav /r/etc/hostname
    fi
    # Raspberry Pi OS sets the password of its login pi from this file
    [ -f /b/userconf.txt ] && in_board chpasswd -e < /b/userconf.txt
    umount /b
fi
echo "accounts: $(awk -F: '$3 >= 1000 && $3 < 60000 { print $1 }' /r/etc/passwd | tr '\n' ' ')"
grep -rsE '^\s*PasswordAuthentication' /r/etc/ssh

echo "== logins over SSH"
in_board ssh-keygen -A > /dev/null 2>&1
mkdir -p /r/run/sshd
check "the SSH server accepts its settings" in_board /usr/sbin/sshd -t
in_board /usr/sbin/sshd -E /run/sshd.log
login() { timeout 60 sshpass -p "$2" ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
    -o PubkeyAuthentication=no "$1@127.0.0.1" "$3" 2>&1; }
for _ in $(seq 20); do ssh-keyscan 127.0.0.1 > /dev/null 2>&1 && break; sleep 1; done
s=$(login otter splish-splash 'echo "in as $(whoami), $(sudo -n whoami), $HOME, $(test -w "$HOME" && echo home)"')
echo "$s" | grep -v '^Warning'
check "otter logs in, may use sudo and has a home" grep -q 'in as otter, root, /home/otter, home' <<< "$s"
check "the banner is shown" grep -q 'splish-splash' <<< "$s"
for old in "photon vision" "pi raspberry" "ubuntu ubuntu"; do
    set -- $old
    if [ "$1" = pi ] && [ -e /r/etc/rpi-issue ]; then
        grep -q 'let me in' <<< "$(login "$1" "$2" 'echo let me in')" \
            && echo "note: login pi / raspberry works, as on PhotonVision's image"
        continue
    fi
    check "old login $1 is refused" bash -c "! grep -qiE 'let me in|expired' <<< '$(login "$1" "$2" 'echo let me in' | tr -d "'")'"
done

# The program sets up the lights in the image's settings, and the emulator has no pins
in_db=/r/opt/photonvision/photonvision_config/photon.sqlite
[ -f $in_db ] && python3 - $in_db << 'PY'
import json
import sqlite3
import sys

db = sqlite3.connect(sys.argv[1])
row = db.execute("SELECT contents FROM global WHERE filename = 'hardwareConfig'").fetchone()
config = json.loads(row[0]) if row and row[0] else {}
if config.get("ledPins"):
    print("note: not tested: the light on pins", config["ledPins"])
    config["ledPins"] = []
    db.execute("UPDATE global SET contents = ? WHERE filename = 'hardwareConfig'", (json.dumps(config),))
    db.commit()
PY

echo "== self-test"
in_board java -version 2>&1 | head -1
cp -a /r/opt/photonvision /w/pv-before
(cd /; in_board bash -c "cd /opt/photonvision && timeout 600 java -jar photonvision.jar --smoketest --platform=$PLATFORM") > /w/smoke.log 2>&1
cat /w/smoke.log
check "self-test" grep -q 'smoketest complete' /w/smoke.log
check "it is version $VERSION" grep -qF "PhotonVision) version $VERSION on" /w/smoke.log
# The container has no network card that NetworkManager runs
errors=$(grep -E '\[ERROR\]|UnsatisfiedLink|SIGILL|SIGSEGV' /w/smoke.log \
    | grep -vE 'network interfaces|MAC address')
check "the program keeps the hostname" grep -qx thatotternav /r/etc/hostname
[ -z "$errors" ] && pass "no errors in the self-test" || { fail "no errors in the self-test"; echo "$errors"; }

echo "== the program, started as the service does"
exec_start=$(sed -n 's/^ExecStart=//p' /r/etc/systemd/system/photonvision.service /r/lib/systemd/system/photonvision.service 2> /dev/null | tail -1)
workdir=$(sed -n 's/^WorkingDirectory=//p' /r/etc/systemd/system/photonvision.service /r/lib/systemd/system/photonvision.service 2> /dev/null | tail -1)
echo "$exec_start (in $workdir)"
args="--platform=$PLATFORM --disable-networking"
[ -d /dataset ] && { mkdir -p /r/mnt/dataset; mount --bind /dataset /r/mnt/dataset; args="$args --test-mode --vio-dataset /mnt/dataset"; }
in_board bash -c "cd ${workdir:-/opt/photonvision} && exec ${exec_start:-false} $args" > /w/server.log 2>&1 &
server=$!
page=
for _ in $(seq 180); do
    page=$(curl -fsS -m 10 http://127.0.0.1:5800/ 2> /dev/null) && break
    kill -0 $server 2> /dev/null || break
    sleep 1
done
check "the web page opens" grep -q '<div id="app"' <<< "$page"
check "the web page is ours" grep -q 'OTTER' <<< "$page"
script=$(grep -oE 'assets/index[^"]*\.js' <<< "$page" | head -1)
check "the web page's program loads" curl -fsS -m 30 -o /dev/null "http://127.0.0.1:5800/$script"
[ -d /dataset ] && {
    python3 "$(dirname "$0")/watch-vio.py" 180 > /w/watch.log 2>&1 \
        && pass "VIO tracks the recording" || { fail "VIO tracks the recording"; cat /w/watch.log; }
}
[ -s /w/vio.log ] && cat /w/vio.log
check "it is still running" kill -0 $server
kill $server; sleep 2; kill -9 $server 2> /dev/null; wait $server 2> /dev/null
grep -vE 'Could not parse return value|vcgencmd|DEBUG' /w/server.log
check "no crash" bash -c "! grep -E 'UnsatisfiedLink|SIGILL|SIGSEGV|fatal error|Exception in thread' /w/server.log"

echo "== $NAME: $fails failure(s)"
[ $fails = 0 ]
