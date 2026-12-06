#!/bin/sh
# Virtual Victron GX (Venus OS) in the podman machine, fed over TCP.
#
#   venus/venus_gx.sh up [venus-image-*.ext4.gz]   first run needs the image
#   venus/venus_gx.sh down
#   venus/venus_gx.sh dbus <service> <path> [GetValue]   e.g. dbus com.victronenergy.battery.socketcan_can0 /Soc
#   venus/venus_gx.sh dump [service]              all values of a service (default: the CAN battery)
#   venus/venus_gx.sh log [can-bus-bms|systemcalc|localsettings|can_tcp]
#   venus/venus_gx.sh sh                          shell inside the Venus rootfs
#
# The emulator connects with emu_bridge.py --can 127.0.0.1:2900.
#
# Venus OS images are 32-bit ARM. Apple silicon cannot run AArch32, so they
# run under qemu-arm (Fedora qemu-user-static, registered with binfmt flag F).
# A linux/arm/v7 container segfaults here (podman asks for the linux32
# personality), so the rootfs runs in a chroot inside an arm64 container.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=/var/tmp/venus/root
NAME=venus-gx
FEDORA=registry.fedoraproject.org/fedora:44
vm() { podman machine ssh -- "$@"; }
in_root() { podman exec -i $NAME chroot /venus /bin/sh -c ". /etc/profile.d/profile.sh 2>/dev/null; $*"; }

case "$1" in
up)
    podman machine inspect --format '{{.State}}' | grep -q running || podman machine start
    vm sudo modprobe vxcan
    if ! vm test -e /proc/sys/fs/binfmt_misc/qemu-arm; then
        podman run --rm --privileged $FEDORA sh -c '
            dnf -y -q install qemu-user-static-arm >/dev/null 2>&1
            mount -t binfmt_misc none /proc/sys/fs/binfmt_misc 2>/dev/null || true
            echo ":qemu-arm:M::\x7fELF\x01\x01\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x02\x00\x28\x00:\xff\xff\xff\xff\xff\xff\xff\x00\xff\xff\xff\xff\xff\xff\xff\xff\xfe\xff\xff\xff:/usr/bin/qemu-arm-static:F" > /proc/sys/fs/binfmt_misc/register'
    fi
    if ! vm sudo test -d $ROOT/opt/victronenergy; then
        [ -n "$2" ] || { echo "first run: venus_gx.sh up <venus-image-*.ext4.gz>"; exit 1; }
        vm 'cat > /var/tmp/venus.ext4.gz' < "$2"
        vm "set -e; cd /var/tmp; gunzip -f venus.ext4.gz; sudo mkdir -p $ROOT /mnt/venus
            sudo mount -o loop,ro venus.ext4 /mnt/venus; sudo cp -a /mnt/venus/. $ROOT/
            sudo umount /mnt/venus; rm venus.ext4"
    fi
    vm sudo mkdir -p $ROOT/gx
    for f in gx-start.sh can_tcp.py; do vm "sudo tee $ROOT/gx/$f >/dev/null" < "$HERE/$f"; done
    vm sudo chmod +x $ROOT/gx/gx-start.sh $ROOT/gx/can_tcp.py
    podman rm -f $NAME >/dev/null 2>&1 || true
    podman run -d --name $NAME --privileged -p 2900:2900 -v $ROOT:/venus $FEDORA \
        chroot /venus /gx/gx-start.sh
    echo "waiting for the GX services..."
    sleep 25
    podman logs $NAME
    ;;
down) podman rm -f $NAME ;;
dbus) shift; in_root dbus -y "$@" ;;
dump) in_root dbus -y "${2:-com.victronenergy.battery.socketcan_can0}" / GetValue ;;
log) in_root tail -n 40 /data/log/${2:-can-bus-bms}.log ;;
sh) podman exec -it $NAME chroot /venus /bin/sh ;;
*) sed -n '2,13p' "$0"; exit 1 ;;
esac
