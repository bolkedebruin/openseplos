#!/bin/sh
# Virtual GX: runs inside the Venus OS rootfs (chroot), started by venus_gx.sh.
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
mount -t proc proc /proc 2>/dev/null
mount -t sysfs sys /sys 2>/dev/null
mount -t tmpfs tmpfs /run
mount -t tmpfs tmpfs /var/volatile
mkdir -p /run/dbus /run/lock /data/log /data/conf /var/volatile/tmp /var/volatile/log

# No real hardware: give the VRM portal id a fixed fake value (systemcalc
# refuses to start without one).
cat > /sbin/get-unique-id <<'X'
#!/bin/sh
echo 0000feed5eb5
X
chmod +x /sbin/get-unique-id
L=/data/log

# CAN: can0 for the GX, vxcan0 for the TCP bridge (a virtual cable).
ip link add vxcan0 type vxcan peer name can0 2>/dev/null
ip link set vxcan0 up
ip link set can0 up

dbus-uuidgen --ensure
dbus-daemon --system
sleep 2

. /etc/profile.d/profile.sh 2>/dev/null
start() { name=$1; shift; echo "starting $name"; "$@" > $L/$name.log 2>&1 & }
start localsettings /opt/victronenergy/localsettings/localsettings.py --path=/data/conf
sleep 8
start can-bus-bms /opt/victronenergy/can-bus-bms/can-bus-bms --log-before 25 --log-after 25 -vv -c socketcan:can0 --banner
start systemcalc /opt/victronenergy/dbus-systemcalc-py/dbus_systemcalc.py
start can_tcp python3 /gx/can_tcp.py vxcan0 2900
echo "virtual GX up"
exec sleep infinity
