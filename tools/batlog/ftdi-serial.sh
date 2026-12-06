#!/bin/sh
# Example boot script for a NAS whose OS does not load the FTDI driver for a
# USB-RS485 adapter (FT232R) by itself (e.g. as /usr/local/etc/rc.d/ftdi-serial.sh,
# root, mode 755; module paths and the docker binary differ per system). batlog maps /dev/ttyUSB0 and cannot start
# before it exists, so start it once the device and docker are up.
case "$1" in
start)
    lsmod | grep -q '^usbserial ' || insmod /lib/modules/usbserial.ko
    lsmod | grep -q '^ftdi_sio ' || insmod /lib/modules/ftdi_sio.ko
    (
        i=0
        while [ $i -lt 60 ]; do
            [ -e /dev/ttyUSB0 ] && /usr/local/bin/docker info >/dev/null 2>&1 && break
            i=$((i + 1))
            sleep 5
        done
        /usr/local/bin/docker start batlog >/dev/null 2>&1
    ) &
    ;;
stop)
    ;;
esac
exit 0
