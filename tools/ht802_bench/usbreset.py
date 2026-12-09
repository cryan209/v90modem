#!/usr/bin/env python3
"""USBDEVFS_RESET on the Apple USB modem (05ac:1401): usbreset.py [/dev/bus/usb/BBB/DDD].
Without an argument the device is found in sysfs, or the one node under
/dev/bus/usb/001 is used (a container may see only the passed-through node)."""
import fcntl, glob, os, sys

def find():
    for d in glob.glob('/sys/bus/usb/devices/*'):
        try:
            if open(d + '/idVendor').read().strip() == '05ac' and open(d + '/idProduct').read().strip() == '1401':
                return '/dev/bus/usb/%03d/%03d' % (int(open(d + '/busnum').read()), int(open(d + '/devnum').read()))
        except OSError:
            pass
    nodes = glob.glob('/dev/bus/usb/*/*')
    return nodes[0] if len(nodes) == 1 else None

path = sys.argv[1] if len(sys.argv) > 1 else find()
if not path:
    sys.exit('Apple modem not found')
fd = os.open(path, os.O_WRONLY)
fcntl.ioctl(fd, ord('U') << 8 | 20, 0)
print('usb reset ok', path)
