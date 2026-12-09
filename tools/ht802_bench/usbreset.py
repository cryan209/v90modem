#!/usr/bin/env python3
"""USBDEVFS_RESET on the Apple modem: usbreset.py [/dev/bus/usb/BBB/DDD] (default 001/005).
Rarely needed since apple-native-call re-arms the audio interfaces itself."""
import fcntl, os, sys
fd = os.open(sys.argv[1] if len(sys.argv) > 1 else "/dev/bus/usb/001/005", os.O_WRONLY)
fcntl.ioctl(fd, ord("U") << 8 | 20, 0)
print("usb reset ok")
