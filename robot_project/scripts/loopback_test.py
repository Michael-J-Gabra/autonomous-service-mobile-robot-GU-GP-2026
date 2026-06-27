#!/usr/bin/env python3
"""
loopback_test.py
Adapter loopback test. Physically bridge the USB-TTL adapter's own TX -> RX
(disconnect from the board first), then run this. If it prints b'TEST123',
the adapter and the Pi USB path are healthy and any fault is in the wiring
to the board or the board itself.
"""
import serial
import time

ser = serial.Serial('/dev/hoverboard', 115200, timeout=0.3)
ser.write(b'TEST123')
time.sleep(0.3)
print("Got back:", ser.read(100))
ser.close()
# Healthy adapter result:  Got back: b'TEST123'
