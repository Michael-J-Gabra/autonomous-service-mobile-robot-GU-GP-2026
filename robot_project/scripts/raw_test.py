#!/usr/bin/env python3
"""
raw_test.py
Direct serial feedback test for the hoverboard board, BYPASSING ROS.
Confirms the board is streaming valid feedback frames at the hardware level.

A healthy result is ~499 valid frames in 5 seconds. With motors at rest,
speedL/speedR read ~0; under a forward command they show opposite signs
(mirror-mounted motors), e.g. speedL +149 / speedR -150, batV ~4033.

Run with the ROS driver NOT running so nothing else holds /dev/hoverboard.
"""
import serial
import struct
import time

PORT = '/dev/hoverboard'
BAUD = 115200
START_FRAME = 0xABCD
FEEDBACK_FORMAT = '<HhhhhhhHH'
FEEDBACK_SIZE = struct.calcsize(FEEDBACK_FORMAT)


def make_command(steer, speed):
    steer = int(max(-1000, min(1000, steer)))
    speed = int(max(-1000, min(1000, speed)))
    checksum = (START_FRAME ^ (steer & 0xFFFF) ^ (speed & 0xFFFF)) & 0xFFFF
    return struct.pack('<HhhH', START_FRAME, steer, speed, checksum)


ser = serial.Serial(PORT, BAUD, timeout=0.1)
print(f"Opened {PORT}")
rx = bytearray()
start = time.time()
frame_count = 0

while time.time() - start < 5:
    ser.write(make_command(0, 150))      # gentle forward command
    data = ser.read(256)
    if data:
        rx.extend(data)
    while len(rx) >= FEEDBACK_SIZE:
        i = rx.find(b'\xcd\xab')
        if i < 0:
            del rx[:-1]
            break
        if len(rx) - i < FEEDBACK_SIZE:
            del rx[:i]
            break
        frame = bytes(rx[i:i + FEEDBACK_SIZE])
        del rx[:i + FEEDBACK_SIZE]
        vals = struct.unpack(FEEDBACK_FORMAT, frame)
        s, cmd1, cmd2, speedR, speedL, batV, temp, cmdLed, checksum = vals
        calc = (s ^ cmd1 ^ cmd2 ^ speedR ^ speedL ^ batV ^ temp ^ cmdLed) & 0xFFFF
        frame_count += 1
        print(f"frame#{frame_count} valid={calc == checksum} "
              f"speedL={speedL} speedR={speedR} batV={batV} temp={temp}")
    time.sleep(0.02)

print(f"=== TOTAL VALID FRAMES: {frame_count} in 5 seconds ===")
print(f"Bytes still in buffer: {len(rx)}")
ser.close()
