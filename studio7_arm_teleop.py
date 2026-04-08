#!/usr/bin/env python3
"""
Studio 7: Robot Arm Controller
Send commands to Arduino: B090 S120 E145 G030 V010 H
"""
import serial, time

PORT = "/dev/ttyACM0"
BAUD = 9600

ser = serial.Serial(PORT, BAUD, timeout=1)
time.sleep(2)

print("Arm Controller")
print("Commands: B090 S120 E145 G030 V010 H  (q to quit)")
print()

try:
    while True:
        cmd = input("> ").strip()
        if not cmd:
            continue
        if cmd.lower() == "q":
            break
        ser.write((cmd + "\n").encode())
        time.sleep(0.1)
        while ser.in_waiting:
            print(ser.read(ser.in_waiting).decode(errors="replace").strip())
except KeyboardInterrupt:
    pass
finally:
    ser.close()
    print("Done.")
