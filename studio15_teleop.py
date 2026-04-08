#!/usr/bin/env python3
"""Studio 15: Keyboard teleop for robot movement."""
import os, serial, sys, tty, termios, time

PORT = os.environ.get("ROBOT_PORT", "/dev/ttyACM0")
BAUD = 9600

ser = serial.Serial(PORT, BAUD, timeout=1)
time.sleep(2)

fd = sys.stdin.fileno()
old = termios.tcgetattr(fd)
tty.setraw(fd)

print("Studio 15 Teleop\r")
print("w=fwd s=back a=left d=right x=stop +=fast -=slow e=estop q=quit\r")

try:
    while True:
        ch = sys.stdin.read(1)
        if ch == "q" or ch == "\x03":
            ser.write(b"x")
            break
        if ch in "wsadxe+-= ":
            ser.write(ch.encode())
            # read response
            time.sleep(0.05)
            if ser.in_waiting:
                resp = ser.read(ser.in_waiting).decode(errors="replace").strip()
                sys.stdout.write(f"\r{resp}                \r\n")
                sys.stdout.flush()
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old)
    ser.close()
    print("\nDone.")
