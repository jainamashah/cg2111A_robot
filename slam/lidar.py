#!/usr/bin/env python3
"""
lidar.py - LIDAR hardware driver for the RPLidar A1M8.
"""

import time
from pyrplidar import PyRPlidar
from settings import LIDAR_PORT, LIDAR_BAUD


def connect(port=LIDAR_PORT, baudrate=LIDAR_BAUD):
    try:
        lidar = PyRPlidar()
        lidar.connect(port=port, baudrate=baudrate, timeout=10)
        lidar.reset()
        time.sleep(3)
        lidar.disconnect()
        time.sleep(1)
        lidar.connect(port=port, baudrate=baudrate, timeout=10)
        # Flush any stale data
        lidar.lidar_serial._serial.reset_input_buffer()
        lidar.lidar_serial._serial.reset_output_buffer()
        lidar.set_motor_pwm(500)
        time.sleep(3)  # Wait for motor to spin up
        # Flush again after motor start
        lidar.lidar_serial._serial.reset_input_buffer()
        return lidar
    except Exception as exc:
        print(f'[lidar] Could not connect on {port}: {exc}')
        return None


def get_scan_mode(lidar):
    try:
        lidar.lidar_serial._serial.reset_input_buffer()
        return lidar.get_scan_mode_typical()
    except Exception:
        return 2


def scan_rounds(lidar, mode):
    buff = []
    started = False
    # Flush before starting scan
    lidar.lidar_serial._serial.reset_input_buffer()
    for meas in lidar.start_scan_express(mode)():
        if meas.start_flag:
            if started and buff:
                yield [m.angle for m in buff], [m.distance for m in buff]
            buff = [meas]
            started = True
        elif started:
            buff.append(meas)


def disconnect(lidar):
    try:
        lidar.stop()
        lidar.set_motor_pwm(0)
        lidar.disconnect()
    except Exception:
        pass
