#!/usr/bin/env python3
"""
Reads angle values (degrees) from ESP32/AS5047P over serial.
Displays a single live-updating value in the console.
"""

import serial
import time
import sys

PORT = "COM6"          # your ESP32 port
BAUD = 115200          # must match Arduino Serial.begin()
TIMEOUT_S = 0.1

def open_serial(port=PORT):
    ser = serial.Serial(port, BAUD, timeout=TIMEOUT_S)
    time.sleep(2)                 # wait for ESP32 reset after opening
    ser.reset_input_buffer()
    return ser

def iter_angles(port=PORT):
    ser = open_serial(port)
    try:
        while True:
            line = ser.readline().decode(errors="ignore").strip()
            if not line:
                continue
            try:
                yield float(line)
            except ValueError:
                continue
    finally:
        ser.close()

if __name__ == "__main__":
    print(f"Listening on {PORT} at {BAUD} baud…")
    for angle in iter_angles(PORT):
        # overwrite the same console line
        sys.stdout.write(f"\rAngle: {angle:8.3f}°")
        sys.stdout.flush()
