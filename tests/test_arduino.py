#!/usr/bin/env python3
"""Check the Arduino is visible over USB serial and talking.

  python3 tests/test_arduino.py              # auto-detect port, 9600 baud
  python3 tests/test_arduino.py /dev/ttyACM0 115200

Upload arduino/serial_test/serial_test.ino to the Arduino first for a full echo test.
"""
import sys
import time

import serial
from serial.tools import list_ports

ports = list(list_ports.comports())
print("Serial ports:")
for p in ports:
    print(f"  {p.device:<16} {p.description}  [{p.hwid}]")

port = sys.argv[1] if len(sys.argv) > 1 else None
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600
if port is None:
    cands = [p.device for p in ports if any(k in p.device for k in ("ACM", "USB", "usbmodem", "usbserial"))]
    if not cands:
        sys.exit("FAIL: no Arduino-like port found. Check the USB cable (must be a data cable).")
    port = cands[0]

print(f"\nOpening {port} @ {baud}...")
with serial.Serial(port, baud, timeout=1) as s:
    time.sleep(2)  # opening the port resets most Arduinos
    s.reset_input_buffer()
    greeting = s.readline().decode(errors="replace").strip()
    s.write(b"ping\n")
    reply = ""
    t0 = time.time()
    while time.time() - t0 < 3 and not reply:
        reply = s.readline().decode(errors="replace").strip()
    print(f"Arduino said   : {greeting or '(nothing)'}")
    print(f"Reply to 'ping': {reply or '(nothing)'}")
    if reply:
        print("RESULT: PASS")
    else:
        print("RESULT: port opens, but no reply — is serial_test.ino uploaded and baud = 9600?")
