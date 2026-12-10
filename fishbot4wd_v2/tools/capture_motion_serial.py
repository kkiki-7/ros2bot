"""Read redacted diagnostics. Opening the CH340 may reset the motion board."""
import argparse
import re
import time

import serial

parser = argparse.ArgumentParser()
parser.add_argument("--duration", type=float, default=10)
parser.add_argument("--read-config", action="store_true")
parser.add_argument("--port", default="/dev/ttyUSB0")
args = parser.parse_args()

port = serial.Serial()
port.port = args.port
port.baudrate = 115200
port.timeout = 0.2
port.dtr = False
port.rts = False
port.open()
if args.read_config:
    port.write(b"\n")
    time.sleep(0.3)
    port.reset_input_buffer()
    port.write(b"$command=read_config\n")
end = time.monotonic() + args.duration
pending = b""
try:
    while time.monotonic() < end:
        pending += port.read(4096)
        while b"\n" in pending:
            line, pending = pending.split(b"\n", 1)
            text = line.decode("utf-8", "replace")
            if re.search(r"pswd|password", text, re.I):
                text = "[credential redacted]"
            print(text, flush=True)
finally:
    port.close()
