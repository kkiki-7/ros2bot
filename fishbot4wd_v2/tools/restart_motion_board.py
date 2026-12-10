"""Request a motion-board restart over its USB configuration port."""
import time

import serial

port = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.2)
port.dtr = False
port.rts = False
time.sleep(0.5)
port.reset_input_buffer()
port.write(b"$command=restart\n")
port.flush()
time.sleep(0.5)
port.close()
print("restart requested")
