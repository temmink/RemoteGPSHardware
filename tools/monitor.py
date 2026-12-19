"""Print the board's USB log for N seconds; extra args are sent as lines first.

usage: monitor.py [seconds] [command ...]   e.g. monitor.py 10 "gnss $CFGNAV,200,200"
"""
import glob, serial, sys, time

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10
port = serial.Serial(glob.glob("/dev/cu.usbmodem*")[0], 115200, timeout=0.5)
for cmd in sys.argv[2:]:
    port.write((cmd + "\n").encode())
    time.sleep(0.8)
end = time.time() + secs
while time.time() < end:
    line = port.readline()
    if line:
        print(line.decode(errors="replace").rstrip())
