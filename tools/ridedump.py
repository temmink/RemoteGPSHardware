"""Fetch one ride-log part over USB the way the app gets it over BLE (the same
chunked read) and print its length and CRC-32, to compare with "rides".
Log lines from other tasks can cut through a chunk line; then the read
resumes at the last good offset, as the app would.

usage: ridedump.py <ride> <part> [out.bin]
"""
import glob, serial, sys, time, zlib

ride, part = int(sys.argv[1]), int(sys.argv[2])
port = serial.Serial(glob.glob("/dev/cu.usbmodem*")[0], 115200, timeout=0.5)
data, end, resumes = bytearray(), None, 0


def request(offset):
    time.sleep(0.3)
    port.reset_input_buffer()
    port.write(f"ridedump {ride} {part} {offset}\n".encode())


request(0)
quiet_since = time.time()
while time.time() - quiet_since < 3:
    line = port.readline().decode(errors="replace").strip()
    if not line.startswith("chunk "):
        continue
    quiet_since = time.time()
    try:
        frame = bytes.fromhex(line[6:])
    except ValueError:
        continue  # garbled by another task's log line; filled in below
    if len(frame) >= 8 and frame[0] == 3:
        if int.from_bytes(frame[4:8], "little") == len(data):
            data += frame[8:]
    elif len(frame) >= 8 and frame[0] == 4:
        end = int.from_bytes(frame[4:8], "little")
        if len(data) >= end:
            break
        resumes += 1  # a hole: ask again from where the good data stops
        request(len(data))
print(f"ride {ride} part {part}: {len(data)} bytes (read end says {end}), "
      f"crc {zlib.crc32(data):08x}, {resumes} resume(s)")
if len(sys.argv) > 3:
    open(sys.argv[3], "wb").write(data)
