#!/bin/sh
# Build with PlatformIO, flash with esptool v5 (Homebrew). PlatformIO's bundled
# esptool 4.5.1 cannot reset this board into the bootloader over its native
# USB; esptool v5's default reset can, and a watchdog reset afterwards starts
# the new firmware (an RTS reset does not).
# Fallback when the board does not answer: hold USER, tap RST, release USER.
set -e
cd "$(dirname "$0")/.."
~/.platformio/penv/bin/pio run
B=.pio/build/tracker
BOOT_APP0=~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin
PORT=$(ls /dev/cu.usbmodem* | head -1)
esptool --chip esp32s3 --port "$PORT" -b 921600 \
    --before default-reset --after watchdog-reset \
    write_flash -z 0x0 $B/bootloader.bin 0x8000 $B/partitions.bin \
    0xe000 "$BOOT_APP0" 0x10000 $B/firmware.bin
