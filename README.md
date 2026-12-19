# RemoteGPS Hardware (X5Remote firmware)

Firmware that turns a **Heltec Wireless Tracker V1.1** into a Bluetooth GPS
remote for an **Insta360 X5** and a **DJI Osmo Action 6** at the same time.
The board uses its own GNSS receiver, so both cameras get about 10 measured
positions per second written into their clips, and one button starts and
stops both.

This is a do-it-yourself project, not a product. It is not affiliated with or
endorsed by Insta360, DJI or Heltec.

## Why a board

A phone can act as the X5's GPS remote, but not dependably. The X5 remembers
its remote by Bluetooth address and does not bond, and a phone changes its
address about every 15 minutes. After standby the camera looks for an address the
phone no longer uses. This board has a fixed address, so the X5 finds it
again after standby or a restart, without going back into the camera's menu.

A phone's GPS also delivers about one position per second. The board's
receiver delivers ten.

## Made for riding with two cameras

A typical setup is a motorcycle with an Insta360 X5 for the 360° view and an
Osmo Action in another mounting position. The board sits within reach and
controls both: one click starts or stops both cameras, and both get 10 Hz
GPS for the whole ride.

You can also pair the board with your iPhone and control everything from the
phone instead. The cameras still get their GPS from the board at 10 Hz; the
phone only shows the status and sends the commands.

## What it does

- GPS remote of the X5 and the Osmo together, each on its own Bluetooth link.
- 10 Hz positions from the on-board UC6580 receiver, altitude above the geoid.
- One button: record, cameras to sleep, wake, board off/on, pairing.
- Wakes sleeping cameras, and starts recording on them as soon as each one
  is back.
- Small colour display: GPS state, board battery, one block per camera with
  its link state and recording timer, position and speed.
- Ride log: every ride from power on to power off is stored on the board.
- Optional companion app: the iOS app RemoteGPS (a version with the
  "X5Remote board" setting) mirrors the status, sends record / wake / sleep
  commands and fetches the rides as GPX files. The board works without it.

## Tested with

| Device | Status |
|---|---|
| Heltec Wireless Tracker V1.1 | The only board this was written for and tested on. The pin map in `src/board.h` is for this version. |
| Insta360 X5 | Works. GPS at about 10 Hz measured in a clip. |
| DJI Osmo Action 6 | Works. The position in a clip changes up to about 9 times a second. |
| Osmo Action 4 / 5 Pro | Not tested with this firmware. |

## Build and flash

You need [PlatformIO](https://platformio.org) and esptool version 5. The
libraries (TinyGPSPlus, LovyanGFX, NimBLE-Arduino) are fetched by PlatformIO
on the first build.

```sh
tools/flash.sh
```

The script builds the firmware and flashes it over the board's USB port. It
was written on macOS and looks for the port as `/dev/cu.usbmodem*`; on
another system, change that line. PlatformIO's own upload does not work on
this board: its bundled esptool cannot reset the board into the bootloader
over native USB.

If the board does not answer: hold USER, tap RST, release USER, and run the
script again.

**Flashing replaces whatever firmware is on the board** (usually Meshtastic).
Read out a full backup with esptool first if you want to go back.

## The button (USER)

| Press | What happens |
|---|---|
| 1 click | Start or stop recording on both cameras. On sleeping cameras: wake them, then record. |
| 3 clicks | Send both cameras to sleep (refused while one records). |
| 5 clicks | Board off, cameras to sleep first. Five clicks again switch it back on. |
| Hold 1.5–6 s | Wake both cameras. |
| Hold 6–12 s | Pairing window of 90 seconds (see below). |
| Hold 12 s or longer | As above, and also forget the Osmo. |

Clicks of one series must follow each other within 0.4 seconds. The board has
no power switch and the battery is fixed, so "off" is a deep sleep. The GNSS
receiver keeps its clock and satellite data in the meantime.

## Pairing

**Insta360 X5.** Hold USER for 6–12 seconds. The board forgets its previous
X5, pauses the Osmo link and advertises as a GPS remote for 90 seconds. On
the X5, pair a remote from the camera's own menu. A fresh X5 pairing does not
succeed while the Osmo link is active, which is why the window pauses it.
The board serves one X5: the first that subscribes is remembered.

**DJI Osmo Action.** Switch the camera on. The board finds it and connects;
the first time, the camera asks you to confirm on its screen. After that it
reconnects by itself.

**Phone (optional).** In RemoteGPS: Settings → Advanced → "X5Remote board".
A phone can only pair inside the pairing window, with the 6-digit passkey the
board shows on its display. Each window has a new passkey.

## Ride log

Every fresh fix is written to the board's flash (about 6.4 MB), from power on
to power off. While you stand still, one point per second is kept. When the
storage is full, the oldest ride part is dropped. The companion app lists the
finished rides, reads them, checks their length and checksum, saves one GPX
file per ride and only then lets the board delete them. A transfer that is
cut off resumes where it stopped.

If you switch the board off while the phone is linked, it stays awake with a
dark screen until the app has fetched the rides, at most 60 seconds without
activity.

## USB commands

The board prints its log on the USB serial port (115200 baud) and accepts
commands as lines. `tools/monitor.py [seconds] [command ...]` prints the log
and sends commands first (needs Python with `pyserial`).

| Command | Purpose |
|---|---|
| `log` | Print the last events, also those nobody was watching. |
| `rec` / `wake` / `off` | The same as the button. |
| `pair` | Open the pairing window for a phone. |
| `unbond` | Delete all Bluetooth bonds. |
| `conns` | Show the current Bluetooth links. |
| `power <dBm>` | Set the transmit power. |
| `rides` | List the stored rides. |
| `gnss <sentence>` | Send a command to the GNSS receiver. |

`ridetest <n>`, `ridedump`, `ridenew`, `fsbench` and `xfer` are test aids for
the ride log; see `src/main.cpp`.

## Known limits

- Time to first fix can be long after hours without satellites: more than
  five minutes was seen once outdoors. The board searches at 1 Hz and
  switches to 10 Hz once it has a fix.
- The X5's shutter only toggles and the camera needs a few seconds to
  confirm. The firmware waits for that confirmation, so a record press on
  the X5 is not instant.
- On first pairing, the companion app trusts the first board it finds.
- The phone link has dropped twice when an unrelated Bluetooth device
  connected. A running ride transfer resumed; the cause is not known.
- Range with all three links at real distances has not been measured.

## How it works, briefly

- **X5:** the board is a BLE peripheral that poses as the camera's GPS
  remote (service `CE80`). The camera connects to it.
- **Osmo:** the board is a BLE central that connects to the camera's remote
  service (`FFF0`) and speaks DJI's R SDK protocol.
- **Phone:** a separate, bonded and encrypted service (`src/board_protocol.h`).

Host tests for the ride format run with `pio test -e native`.

## Credits

- Insta360 remote protocol: the community work in
  [TheAngryRaven/insta360-ble-gps-spec](https://github.com/TheAngryRaven/insta360-ble-gps-spec),
  [SchrodiL/insta360-ble-protocol](https://github.com/SchrodiL/insta360-ble-protocol)
  and
  [theserialhobbyist/insta360_m5StickC_remote](https://github.com/theserialhobbyist/insta360_m5StickC_remote).
- DJI protocol: DJI's public R SDK protocol description and its Osmo GPS
  controller demo. This firmware is an independent implementation; it does
  not contain DJI's code or documentation.
- Pin assignments of the board: Heltec's schematic and Meshtastic's variant
  for the Heltec Wireless Tracker.

## License

Copyright (C) 2026 Martin Temmink

This program is free software: you can redistribute it and/or modify it
under the terms of the GNU General Public License, version 3, as published
by the Free Software Foundation. It is distributed in the hope that it will
be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See [LICENSE](LICENSE)
for the full text.

The libraries this firmware is built with are fetched by PlatformIO and keep
their own licenses.

Insta360 is a trademark of Arashi Vision Inc. DJI and Osmo are trademarks of
SZ DJI Technology Co., Ltd. Heltec and Meshtastic are names of their
respective owners.
