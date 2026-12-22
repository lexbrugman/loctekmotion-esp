# LoctekMotion / FlexiSpot desk - MQTT firmware

Lightweight, native firmware for controlling a LoctekMotion / FlexiSpot standing
desk from a **Wemos D1 mini (ESP8266)** or an **ESP32 dev board**. It talks to
Home Assistant over **MQTT with auto-discovery**, is provisioned on-device via
a **captive portal**, and **updates over-the-air** from a GitHub release -
checked automatically, installed on demand.
Absolute-height positioning is closed-loop and **self-calibrating**: the
firmware learns each desk's motion characteristics and remembers them across
power cycles (see [Height seeking & self-calibration](#height-seeking--self-calibration)).

The desk's serial protocol was reverse-engineered by the
[iMicknl/LoctekMotion_IoT](https://github.com/iMicknl/LoctekMotion_IoT)
project - this firmware builds on that research.

## First-boot provisioning

No credentials are compiled in. On first boot (or after a Wi-Fi reset) the
device raises a Wi-Fi access point:

1. Connect to **`loctekmotion-<id>`** (password `loctekdesk`) - `<id>` is a
   short tag derived from the device's MAC address, so each desk's setup
   network is distinguishable from the others.
2. Pick your Wi-Fi network and enter its password.
3. Fill in the **Device ID / Device name** and **MQTT host / port / user /
   password** fields.
4. Save - the device stores everything and reconnects automatically.

To re-run setup later: press the **Wi-Fi setup** button in Home Assistant
(clears Wi-Fi config and reboots into the portal), or - if a config mistake
has made the device unreachable - double-press the board's **reset (RST)**
button within a few seconds, which triggers the same reset without needing
MQTT (only button presses count - the device restarting itself, e.g. after
the portal times out while your router is down, never clears the Wi-Fi
config). Either way the portal pre-fills the MQTT fields with the current
values, so you can fix a bad host/port/user in place. The password is the
exception: its field is always empty, and leaving it empty keeps the stored
one (clear the user as well to remove it).

### Running more than one

Device ID keys everything that must stay distinct per device: the MQTT client
id, the topic namespace (`loctekdesk/<device id>/...`), the HA device
identifier and entity `unique_id`s, and the Wi-Fi/mDNS hostname. Give each desk
its own Device ID (lower-case `[a-z0-9_]`, e.g. `study_desk` / `standing_desk`)
via the portal and they coexist cleanly on the same broker - one firmware build
serves any number of them. Device name is just the friendly label shown in HA.

## Entities exposed to Home Assistant

| Entity | Type | Notes |
| --- | --- | --- |
| Target height | number | slider, absolute height in cm |
| Height | sensor | decoded desk height |
| WiFi signal | sensor | diagnostic |
| Last restart | sensor | diagnostic; when the device last restarted |
| Stop | button | halt a move: slider seeks, and preset/sit/stand travel (by pressing a preset key, which cancels it - as on the handset); can't stop a button held on the handset |
| Preset 1/2, Sit, Stand | button | stored positions |
| Memory, Wake screen | button | |
| Child lock | switch | tracks the desk's real state (the handset's "LOC" display) |
| Alarm | switch | sit-stand reminder; tracks the desk's real state (the handset's blinking "=XX" display); off is sent as the 3 s hold the desk requires |
| Cruise speed, Coast deceleration, Tap gain (up/down) | sensor | diagnostic, disabled by default; the learned motion model, for watching it converge (see [below](#height-seeking--self-calibration)) |
| Reset calibration | button | wipe the learned motion model (see [below](#height-seeking--self-calibration)) |
| Firmware | update | titled with the OTA channel; while an update is available it links to a GitHub comparison with the installed version (otherwise to the channel's release page); Install downloads and flashes the latest, with a progress bar |
| Check for updates | button | re-read the OTA channel's version now instead of waiting for the next poll |
| Wi-Fi setup | button | reboot into the captive portal |
| Restart | button | reboot the ESP |

The device has no clock, so for **Last restart** it publishes its uptime and
Home Assistant converts that into a timestamp. It sends it only when it
connects and when Home Assistant restarts, so the entity's state changes only
on a restart.

All state is published retained, and sent again whenever the device
reconnects to the broker, so a broker that restarts without persistence
doesn't leave entities stuck unknown or unavailable.

Entities removed from the firmware disappear from Home Assistant on their own:
after connecting, the device deletes any retained discovery config under its
Device ID that it didn't publish itself. Keep the Device ID specific to the
desk - another device publishing discovery under the same ID would lose its
entities too.

The desk ignores movement commands while child-locked, so every
movement-related entity (target height, stop, the preset/sit/stand/memory
buttons and the alarm switch) is marked unavailable - greyed out in HA -
while the lock is on, rather than silently doing nothing.

## Height seeking & self-calibration

The desk's protocol has no native "go to height" command - it only streams the
handset display while moving. Absolute-height moves (the Target height slider)
are therefore closed-loop: the firmware drives the desk toward the target,
predicts how far it will coast after the drive stops, and cuts the drive early
so the coast lands on the target; any remaining error is closed with short
correction taps.

The predictions come from a small per-desk motion model
([`lib/DeskProtocol/MotionModel.*`](lib/DeskProtocol)) that learns the desk's
terminal speed, coast deceleration and tap gain - separately per direction -
from every seek it performs. Learned values persist on flash
(`src/MotionStore.*`) so calibration survives power cycles, and the **Reset
calibration** button wipes them back to the compile-time seeds in
[`src/config.h`](src/config.h). Fresh devices err on the undershoot side by
design, so early seeks finish with a forward tap instead of overshooting and
reversing.

## Hardware / pins

Two boards are supported, each with its own PlatformIO environment and pin set
(`src/config.h`):

| Function | Wemos D1 mini (`d1_mini`) | ESP32 dev board (`esp32dev`) |
| --- | --- | --- |
| UART TX → desk RX | D5 / GPIO14 | GPIO17 |
| UART RX ← desk TX | D6 / GPIO12 | GPIO16 |
| Screen wake (PIN20) | D2 / GPIO4 | GPIO23 |

Both run the desk link at 9600 baud over different transports: the ESP8266 has
only one hardware UART (kept free for USB debug logging), so it runs the link
over `SoftwareSerial`; the ESP32 has spare hardware UARTs and runs it on UART2
directly. `src/DeskUart.*` and `src/Platform.*` hide these (and the WiFi/OTA/TLS
API) differences behind small board-agnostic shims.

## Build & flash

[PlatformIO Core](https://docs.platformio.org/en/latest/core/) is a command-line
build tool (not an IDE - the IDE is an optional VS Code extension we don't use):

```bash
pip install -r requirements.txt   # PlatformIO, at the version CI builds with
pio run -e d1_mini  -t upload    # flash a Wemos D1 mini (ESP8266) over USB
pio run -e esp32dev -t upload    # flash an ESP32 dev board over USB
pio device monitor               # watch debug logs (115200)
```

Run the unit tests - protocol decoder, motion model, motion planner and the
state-tracking helpers - on your machine (no hardware needed):

```bash
pio test -e native
```

## Over-the-air updates

CI builds and tests both boards on every push and on pull requests from forks
(see [`firmware.yml`](.github/workflows/firmware.yml)), and publishes a
**rolling release** tagged `<branch>-latest` - updated in place on each build,
with two binaries per board attached - that's the OTA channel devices poll:

```
https://github.com/lexbrugman/loctekmotion-esp/releases/download/master-latest/firmware-d1_mini.bin
https://github.com/lexbrugman/loctekmotion-esp/releases/download/master-latest/firmware-esp32dev.bin
https://github.com/lexbrugman/loctekmotion-esp/releases/download/master-latest/version.txt           # short commit SHA, shared by both boards
```

`firmware-<board>.bin` is the app-only image OTA flashes. Each board also gets
a `firmware-<board>-full.bin` for a first install over USB without building
from source - it includes the bootloader and partition table, so flash it at
offset 0x0:

```bash
esptool.py write_flash 0x0 firmware-esp32dev-full.bin
```

- On boot and every 6 hours the device fetches `version.txt` and reports it to
  the **Firmware** update entity in Home Assistant - it does not install
  anything on its own. The **Check for updates** button re-reads it on demand
  instead of waiting for the next poll. Checks and installs block the
  firmware for a few seconds, so they wait until the desk has stopped moving. Pressing **Install** on the Firmware
  entity downloads and flashes its own board's `firmware-*.bin`
  (`cfg::kFirmwareAsset` - never the other board's, since that would brick it).
- While the published version differs from the installed one, the Firmware
  entity links to a GitHub comparison of the two commits - what installing
  would add. After a force push that link can stop working once GitHub
  prunes the old commit, except on the default branch, whose archive
  releases keep every build's commit.
- The build version (`-DFW_VERSION`) is the short commit SHA, so the running
  firmware's version always matches the commit it was built from.
- `kOtaBaseUrl` is built from `FW_OTA_REPO` and `FW_OTA_CHANNEL`, which CI
  injects as the repo it's running in (`<owner>/<repo>`) and `<branch>-latest`
  for the branch being built - so a binary always tracks the repo and channel
  it came from. Flash a feature-branch build onto a test device and it keeps
  following that branch from then on, without touching production devices.
  Local/dev builds and forks fall back to this upstream repo's
  `master-latest`.

These are CI-managed rolling tags, not hand-rolled releases. Pushes to the
default branch also archive an untouched `master-<timestamp>-<commit-sha>`
release with the same assets, so every build a production device may have run
stays browsable in chronological order; feature branches only get their
rolling channel, and a branch's releases are pruned automatically when the
branch is deleted (see [`cleanup.yml`](.github/workflows/cleanup.yml)).

## License

[MIT](LICENSE)
