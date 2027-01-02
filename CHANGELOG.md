# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

## [0.3.0] - 2027-01-02

### Added
- M5Stack ATOM Lite build (`FQBN=esp32:esp32:m5stack_atom`): status by colour on its RGB LED and
  the button on GPIO 39, also published in the release assets and web installer (#19). Other
  boards are unchanged. Community-tested.
- Optional sleep (`sleep_min`, off by default, also on the web page): after that many minutes
  without pedalling the bridge disconnects everything and stops advertising. Pedalling or a short
  press of BOOT wakes it (#20).
- Compatibility table entry for Domyos Training Bike 900 (TB900) + Garmin Edge 1050 (#18) and
  Power-sensor pairing note for Garmin fenix 7 / epix Pro watches (#15).

## [0.2.1] - 2026-12-30

### Added
- Cycling Power and SC Control Points (`0x2A66`, `0x2A55`) with *Set Cumulative Value*, so
  a watch paired with the bridge only as a *Power* sensor can take speed and distance from it
  (#16). **Re-pair the sensor after updating.**
- Compatibility table entry for Schwinn 800IC + Garmin fenix 7X (#15).

## [0.2.0] - 2026-12-15

### Added
- Plug and play: with nothing configured, the bridge picks the closest Bluetooth FTMS trainer
  (strongest signal over a full scan, other TrainerBridges ignored) and remembers its MAC.
  Holding the BOOT button for 3 s (or `forget`) clears it and picks again; the LED blinks fast.
- Settings saved on the ESP32 (NVS), changeable without recompiling from the serial console
  (`config`, `set <key> <value>`, `forget`, `reset`, `reboot`) or the web page (Web Serial):
  trainer MAC or name, Bluetooth name, power scale, rider + bike mass, wheel circumference,
  speed and distance source (`virtual` / `trainer` / `off`), speed sensor. A saved value wins
  over `Config.h`.
- Cadence relay over FTMS, CPS and CSC when reported by the trainer (#12).
- Optional trainer speed and distance relay (`speed_source=trainer`, configurable from the web
  page or serial console), keeping the flat-road virtual model (`virtual`) as the default and
  fallback for missing fields (#14).
- Every TrainerBridge advertises a marker (manufacturer data `0xFFFF "TB"`) so bridges never
  connect to each other.

### Fixed
- Forward app `Request Control` commands to the trainer until control has actually been granted,
  and retry the initial `Request Control` on write failure or timeout.

### Changed
- The default Bluetooth name is `TrainerBridge-XXXX` (last digits of the ESP32's MAC), so two
  bridges can be told apart. **Re-pair your Garmin and apps once after updating.**
- `TARGET_NAME_CONTAINS` defaults to empty: the D100 is found by the automatic mode instead
  of by name.

## [0.1.0] - 2026-12-02

First release with a ready-to-flash binary and the web installer. Tested on a classic ESP32
DevKit with a Van Rysel D100, a Garmin Forerunner 970, Zwift and MyWhoosh.

### Added
- Release workflow: pushing a `v*` tag builds a single flashable `trainerbridge-esp32.bin`
  (`make firmware`) and publishes it as a GitHub release; 0.x tags are pre-releases.
- Web installer at https://antomanc.github.io/TrainerBridge/: flash the latest release from
  Chrome or Edge with ESP Web Tools, no toolchain needed (`site/`, published by `pages.yml`).
- Compatibility table in the README and a compatibility report issue form.
- CI compile checks for ESP32-S3 and ESP32-C3. Not yet tested on hardware, and their core
  config keeps the NimBLE buffer pool at 12 blocks.
- Host regression tests: the real firmware against Arduino/NimBLE test doubles, with
  sanitizers in CI (`make test`, `make sanitize`).
- `Makefile` with `check`, `deps`, `compile`, `upload` and `monitor`.
- `docs/how-it-works.md`, `docs/testing.md` with a hardware checklist, `AGENTS.md`,
  `CONTRIBUTING.md`.

### Changed
- ESP32 Arduino core 3.3.12 and NimBLE-Arduino 2.5.1.
- Start/Resume is forwarded to the trainer as well as answered locally.
- The command queue merges repeated updates only from the same client, so every app gets a
  response.

### Fixed
- A trainer that stops streaming while the link still looks up is reconnected after 5 s;
  if the disconnect never completes, the ESP32 restarts. Riders no longer stay at 0 W.
- The last accepted target power / simulation / resistance is replayed after a trainer
  reconnect, so ERG continues at the right target.
- Control Point writes are asynchronous: `loop()` no longer blocks up to 30 s on an
  unanswered write; a write unanswered for 5 s rebuilds the trainer link.
- ERG ownership goes to the client that most recently set a target power, so a second
  client (Garmin) can no longer lock the workout app out.
- NimBLE buffer pool raised from 12 to 32 blocks (`make compile`).
- Rare events are always logged with a timestamp; `make log` records a ride to `logs/`.
- Request Control is actually sent to the trainer on connection (it was skipped).
- Trainer responses must match the pending command's opcode.
- A trainer response arriving before the write returned was dropped, and the command then
  timed out.
- On trainer disconnect, pending and queued commands fail immediately instead of leaving
  apps waiting.
- Failure responses with no sender (serial console commands, or an app that left) were
  indicated to every client, including Garmin.
- Control Point transaction state is locked between the Bluetooth task and the main loop.
