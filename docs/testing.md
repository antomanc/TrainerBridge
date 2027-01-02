# Testing

## Host tests

```bash
make test       # g++ with C++17, nothing else
make sanitize   # same, with AddressSanitizer + UndefinedBehaviorSanitizer (what CI runs)
make check      # sanitize, then the real firmware build with all warnings
```

`tests/run.sh` compiles the real `TrainerBridge.ino` and helper modules against the doubles in
`tests/stubs/`. The doubles only stand in for the hardware and the Bluetooth stack: they record
notifications, indications and trainer writes per connection, and let a test trigger NimBLE
callbacks. They are not a NimBLE emulator. CI compiles the firmware against the real pinned
ESP32 core and NimBLE-Arduino, which is the API compatibility check.

`tests/firmware_test.cpp` runs named tests in order, as one session. Covered:

- Module self-checks (trainer matcher, LED, speed model).
- Board pins. The whole suite runs twice, as the standard board and as the ATOM Lite, where the
  RGB LED colours are checked too.
- Scanning: ignoring other devices and other TrainerBridges, 8 s scans, the 3 s retry.
- Plug and play: the closest FTMS trainer wins and is remembered; a remembered trainer
  ignores closer ones; the BOOT button (3 s hold, fires once) forgets it and picks again.
- Settings: `set` validates, saves and applies (or asks for a reboot); names keep their case;
  pinning by MAC or name re-targets the trainer link; settings survive a reboot; `reset`
  erases them.
- Connecting: subscriptions, Request Control sent to the trainer, its reply not forwarded.
- Two clients: identical CPS, CSC and FTMS telemetry; advertising pauses at two clients.
- Cadence and speed source: crank counts and timestamps in CSC and CPS, missing cadence,
  telemetry gaps, CPS without virtual speed, and optional trainer speed/distance relay
  (with virtual fallback, zero-speed fallback, monotonic wheel revolutions and timestamps).
- Control Point: Request Control forwarded until the trainer grants control (with retries)
  and answered locally once acquired; local Reset and Start answers, Start forwarded to the
  trainer; ERG and simulation forwarded, with the response sent only to the sender;
  mismatched, failed, timed-out and late responses; a response that arrives before the
  trainer write returns; empty and oversized writes; failures not broadcast to other clients.
- Wheel control points (CPS and CSC): Set Cumulative Value moves the shared wheel
  count; invalid and unsupported requests; answers go only to the sender.
- Sleep: off by default, setting validation, the whole idle time, no advertising during probes,
  waking by pedalling, button or a setting, and no old target after waking.
- 20 trainer disconnect/reconnect cycles without re-initialising NimBLE: queued and in-flight
  commands fail to their senders, 0 W is sent, and the client is reused.
- Failed connection and failed subscription return to scanning.
- Command queue: per-client coalescing, payload bounds and capacity.

Not covered: the radio, NimBLE and FreeRTOS internals, real concurrency between the
Bluetooth host task and `loop()`, timing on the device and memory over a long ride.

## Hardware checklist

Run this after changes to Bluetooth, Control Point or connection handling, and after a core or
NimBLE upgrade. It needs an ESP32, a trainer, a Garmin and an app.

1. **Boot**: flash, open `make monitor`. The module self-checks pass, the trainer is found by
   name or MAC, and the LED blinks then turns solid.
2. **Reconnects**: with the Garmin and an app paired, power-cycle the trainer at least 20
   times. Each time: 0 W on loss, rediscovery, fresh telemetry, advertising back, and no
   crash, watchdog reset or heap growth (`status`).
3. **Two clients**: Garmin and app together. Power, speed and distance reach both; one
   disconnecting and rejoining doesn't interrupt the other.
4. **Plug and play**: on a board with no saved settings, the bridge picks the trainer by
   itself and `config` shows its MAC. Hold BOOT 3 s: fast blink, reconnect. With a second
   FTMS device or TrainerBridge nearby, check it doesn't get picked. Change settings from the
   web page and check they survive a power cycle.
5. **Control**: ERG target, simulation grade, Start/Stop and Reset against the real trainer.
   Resistance changes, and only the sending app gets the response. Disconnect each side while
   a command is pending, and repeat after a trainer reconnect.
6. **Cadence and speed source**: with a trainer that reports cadence, compare RPM on a paired
   watch with the trainer at a steady cadence, then coast and resume. Check for spikes after a
   reconnect. With a trainer that omits cadence, check that a separate cadence sensor still works.
   Switch `speed_source` between `virtual` and `trainer` from the web page and verify speed,
   distance and reconnect continuity on the watch.
7. **Sleep**: `set sleep_min 1`, stop pedalling. After a minute the app and Garmin are
   disconnected and the bridge is not visible to them, also while `status` shows a probe
   (`asleep: true`, `realConnected: true`). Pedal: it wakes and the Garmin reconnects.

## History

- **2026-10-07**: ESP32 Arduino 3.3.10 → 3.3.12 and NimBLE-Arduino 2.5.0 → 2.5.1. No API
  changes affect the firmware. NimBLE 2.5.1's scan-response timer fix concerns host
  re-initialisation, which TrainerBridge never does (it calls `NimBLEDevice::init` once).
  Hardware checklist not yet run on these versions.
