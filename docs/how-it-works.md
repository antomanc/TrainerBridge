# How it works

## Architecture

```text
Real trainer (FTMS 0x1826)
        │
   [BLE client]  one connection, owned by the ESP32
        ▼
  TrainerBridge (ESP32)
   ├── Power filter      Q8 EMA smoothing, calibration scale, stale-data watchdog
   ├── Speed model       flat-road physics, flywheel coasting
   └── Command queue     FreeRTOS-safe, one trainer transaction at a time
        │
   [BLE server]  several clients at once
        ├── FTMS (0x1826) ──► Zwift / MyWhoosh / TrainerDay (ERG, simulation)
        │                └──► Garmin Edge (Smart Trainer)
        ├── CSC  (0x1816) ──► Garmin speed sensor
        └── CPS  (0x1818) ──► Garmin power meter
```

The ESP32 scans for the trainer, subscribes to its Indoor Bike Data and Control Point, and
takes control of it. It then advertises its own three services. Advertising pauses at two
connected clients and resumes when one leaves.

## Choosing the trainer

1. **Saved MAC** (`trainer_mac`): connect only to that trainer, as soon as it is seen.
2. **Name filter** (`trainer_name`): connect to the first trainer whose name contains it.
3. **Automatic**: scan for the full 8 s, keep the FTMS advertiser with the strongest signal,
   connect to it at the end of the scan and, once connected, save its MAC as `trainer_mac`.
   From then on the bridge behaves as in 1, so a closer trainer switched on later (a
   neighbour's, a gym's) is ignored.

Other TrainerBridges also advertise FTMS. Each bridge adds manufacturer data `0xFFFF "TB"` to
its advertising and ignores devices that carry it (or whose name starts with
`TrainerBridge`), so two bridges never pick each other.

Holding the BOOT button (GPIO 0, GPIO 9 on C3, GPIO 39 on ATOM Lite) for 3 s, or the serial command `forget`,
removes the saved MAC and name filter, drops the trainer link and goes back to 3. The LED
blinks fast for 1.5 s to confirm.

## Settings

Settings live in NVS (namespace `trainerbridge`). At boot each one starts from its `Config.h`
default and is replaced by the saved value, if any. The serial console (`config`,
`set <key> <value>`, `reset`) and the web page, which talks to the same console over Web
Serial, are the only writers besides the automatic trainer choice. `name`, `virtual_speed` and
`speed_sensor` shape the GATT services and advertising, so they apply after a reboot.

## Bluetooth services

1. **Fitness Machine Service (FTMS `0x1826`)**
   - `0x2AD2` Indoor Bike Data: instantaneous power, speed (0.01 km/h) and total distance
     (1 m, `uint24`).
   - `0x2ACC` Fitness Machine Feature: power, resistance and total distance.
   - `0x2AD9` Control Point: target power, simulation parameters, start/stop.
   - `0x2ADA` Fitness Machine Status: reports target and simulation changes once the trainer
     has accepted them.
2. **Cycling Speed and Cadence (CSC `0x1816`)**
   - `0x2A5B` CSC Measurement: cumulative wheel revolutions and last wheel event time
     (1/1024 s), plus estimated crank revolutions and crank event time from the trainer's
     reported cadence.
   - `0x2A5C` CSC Feature and `0x2A5D` Sensor Location.
   - `0x2A55` SC Control Point: same as the Cycling Power Control Point below. Both services
     share one wheel count.
3. **Cycling Power Service (CPS `0x1818`)**
   - `0x2A63` Cycling Power Measurement: instantaneous power in watts, wheel data and crank
     revolution data derived from trainer cadence when available.
   - `0x2A66` Cycling Power Control Point, present with virtual speed on: *Set Cumulative
     Value* for the wheel revolutions. Answered by the bridge, only to the sender; other
     requests get *Op Code Not Supported*.

## Control Point

App commands go through a queue and reach the trainer from the main loop, never from a
Bluetooth callback (a blocking write there can deadlock the NimBLE host task).

- **Request Control** and **Reset** are answered by the bridge; it requested control of the
  trainer itself when it connected. **Start/Resume** is answered right away and also
  forwarded to the trainer.
- **Target power, simulation, resistance, stop**: queued and sent one at a time. The app
  gets the trainer's own response, only on its connection. Repeated updates from the same
  app are merged while queued, so a slider drag sends only the latest value.
- Writes to the trainer are asynchronous: `loop()` never blocks on the trainer, and only one
  write is outstanding at a time. A write left unanswered for 5 s rebuilds the trainer link.
- Target power, simulation and resistance are retried twice (timeout 1.5 s, write error, or
  *Control Not Permitted*, which first re-sends Request Control). After that, or when the
  trainer disconnects or the queue is full, the app gets *Operation Failed*. A late answer
  after a timeout is dropped.
- The client that most recently set a target power owns ERG: simulation, resistance and stop
  from another client are answered locally and never reach the trainer.
- The last command the trainer accepted is replayed after every reconnect, so a workout
  continues at the right target.

## Watchdogs

- No trainer data for 3 s: Garmin and the app are sent 0 W.
- No trainer data for 5 s (it streams at 4 Hz even when idle): the trainer link is dropped and
  rebuilt. If that disconnect does not complete within 10 s, the ESP32 restarts.
- Rare events (connections with their parameters, disconnect reasons, retries, failures,
  watchdogs) are always printed with a millisecond timestamp. `make log` records them to
  `logs/` during a ride.
- Responses with no recipient (serial console commands, or an app that left) are never
  broadcast to other clients.

## Sleep

Off by default. With `sleep_min` set, after that many minutes without pedalling (no power and no
cadence) the bridge drops the trainer, the app and the Garmin, stops advertising and turns the
LED off (the ATOM Lite's RGB LED gives a short flash every 6 s). It is a low-activity mode, not
ESP32 deep sleep: the serial console keeps working.

Asleep, it scans for 2 s every 10 s. A trainer can keep advertising with nobody on it, so when
it finds yours it only probes: it connects, watches the data for 4 s and leaves again if nobody
is pedalling, then pauses for 20 s. It never advertises during a probe.

Pedalling wakes it, usually within half a minute, and so does a short press of BOOT or changing
a setting. Apps and the Garmin can find the bridge again only after that, and the ERG target of
the previous ride is not restored.

## Speed and distance

By default (`speed_source=virtual`), the bridge estimates flat-road speed and distance from your
power so every trainer behaves consistently, including in ERG mode. Setting `speed_source=trainer`
(from the web settings page or serial console) relays the trainer's instantaneous speed and total
distance from FTMS Indoor Bike Data when available, falling back to the virtual model for any
missing or zero-while-pedalling field.

On a flat road with no wind, the virtual model balances power at the wheel against rolling
resistance and aerodynamic drag:

$$P_{\text{wheel}} = \left(C_{\text{rr}} \cdot m \cdot g\right) v + \left(\frac{1}{2} \cdot \rho \cdot C_d A\right) v^3$$

| | | |
|---|---|---|
| Total mass $m$ | 85 kg | rider 75 kg + bike 10 kg |
| Rolling resistance $C_{\text{rr}}$ | 0.004 | performance road tyre on smooth asphalt |
| Drag area $C_d A$ | 0.32 m² | endurance position on the hoods |
| Air density $\rho$ | 1.225 kg/m³ | sea level |
| Drivetrain efficiency | 98% | |
| Coasting | 1.5 m/s² | smooth slow-down when you stop pedalling, so Garmin doesn't auto-pause |

| Power | Speed |
|---|---|
| 100 W | ≈ 26.0 km/h |
| 150 W | ≈ 30.5 km/h |
| 200 W | ≈ 34.0 km/h |
| 250 W | ≈ 36.9 km/h |
| 300 W | ≈ 39.4 km/h |

All constants are in [`Config.h`](../TrainerBridge/Config.h).

## Status LED

| LED | Meaning |
|---|---|
| Blinking (1 Hz) | Searching for or connecting to the trainer |
| Solid | Trainer connected, ready for apps and Garmin |
| Off | No power, asleep (`sleep_min`), or the LED is disabled in `Config.h` |

Set `STATUS_LED_BLINK_WHILE_SCANNING = false` to keep it off until connected.

The ATOM Lite build (`FQBN=esp32:esp32:m5stack_atom`) uses the board's RGB LED instead:

| RGB LED | Meaning |
|---|---|
| White | Starting up |
| Blinking blue | Searching for the trainer |
| Short blue flash every 6 s | Asleep (`sleep_min`) |
| Solid blue | Trainer found, connecting |
| Yellow | Trainer connected, no app or Garmin yet |
| Green | Trainer and at least one app or Garmin connected |
| Magenta | Button held: trainer forgotten |

## Source layout

```text
TrainerBridge/
├── TrainerBridge.ino          Entry point: GATT services, scanning, connection and Control Point state
├── Config.h                   User settings and physics constants
├── FtmsConstants.h            UUIDs, opcodes and flags
├── PowerFilter.h/.cpp         Power smoothing, scaling and stale watchdog
├── CommandQueue.h/.cpp        Critical-section-protected coalescing command queue
├── TrainerMatcher.h/.cpp      Trainer choice: saved MAC, name, closest FTMS; bridge marker
├── Settings.h/.cpp            Runtime settings in NVS, validated, Config.h defaults
├── LongPress.h                BOOT button hold detection
├── VirtualSpeedModel.h/.cpp   Speed/distance model and CSC wheel event timing
├── StatusLed.h/.cpp           Non-blocking status LED
└── RgbStatusLed.h             Status by colour on boards with an RGB LED (ATOM Lite)
tests/
├── run.sh                     Builds and runs the host tests (SANITIZE=1 for ASan/UBSan)
├── firmware_test.cpp          Named scenario tests against the real sketch
└── stubs/                     Arduino, NimBLE and FreeRTOS test doubles
```
