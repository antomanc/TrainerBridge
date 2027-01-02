# TrainerBridge

[![Downloads](https://img.shields.io/endpoint?url=https://antomanc.github.io/stats/badges/TrainerBridge.json)](https://antomanc.github.io/stats/)
[![Release](https://img.shields.io/github/v/release/antomanc/TrainerBridge?include_prereleases&label=firmware)](https://github.com/antomanc/TrainerBridge/releases/latest)
[![CI](https://github.com/antomanc/TrainerBridge/actions/workflows/ci.yml/badge.svg)](https://github.com/antomanc/TrainerBridge/actions)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

**Turn an ESP32 into a Bluetooth bridge that lets Zwift or MyWhoosh and your Garmin use the same smart trainer at the same time.**

Many trainers accept only one Bluetooth connection at a time, so you pick: ERG mode in the app, or power
and speed on your Garmin. TrainerBridge connects to the trainer once and re-publishes it as a
new device that **several apps and bike computers can pair with at once**. Apps keep full control
(ERG, simulation grade), and Garmin gets power, speed and distance without GPS or extra sensors.
Cadence is relayed too when the trainer reports it; trainer-reported speed and distance can
optionally be used instead of the virtual model (`speed_source=trainer`).

<p align="center"><img src="docs/how-it-works.svg" alt="The trainer connects once to TrainerBridge on an ESP32, which re-publishes it to Zwift for control and to a Garmin for power, speed and distance" width="100%"></p>

**[Install it from your browser →](https://antomanc.github.io/TrainerBridge/)** No programming:
an ESP32 board, a USB cable and Chrome or Edge.

> **Tested** on a classic ESP32 DevKit with a Decathlon Van Rysel D100, a Garmin Forerunner 970,
> Zwift and MyWhoosh. Other Bluetooth FTMS trainers, Garmin Edge computers and FTMS apps should
> work but haven't been tried yet: [see compatibility](#compatibility) and tell us how it goes.

## Why

Riding indoors with an app *and* a bike computer usually means compromises:
- the trainer drops the Garmin as soon as Zwift connects, or the other way round
- no speed or distance on the Garmin indoors, because there's no GPS and no wheel sensor
- ride data split between the app and your Garmin history, and no **Garmin Training Effect**,
  Training Load or Training Status for indoor rides done in Zwift
- a separate power meter or speed sensor just to record the ride twice

TrainerBridge sits in between and gives everyone what they need from one trainer connection.

## What you get

| | |
|---|---|
| **Apps** | Zwift, MyWhoosh and other FTMS apps see a controllable trainer: ERG target power, simulation grade, start/stop, routed to the real trainer |
| **Garmin** | Watches (and, untested, Edge computers) pair it as a **Smart Trainer** (power, speed, distance, cadence, and optional ERG control), or as separate **Power** and **Speed** sensors |
| **Garmin-only workouts** | Skip Zwift or MyWhoosh for a quick session: start an ERG workout or set a target power straight from your Garmin, with virtual speed and distance and no re-pairing |
| **Speed & distance** | Physics-based virtual speed on a flat road (CdA, rolling resistance, 85 kg rider + bike), with flywheel coasting so Garmin doesn't auto-pause |
| **Multi-client** | App and Garmin connected together; each gets the same telemetry, and control responses go only to the client that sent the command |
| **Recovery** | Trainer power-cycled? Clients get 0 W immediately, and the bridge keeps scanning and reconnects on its own |
| **Status LED** | Blinks while searching, solid once the trainer is connected. No serial monitor needed |
| **Diagnostics** | Serial console with live status, power calibration and manual ERG commands |

## Install

### From your browser (easiest)

1. Get a classic **ESP32 DevKit** board (ESP32-WROOM-32, often sold as "ESP32 DevKit V1",
   about 5–10 €) and a USB data cable. ESP32-S2, S3, C3 and C6 boards are not supported yet.
2. Open **[antomanc.github.io/TrainerBridge](https://antomanc.github.io/TrainerBridge/)** in
   Chrome or Edge on a computer, plug in the board and click **Install**.
3. Power the board from any USB charger near the trainer. That's it.

If the board isn't detected, install the USB driver for its chip (CP210x or CH340) and try
another cable: many are charge-only.

The firmware file is also attached to each [GitHub release](https://github.com/antomanc/TrainerBridge/releases).
Download counts are on the [stats page](https://antomanc.github.io/stats/).

### From source

You need an ESP32 (the classic ESP32, e.g. a DevKit V1), a USB cable and
[Arduino CLI](https://arduino.github.io/arduino-cli/) (or the Arduino IDE with
ESP32 Arduino core **3.3.12** and NimBLE-Arduino **2.5.1**).

```bash
git clone https://github.com/antomanc/TrainerBridge && cd TrainerBridge
make deps                          # install the pinned core and library (once)
make upload PORT=/dev/ttyUSB0      # build with all warnings and flash
make monitor                       # optional: serial console at 115200 baud
```

**M5Stack ATOM Lite** (community-tested): add `FQBN=esp32:esp32:m5stack_atom` to `make upload`,
or pick the board *M5Atom* in the Arduino IDE. Its RGB LED then
[shows the state by colour](docs/how-it-works.md#status-led) and its button works as BOOT.

## Use it

Turn on the trainer near the bridge. The LED blinks while the bridge looks for it and stays on
once connected. The first time, the bridge picks the **closest** Bluetooth FTMS trainer (other
TrainerBridges are ignored) and remembers it, so it never connects to a neighbour's trainer.
To pick again (new trainer, wrong one), **hold the BOOT button for 3 seconds**: the LED blinks
fast and the bridge searches again.

Then pair your devices with **TrainerBridge-XXXX** (the last four characters differ on every
board):

**Garmin Edge or watch**: *Settings > Sensors > Add Sensor > Smart Trainer*, pick
TrainerBridge-XXXX. You get power, speed and distance over one connection, plus cadence when the
trainer reports it. If asked for a wheel size, use **2096 mm**. (Alternatively, add it as a
*Speed/Cadence* sensor and a *Power* sensor.) When paired as a Smart Trainer, you can also run
ERG workouts or set a target power directly from the Garmin without opening Zwift or MyWhoosh.
Some watches (such as the fenix 7 and epix Pro series) only list Bluetooth trainers as a *Power*
sensor: pairing as *Power* still gives you power, cadence, speed and distance (v0.2.1+).

**Zwift, MyWhoosh**: in the pairing screen, choose TrainerBridge-XXXX for both
**Controllable** and **Power Source**.

## Compatibility

What has actually been ridden. Tried another combination?
[Report it](https://github.com/antomanc/TrainerBridge/issues/new?template=compatibility.yml),
whether it worked or not.

| Trainer | Bike computer / watch | App | Result |
|---|---|---|---|
| Van Rysel D100 | Garmin Forerunner 970 | Zwift | ✅ Works |
| Van Rysel D100 | Garmin Forerunner 970 | MyWhoosh | ✅ Works |
| Schwinn 800IC | Garmin fenix 7X | None (Power sensor pairing, v0.2.1+) | ✅ Works (#15) |
| Domyos Training Bike 900 (TB900) | Garmin Edge 1050 | None (resistance untested) | ✅ Works (#18) |
| Van Rysel D100 | Garmin Edge (any) | any | ❔ Untested, should work |
| Other Bluetooth FTMS trainer | any | any | ❔ Untested, should work |

TrainerBridge is most useful with trainers that accept **only one Bluetooth connection** and
have no ANT+, like the D100: without it, the app and your Garmin can't both connect.
Trainers that speak only proprietary protocols (no FTMS) are not supported.

## TrainerBridge or QZ?

[QZ (qdomyos-zwift)](https://github.com/cagnulein/qdomyos-zwift) is a much larger, mature open-source
app (GPL-3.0) that also sits between your equipment and Zwift. It solves a wider problem, so it is
often the better choice. In short:

| | TrainerBridge | QZ |
|---|---|---|
| Runs on | A dedicated ESP32 board (about 5–10 €), flashed once from the browser | An app on Android, iOS, macOS or Linux, including a headless Raspberry Pi |
| Price | Free, plus the board | Paid on the app stores; free if you build it yourself |
| Equipment | Bluetooth FTMS trainers only | A long list of bikes, treadmills, ellipticals and rowers, many with proprietary Bluetooth protocols |
| Gets data to a Garmin | Bluetooth: the Garmin pairs the bridge as a Smart Trainer, or as Power and Speed sensors, and records the ride itself (tested on a Forerunner 970) | ANT+ broadcast from an Android device that can transmit ANT+ (built in or a USB stick), a Bluetooth power sensor mode, or a FIT upload to Garmin Connect after the workout |
| Extras | Virtual speed and distance for the Garmin; otherwise it only relays | Virtual gears, Zwift Click/Play, Peloton, workouts, GPX and video, Strava upload, and a lot more |
| During the ride | Nothing to keep open | QZ keeps running on a phone, tablet, computer or Pi; on Android, battery settings can stop it in the background |

**Use QZ** if your trainer or bike isn't a Bluetooth FTMS device, if you want virtual gears or any
of its other features, or if you already have an Android device that can transmit ANT+.

**Use TrainerBridge** if you have a single-connection Bluetooth FTMS trainer like the D100 and only
want Zwift or MyWhoosh and your Garmin connected at the same time, from a small board that stays
plugged in next to the trainer, with nothing else to set up or keep open.

This comparison is based on QZ's README and FAQ as of December 2026; check
[its docs](https://github.com/cagnulein/qdomyos-zwift/tree/master/docs/faq) for the current details.

## FAQ

**How do I get Garmin Training Effect when I train with Zwift?**
Record the ride on your Garmin while Zwift controls the trainer. Training Effect, Training
Load, Training Status and recovery time are computed by the watch or Edge during an activity it
records itself; a ride that Zwift or MyWhoosh uploads to Garmin Connect doesn't give you the same
on-device metrics. With TrainerBridge the Garmin records an *Indoor Bike* activity with real power,
speed and distance while Zwift keeps ERG and simulation. Training Effect relies mostly on heart
rate, so pair a heart rate strap (or use the watch's wrist sensor).

**Can Zwift and my Garmin connect to the trainer at the same time?**
Only if the trainer accepts several connections, or has ANT+ for the Garmin. Many budget trainers
(like the Decathlon Van Rysel D100) accept a single Bluetooth connection: whoever connects first
wins. TrainerBridge takes that one connection and shares it with Zwift (or MyWhoosh, TrainerDay)
and your Garmin.

**My trainer has ANT+ FE-C. Do I need this?**
Probably not: pair the Garmin over ANT+ and Zwift over Bluetooth. TrainerBridge is for trainers
that are Bluetooth-only and single-connection.

**Can I train with just my Garmin, without Zwift or MyWhoosh?**
Yes. Pair TrainerBridge as a *Smart Trainer* and your Garmin can control the trainer directly in
ERG (structured workouts or a manual target power) for a quick session with no app open, while
still giving you virtual speed, distance and power calibration without re-pairing anything. Just
use one controller at a time: the bridge keeps the last client that set a target power in charge
of ERG.

**Will the ride appear twice in Garmin Connect?**
If Zwift also uploads to Garmin Connect, yes. Turn off the app's Garmin upload or delete one.

**Is the speed on the Garmin the same as in Zwift?**
No. The bridge computes a flat-road speed from your power; Zwift uses its own course and gradient.

**Garmin Edge pairs it only as a power meter, without speed.**
Add it as a *Smart Trainer* instead, which carries power, speed and distance. Follow
[#4](https://github.com/antomanc/TrainerBridge/issues/4) for Edge 1030 and epix Gen 2.

**Which trainers work?**
Bluetooth trainers that speak FTMS (Fitness Machine Service). The Van Rysel D100 is the one that
has been ridden; other FTMS trainers should work but are untested. Trainers that use only a
proprietary protocol are not supported. See [Compatibility](#compatibility), and please report
what you try.

**Which ESP32 board do I need?**
A classic ESP32 DevKit (ESP32-WROOM-32, often sold as "ESP32 DevKit V1"), about 5–10 €, and a USB
data cable. ESP32-S2, S3, C3 and C6 boards are not supported yet.

**Do I need ANT+, an account or an app?**
No. Everything is Bluetooth, so your Garmin must support Bluetooth sensors, as recent Edge
computers and sports watches do. There is no account and no internet connection: the board only
talks Bluetooth to the trainer and your devices.

## Configure

No configuration is needed. To change something, open the
[web page](https://antomanc.github.io/TrainerBridge/#settings) with the board plugged in by USB
(Chrome or Edge), or use the serial console. Settings are saved on the ESP32 and survive
reflashing the same firmware; `reset` erases them.

| Key | Default | |
|---|---|---|
| `trainer_mac` | learned | Connect only to this trainer. Learned automatically the first time; `forget` or the BOOT button clears it |
| `trainer_name` | empty | Connect to the first trainer whose Bluetooth name contains this text (e.g. `RYSEL`), instead of the closest one |
| `name` | `TrainerBridge-XXXX` | Bluetooth name apps and Garmin see (max 20 characters) |
| `power_scale` | `1.00` | Multiply the trainer's watts, if it reads high or low (0.5 to 2.0) |
| `mass_kg` | `85` | Rider + bike, for the virtual speed |
| `wheel_mm` | `2096` | Wheel circumference: match the wheel size set on your Garmin (700x25c) |
| `virtual_speed` | `on` | Physics-based speed and distance |
| `speed_sensor` | `on` | Speed sensor service for Garmin |
| `sleep_min` | `0` | Minutes without pedalling before the bridge [sleeps](docs/how-it-works.md#sleep): it disconnects everything and waits for you to pedal. `0` = never (up to 240) |

`name`, `virtual_speed` and `speed_sensor` apply after a reboot; the rest apply at once.

The factory defaults, and the advanced settings (CdA, rolling resistance, coasting, status
LED pin, BOOT button, connection parameters), are in
[`TrainerBridge/Config.h`](TrainerBridge/Config.h). A saved setting wins over `Config.h`.
[→ How it works](docs/how-it-works.md) explains the model and the Bluetooth services.

## Serial console

Open the serial port at 115200 baud (`make monitor`):

```
status                Connection, power, virtual speed, distance and control queue state
config                Saved settings, one key=value per line
set <key> <value>     Save a setting; an empty value restores the factory default
forget                Forget the trainer and pick the closest one again (= BOOT button)
reset                 Erase all saved settings and reboot
reboot                Restart the bridge
scale 1.05            Power calibration until reboot (testing)
p 200                 Send an ERG target of 200 W to the trainer (testing)
adv / noadv           Start or stop advertising to apps and Garmin
```

## Design

- **One trainer connection, many clients.** The ESP32 is the only device that talks to the
  trainer, so apps and Garmin never fight over it.
- **The trainer has the last word.** ERG and simulation commands are queued, sent one at a
  time, and the app gets the trainer's real answer, not an optimistic one. Commands that time
  out or hit a disconnect fail right away instead of leaving the app waiting.
- **Answers go to whoever asked.** Control responses are sent only to the client that sent
  the command, so the Garmin never sees an app's traffic (Garmin drops sensors that send
  unexpected indications).
- **Never blocks the Bluetooth stack.** Writes to the trainer happen in the main loop, not in
  Bluetooth callbacks. State shared between the two is locked.
- **Fails safe.** If the trainer disappears, every client sees 0 W immediately, not a frozen
  number.

## Development

```bash
make test       # host tests: the real sketch against Arduino/NimBLE test doubles (g++ only)
make check      # tests with AddressSanitizer + UBSan, then the real firmware build
```

The host tests run the actual firmware code through scanning, reconnecting 20 times, two
clients at once, and FTMS success, failure, timeout and late-response cases. They can't test the
radio, so hardware changes still need a ride on a real trainer:
[→ docs/testing.md](docs/testing.md). See [CONTRIBUTING.md](CONTRIBUTING.md) and
[CHANGELOG.md](CHANGELOG.md).

## Also by the author

Three Android apps, also open source (GPL-3.0), local-first and without an account:
[Ameki](https://github.com/antomanc/ameki) (weather widgets),
[Tameki](https://github.com/antomanc/tameki) (expenses and subscriptions) and
[Kateki](https://github.com/antomanc/kateki) (calorie and macro tracker).

## License

[GPL-3.0](LICENSE) © 2026 Antonio Mancini

*TrainerBridge is an independent project, not affiliated with or endorsed by Garmin,
Decathlon, Van Rysel, Zwift, MyWhoosh or TrainerDay.*
