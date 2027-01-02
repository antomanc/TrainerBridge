#pragma once

#include <stdint.h>
#include <Arduino.h>

// =====================================================
// BOARD
// =====================================================

// M5Stack ATOM / ATOM Lite: selected by its Arduino board, `make ... FQBN=esp32:esp32:m5stack_atom`.
// RGB status LED on GPIO 27, button on GPIO 39. Every other board uses the defaults below.
#if defined(ARDUINO_M5STACK_ATOM)
#define BOARD_HAS_RGB_STATUS_LED 1
static constexpr int8_t RGB_STATUS_LED_PIN = 27;
#else
#define BOARD_HAS_RGB_STATUS_LED 0
#endif

// =====================================================
// USER SETTINGS
// =====================================================

// Keep this 0 for stability. Set 1 only while debugging.
#define DEBUG_LOG 0

// Everything in this section is a factory default. The settings marked [runtime] can be
// changed without recompiling (serial console `set`, or the web page) and are saved on the
// ESP32; a saved value wins over the one here. `reset` goes back to these defaults.

// [runtime: name] Bluetooth name apps and Garmin see. With DEVICE_NAME_ADD_SUFFIX the last
// four hex digits of the ESP32's Bluetooth MAC are appended ("TrainerBridge-A1B2"), so two
// bridges in the same room can be told apart.
static constexpr char DEVICE_NAME[] = "TrainerBridge";
static constexpr bool DEVICE_NAME_ADD_SUFFIX = true;

// Trainer selection:
// 1. [runtime: trainer_mac] When set, connect only to this trainer MAC.
// 2. [runtime: trainer_name] When set, connect to the first trainer whose Bluetooth name
//    contains this text (case-insensitive), e.g. "RYSEL".
// 3. Otherwise (plug and play): scan, pick the FTMS trainer with the strongest signal
//    (the closest one), ignoring other TrainerBridges, and remember its MAC as trainer_mac.
//    Hold the BOOT button for BOOT_BUTTON_HOLD_MS, or send `forget`, to pick again.
static constexpr char TARGET_NAME_CONTAINS[] = "";
static constexpr char TARGET_MAC[] = "";

// BOOT button: held this long, the bridge forgets its trainer and searches again.
// GPIO 0 on ESP32 / ESP32-S3 DevKits, GPIO 9 on ESP32-C3, GPIO 39 on ATOM Lite. Pressed = LOW.
static constexpr bool ENABLE_BOOT_BUTTON = true;
#if defined(CONFIG_IDF_TARGET_ESP32C3)
static constexpr int8_t BOOT_BUTTON_PIN = 9;
#elif defined(ARDUINO_M5STACK_ATOM)
static constexpr int8_t BOOT_BUTTON_PIN = 39;
#else
static constexpr int8_t BOOT_BUTTON_PIN = 0;
#endif
// GPIO 34-39 of the classic ESP32 have no internal pull-up; the ATOM Lite has one on the board.
static constexpr uint8_t BOOT_BUTTON_MODE = BOOT_BUTTON_PIN >= 34 && BOOT_BUTTON_PIN <= 39 ? INPUT : INPUT_PULLUP;
static constexpr unsigned long BOOT_BUTTON_HOLD_MS = 3000;

// =====================================================
// HARDWARE / STATUS LED
// =====================================================

// Enable onboard/external LED for visual status indication. This is a plain on/off LED:
// boards with an RGB status LED use that one instead.
static constexpr bool ENABLE_STATUS_LED = !BOARD_HAS_RGB_STATUS_LED;

// GPIO pin for the status LED.
// On most ESP32 DevKit V1 boards, the built-in blue LED is on GPIO 2.
#if defined(LED_BUILTIN)
static constexpr int8_t STATUS_LED_PIN = LED_BUILTIN;
#else
static constexpr int8_t STATUS_LED_PIN = 2;
#endif

// True if driving HIGH turns the LED ON (standard DevKit V1).
// Set false if the LED is wired active-LOW.
static constexpr bool STATUS_LED_ACTIVE_HIGH = true;

// When true: blinks at 1 Hz while searching/connecting to the trainer.
// When false: stays OFF until the real trainer is connected.
static constexpr bool STATUS_LED_BLINK_WHILE_SCANNING = true;

// [runtime: power_scale] Measured-power calibration. 1.00 leaves the trainer watts unchanged.
static constexpr float DEFAULT_POWER_SCALE = 1.00f;

// Small display smoothing for real trainer watts.
// Alpha 1/4 keeps race/simulation response quick while reducing packet noise.
static constexpr bool SMOOTH_OUTPUT_POWER = true;
static constexpr uint8_t POWER_SMOOTHING_SHIFT = 2;
static constexpr unsigned long POWER_STALE_TIMEOUT_MS = 3000;

// =====================================================
// VIRTUAL SPEED & DISTANCE MODEL
// =====================================================

static constexpr bool ENABLE_VIRTUAL_SPEED = true;                // [runtime: virtual_speed]
static constexpr bool USE_TRAINER_SPEED = false;                  // [runtime: speed_source] false = "virtual" (default), true = "trainer" (with virtual fallback)
static constexpr bool ENABLE_CSC_SERVICE = true;                  // [runtime: speed_sensor] Broadcast standard BLE Speed Sensor (0x1816) for Garmin
static constexpr float VIRTUAL_TOTAL_MASS_KG = 85.0f;           // [runtime: mass_kg] Rider (75 kg) + Bike (10 kg)
static constexpr float VIRTUAL_CRR = 0.004f;                    // Rolling resistance coefficient
static constexpr float VIRTUAL_CDA = 0.32f;                     // Aerodynamic drag area (m^2)
static constexpr float VIRTUAL_AIR_DENSITY_KG_M3 = 1.225f;      // Sea-level air density
static constexpr float VIRTUAL_DRIVETRAIN_EFFICIENCY = 0.98f;   // 98% efficiency
static constexpr float VIRTUAL_WHEEL_CIRCUMFERENCE_M = 2.096f;  // [runtime: wheel_mm] Standard 700x25c wheel circumference
static constexpr float VIRTUAL_COASTING_DECEL_RATE = 1.5f;      // Flywheel coasting deceleration (m/s^2)

// =====================================================
// ADVANCED BLE SETTINGS
// =====================================================

static constexpr int16_t POWER_MIN_W = 0;
static constexpr int16_t POWER_MAX_W = 800;
static constexpr uint16_t POWER_STEP_W = 1;

static constexpr int16_t RESISTANCE_MIN = 0;
static constexpr int16_t RESISTANCE_MAX = 100;
static constexpr uint16_t RESISTANCE_STEP = 1;

// interval = value * 1.25 ms: 24 = 30 ms, 40 = 50 ms.
static constexpr uint16_t CONN_INTERVAL_MIN = 24;
static constexpr uint16_t CONN_INTERVAL_MAX = 40;
static constexpr uint16_t CONN_LATENCY = 0;
static constexpr uint16_t CONN_TIMEOUT = 600; // 6 s (robust supervision timeout)

// If the trainer is unstable with acknowledged Control Point writes, set false.
static constexpr bool REAL_CP_WRITE_WITH_RESPONSE = true;

// Control Point transaction timeout in milliseconds
static constexpr unsigned long CP_TIMEOUT_MS = 1500;

// Automatic retry attempts for ERG / simulation / resistance commands before failing the client
static constexpr uint8_t CP_MAX_RETRIES = 2;

// A Control Point write whose ATT response never arrives blocks every later write
// (one outstanding request per link). Past this, the trainer link is rebuilt.
static constexpr unsigned long CP_WRITE_STUCK_MS = 5000;

// The trainer sends Indoor Bike Data at ~4 Hz even when idle. Silence this long means the
// link is broken: drop and reconnect it (the last target is restored on reconnect).
static constexpr unsigned long TRAINER_SILENCE_RECONNECT_MS = 5000;

// If a forced trainer disconnect has not completed after this long, restart the ESP32.
static constexpr unsigned long TRAINER_RECONNECT_STUCK_MS = 10000;

// Delay before scanning again after the trainer disconnects.
static constexpr unsigned long RECONNECT_SCAN_DELAY_MS = 500;

// =====================================================
// SLEEP
// =====================================================

// [runtime: sleep_min] Minutes without pedalling before the bridge goes to sleep; 0 = never.
// Asleep, it drops the trainer and every client, does not advertise, and only looks for the
// trainer now and then. Pedalling or a short press of the BOOT button wakes it.
static constexpr uint16_t DEFAULT_SLEEP_MIN = 0;
static constexpr uint16_t SLEEP_MIN_MAX = 240;

// While asleep: a short scan, then a long pause.
static constexpr uint32_t SLEEP_SCAN_MS = 2000;
static constexpr unsigned long SLEEP_SCAN_GAP_MS = 8000;

// The trainer may keep advertising with nobody on it, so once found it is only probed:
// connect, watch its data this long, and leave again if nobody is pedalling. Must stay below
// TRAINER_SILENCE_RECONNECT_MS.
static constexpr unsigned long SLEEP_PROBE_MS = 4000;
static constexpr unsigned long SLEEP_PROBE_GAP_MS = 20000;

// BOOT button press that wakes the bridge (longer than contact noise).
static constexpr unsigned long SLEEP_WAKE_PRESS_MS = 50;

// Sensor Location exposed via Cycling Power Service (0x2A5D)
// 0x00 = Other, 0x0B = Rear Wheel (avoids pedal calibration prompts on Garmin)
static constexpr uint8_t CPS_SENSOR_LOCATION = 0x00;
