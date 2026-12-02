FQBN ?= esp32:esp32:esp32
PORT ?= /dev/ttyUSB0
ESP32_CORE := 3.3.12
NIMBLE := 2.5.1
ESP32_INDEX := https://espressif.github.io/arduino-esp32/package_esp32_index.json
# NimBLE's default pool of 12 buffers is tight for one trainer link plus two clients
# streaming at 4 Hz; running out stalls both incoming telemetry and Control Point traffic.
NIMBLE_FLAGS := -DCONFIG_BT_NIMBLE_MSYS1_BLOCK_COUNT=32
BUILD_PROPS := --build-property "compiler.c.extra_flags=$(NIMBLE_FLAGS)" --build-property "compiler.cpp.extra_flags=$(NIMBLE_FLAGS)"

.PHONY: check test sanitize deps compile firmware upload monitor log

check: sanitize compile ## Host tests with sanitizers, then the real firmware build

test: ## Host regression tests (C++17 compiler only)
	bash tests/run.sh

sanitize: ## Host tests with AddressSanitizer + UBSan
	SANITIZE=1 bash tests/run.sh

deps: ## Install the pinned ESP32 core and NimBLE-Arduino
	arduino-cli core update-index --additional-urls $(ESP32_INDEX)
	arduino-cli core install esp32:esp32@$(ESP32_CORE) --additional-urls $(ESP32_INDEX)
	arduino-cli lib install NimBLE-Arduino@$(NIMBLE)

compile: ## Build the firmware with all warnings
	arduino-cli compile --warnings all $(BUILD_PROPS) --fqbn $(FQBN) TrainerBridge

BOARD = $(lastword $(subst :, ,$(FQBN)))

firmware: ## Build dist/trainerbridge-<board>.bin, one file to flash at offset 0
	arduino-cli compile --warnings all $(BUILD_PROPS) --fqbn $(FQBN) --output-dir build/$(BOARD) TrainerBridge
	@mkdir -p dist
	cp build/$(BOARD)/TrainerBridge.ino.merged.bin dist/trainerbridge-$(BOARD).bin
	@echo "dist/trainerbridge-$(BOARD).bin"

upload: compile ## Build and flash (PORT=/dev/ttyUSB0)
	arduino-cli upload --port $(PORT) --fqbn $(FQBN) TrainerBridge

monitor: ## Serial console at 115200 baud
	arduino-cli monitor --port $(PORT) --config baudrate=115200

log: ## Record the serial log with timestamps to logs/ (leave running during a ride)
	@mkdir -p logs
	@f=logs/ride-$$(date +%F-%H%M).log; echo "Logging to $$f (Ctrl+C to stop)"; \
	exec 3<>$(PORT); stty -F $(PORT) 115200 raw -echo -echoe -echok -echoctl -echoke -hupcl; \
	cat <&3 | tr -d '\r' | while IFS= read -r line; do printf '%s %s\n' "$$(date +%T.%3N)" "$$line"; done | tee "$$f"
