# esp32s3plane

ArduPlane board for the custom ESP32-S3 flight controller with Power Deck and
GPS Deck Mini. It is derived from `esp32s3drone`, which stays unchanged.

The implementation is incremental. See [IMPLEMENTATION_STATUS.md](IMPLEMENTATION_STATUS.md)
for what works, and [HARDWARE.md](HARDWARE.md) for the schematic reference.

## Supported hardware (current state)

- ESP32-S3-WROOM-1U-N16R8
- BMI088 (I2C0), IIS2MDC (I2C0), BME280 (I2C1)
- Power Deck: PCA9685 servo outputs (I2C0), INA260 battery monitor (I2C1), SC16IS740 UART (SPI)
- GPS Deck: u-blox MAX-M10S through I2C/DDC and an external IIS2MDC (I2C1)
- Native ESC PWM on GPIO18, seven logical outputs SERVO1..SERVO7
- ExpressLRS receiver (CRSF) on UART1, GPIO6 RX / GPIO16 TX
- MSP DisplayPort OSD for a Walksnail Avatar VTX on the SC16IS740 UART
- SD card on SPI for logging (`/SDCARD/APM/LOGS`)
- WiFi MAVLink (TCP port 5760 on the access point)

Documents: [HARDWARE.md](HARDWARE.md), [ARCHITECTURE.md](ARCHITECTURE.md),
[PARAMETERS.md](PARAMETERS.md), [TEST_PLAN.md](TEST_PLAN.md),
[IMPLEMENTATION_STATUS.md](IMPLEMENTATION_STATUS.md).

All functions are built but not tested on the hardware.

The OV2640 camera, H.264 streaming and the four brushed motor outputs are
disabled on this board.

## Build

```sh
unset IDF_PATH
source modules/esp_idf/export.sh
./waf configure --board=esp32s3plane
./waf plane -j$(nproc)
```

Debug build:

```sh
./waf configure --board=esp32s3plane --debug
./waf plane -j$(nproc)
```

Output: `build/esp32s3plane/esp-idf_build/` (`ardupilot.bin`, `ardupilot.elf`, `flash_args`).

## Flash

```sh
cd build/esp32s3plane/esp-idf_build
python -m esptool --chip esp32s3 --port /dev/ttyUSB0 --baud 115200 write_flash @flash_args
```

The VS Code tasks `ArduPilot: Flash ESP32-S3 Plane` and
`ArduPilot: Build and Flash ESP32-S3 Plane` do the same.

## Debug

Use the VS Code task `ArduPilot: Start OpenOCD` (native USB JTAG) and the launch
configuration `ArduPlane ESP32-S3 Plane: Debug`.

## Power

The flight controller is supplied from the Power Deck 5 V output (VOUT).
Do not connect the flight controller VBAT input directly to a 2S-3S battery,
the on-board LDOs do not support this voltage.

All initial actuator and ESC tests must be done with the propeller removed.
