# esp32s3plane implementation status

**verified** = checked by a build or by reading the code, **untested** = implemented and built,
but never run on the hardware. No hardware test result exists yet, nothing was flashed.

## Build results

| Target | Result |
|---|---|
| `esp32s3plane`, `./waf plane` | builds, `ardupilot.bin` 0x1d36b0 bytes, 39 % of the 3 MB application partition free |
| `esp32s3plane --debug` | builds, 0x1d4730 bytes |
| `esp32s3drone` | builds, `ardupilot.bin` 0x1db150 bytes, identical to the size before the changes, camera functions present |
| `esp32s3devkit` | builds, `ardupilot.bin` 0x1df920 bytes |
| Plane ELF | no `esp_camera_init` or `ap_h264_streamer_run`, PSRAM enabled (`CONFIG_SPIRAM=y`) |

The plane build prints warnings of the shared `sdkconfig.defaults` about unknown camera
options. They are harmless.

## Completed (built, untested)

| Phase | Item | Notes |
|---|---|---|
| 0 | Schematic and repository analysis | [HARDWARE.md](HARDWARE.md) |
| 1 | Board `esp32s3plane`, camera and brushed outputs off, VS Code tasks | camera components are built only when `HAL_ESP32_H264_STREAMING` is defined |
| 2 | BMI088, BME280, IIS2MDC configuration | the generated probes were read, no code change needed. The BMP280 backend accepts the BME280 chip id |
| 3 | INA260 | existing INA2xx backend, bus 1 set in the hwdef, `BATT_MONITOR` in `defaults.parm` |
| 4 | MCP23S08 chip-selects in the ESP32 SPI driver | `GPIOExpander_MCP23S08`, `SPIDevice` |
| 4 | PCA9685 and hybrid RCOutput, seven logical outputs | `RCOutput_PCA9685`, `RCOutput_Hybrid` |
| 5 | ExpressLRS on UART1 as SERIAL3, RMT input removed | existing CRSF code |
| 6 | MAX-M10S through I2C/DDC as SERIAL4, external IIS2MDC | `UARTDriver_I2C_DDC` |
| 7 | SC16IS740 as SERIAL5 | `UARTDriver_SC16`, polling |
| 8 | MSP DisplayPort defaults | existing MSP and OSD code |
| 9 | Code review of the new code | three findings were fixed (see below) |
| 11 | SD card for logging | `SdCardSPI`, `SPIDevice::set_chip_select()`, mounted at `/SDCARD`; a second review found two bugs that were fixed |
| 10 | Documentation | this directory |

## Review findings that were fixed

1. Chip-selects of devices without a driver were left floating. They are now driven inactive.
2. The ESC output used the safety mask by native instead of logical channel. `RCOutput::safety_adjust()` was added.
3. A failed deselect was not repeated. It is now tried three times.

## Architectural decisions

See [ARCHITECTURE.md](ARCHITECTURE.md). The main ones:
- The hybrid output derives from the native RCOutput, because Util casts `hal.rcout`.
- All I2C and SPI traffic of the PCA9685, the GPS and the SC16IS740 is done in the bus threads.
- The SPI bus thread runs at priority 4.
- The DDC adapter and the SC16IS740 driver are generic serial ports.
- Defaults are given with `defaults.parm`, only values verified against the repository.

## Known issues and limitations

- The MCP23S08 pin assignment is derived from the picture of the schematic and has to be checked.
- Orientation of the BMI088 and both IIS2MDC is a placeholder.
- The PCA9685 cannot be disabled by the flight controller and its oscillator is not calibrated.
- The MAX-M10S UART pins share their nets with the ExpressLRS UART on the GPS Deck.
- The SD card driver (`SdCardSPI`) has never run on a card. It uses single block transfers only, so the write speed is
  limited. The log rate and the effect on the SC16IS740 during block writes have to be measured.
- The nRF24L01P and the flow connector have no driver.
- The CRSF thread ownership of the ESP32 `UARTDriver` and the I2C and SPI timing are not measured.
- Not measured: CPU load, loop timing, bus utilisation, heap and stack margins, the latency through the MCP23S08.
- The WiFi credentials in the hwdef are copied from the drone board.

## Open questions

- Netlist check of the MCP23S08 outputs and the GPS Deck UART nets.
- VTX supply and the Walksnail MSP options.

## Next steps

1. Flash on request and run the peripheral tests of [TEST_PLAN.md](TEST_PLAN.md), in the order I2C, GPS, battery, outputs, ELRS, SC16IS740.
2. Measure the timing and resource values and write the results here.
3. Calibrate the PCA9685 oscillator and determine the sensor orientations.
