# esp32s3plane test plan

Passing a build is not a flight readiness criterion. Every test with actuators is done with the propeller removed.
No hardware test has been done yet, see [IMPLEMENTATION_STATUS.md](IMPLEMENTATION_STATUS.md).

## Build verification

1. `./waf configure --board=esp32s3plane` and `./waf plane`, then with `--debug`.
2. The same for `esp32s3drone` and `esp32s3devkit`: they must still build.
3. The plane firmware must not contain `esp_camera_init` or `ap_h264_streamer_run`.

## Peripheral tests (one at a time, serial console and MAVLink)

| Test | Expected result |
|---|---|
| Boot log | `MCP23S08: ready`, no `PCA9685` or `SC16` failure messages |
| I2C scan of both buses | 0x18, 0x69, 0x1E, 0x40 on I2C0; 0x77, 0x40 (INA260), 0x42, 0x1E on I2C1 with the decks |
| IMU, baro, compass | sensors healthy, 400 Hz or more IMU rate, `COMPASS` shows two devices with the GPS Deck |
| INA260 | voltage and current match a bench supply and a meter, current sign is positive |
| GPS | fix and satellites in QGroundControl, `GPS1_RATE_MS` effective |
| SC16IS740 | loopback of TX to RX at 115200 baud returns the data, SPI at the scope shows the select pulse |
| MSP DisplayPort | the OSD appears in the Walksnail VRX |
| SD card | `SD: card with N sectors` and `sdcard is mounted` in the boot log, `/SDCARD/APM/LOGS` exists, a log file grows while armed and disarmed; test a card without a card, a non-FAT card, and a card removed while logging |
| ExpressLRS | channels in QGroundControl, link quality, battery and GPS in the radio telemetry |

## Output tests

1. Scope on GPIO18 and the six PCA9685 outputs: 50 Hz, 1000 to 2000 us within 2 % of the commanded width.
   If it is not, correct `HAL_ESP32_PCA9685_OSC_HZ`.
2. No pulses on any output during power-up and reboot, and with the transmitter off.
3. Disarmed: ESC and servos at their configured disarmed values.
4. Servo reversal, trim, V-tail mixing and the output order SERVO1..7 against the table in [HARDWARE.md](HARDWARE.md).

## Timing measurements

- Main loop rate and the maximum loop time with all peripherals active, I2C0 and I2C1 utilisation, SPI duty,
  CPU load per task, free internal heap and stack margins (`APM_*` tasks).
- Latency of the SPI transfer through the MCP23S08.
- I2C0 jitter of the IMU callback while the PCA9685 is written.

## Failure injection

| Failure | Check |
|---|---|
| ELRS receiver off | RC failsafe, action as configured |
| GPS Deck unplugged | GPS lost message, no stall of the main loop |
| INA260 unplugged | battery monitor unhealthy, no stall |
| PCA9685 I2C line shorted | the I2C0 recovery, IMU still sampled, messages rate limited |
| SC16IS740 or VTX unplugged | no change in flight tasks, OSD only |
| WiFi disconnected | flight control unaffected |
| Reset by the watchdog | outputs return to the safe values, PCA9685 re-initialised |

## Ground tests

Pre-arm checks pass without being bypassed, arming and disarming, throttle failsafe, a range check of the RC link.

## Flight readiness criteria

All tests above passed with recorded results, the hardware discrepancies in [HARDWARE.md](HARDWARE.md)
resolved or accepted, and the unknown sensor orientations determined.
