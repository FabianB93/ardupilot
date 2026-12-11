# esp32s3plane parameters

All names were checked against the parameter definitions in this repository.
Values marked **default** are set in [defaults.parm](defaults.parm). Values marked
**to set** depend on the aircraft and are not set by the board.

## ExpressLRS / CRSF (SERIAL3, UART1)

| Parameter | Value | |
|---|---|---|
| `SERIAL3_PROTOCOL` | 23 (RCIN) | default |
| `RSSI_TYPE` | 3 (ReceiverProtocol) | default, RSSI and link quality from CRSF |

The receiver TX is connected to GPIO6 and its RX to GPIO16. The CRSF baud rate is
detected by the RC protocol code, `SERIAL3_BAUD` is not used for it. CRSF
telemetry (link statistics, battery, GPS, flight mode) is sent on the same
port. The telemetry functions are linked into the firmware.

## GPS (SERIAL4, I2C/DDC)

| Parameter | Value | |
|---|---|---|
| `SERIAL4_PROTOCOL` | 5 (GPS) | default |
| `GPS1_TYPE` | 1 (AUTO) | default |
| `GPS1_RATE_MS` | 200 | ArduPilot default, 5 Hz. Reduce it only after measuring the I2C1 load |

`SERIAL4_BAUD` has no effect, the receiver is read through I2C.

## Compass

| Parameter | |
|---|---|
| `COMPASS_ORIENT` / `COMPASS_ORIENT2` / `COMPASS_ORIENT3` | **to set**. The hwdef uses `ROTATION_NONE` for both IIS2MDC sensors, the real orientation is not known yet |
| `COMPASS_PRIO1_ID` | **to set** after the calibration, to prefer the external compass of the GPS Deck. The internal compass stays available as a second compass |
| `COMPASS_USE2` / `COMPASS_USE3` | **to set**, to use or ignore a compass for yaw |

The compasses are found by their bus and device identifiers. The external
compass is on I2C1 and flagged as external in the hwdef.

## Battery (INA260 on I2C1)

| Parameter | Value | |
|---|---|---|
| `BATT_MONITOR` | 21 (INA2XX) | default |
| `BATT_I2C_BUS` | 1 | the hwdef sets this as the parameter default, because the backend default 0 is the PCA9685 bus |
| `BATT_I2C_ADDR` | 0 (probe) | the INA260 is found at 0x40 |
| `BATT_CAPACITY` | **to set** | mAh |
| `BATT_LOW_VOLT`, `BATT_CRT_VOLT` | **to set** | depend on the cell count |
| `BATT_LOW_MAH`, `BATT_CRT_MAH` | **to set** | |
| `BATT_FS_LOW_ACT`, `BATT_FS_CRT_ACT` | **to set** | failsafe actions |

The INA260 measures only the current that passes through its internal 2 mOhm shunt.
Whether the aircraft current passes through it depends on the wiring of the
Power Deck. See [HARDWARE.md](HARDWARE.md).

## Servo outputs and ESC

The logical outputs follow the map in the hwdef:

| Output | Hardware | Suggested function (**to set**) |
|---|---|---|
| `SERVO1` | PCA9685 LED7 | 4 Aileron |
| `SERVO2` | PCA9685 LED6 | 4 Aileron (second aileron, with `SERVO2_REVERSED`) |
| `SERVO3` | GPIO18 (ESC) | 70 Throttle (ArduPlane default) |
| `SERVO4` | PCA9685 LED5 | 79 VTailLeft |
| `SERVO5` | PCA9685 LED10 | 80 VTailRight |
| `SERVO6` | PCA9685 LED9 | spare |
| `SERVO7` | PCA9685 LED8 | spare |

V-tail mixing is done by ArduPlane. It is selected by the functions 79 and 80.
Use `SERVOn_MIN`, `SERVOn_MAX`, `SERVOn_TRIM` and `SERVOn_REVERSED` for the end points.
`SERVO_RATE` (default 50 Hz) sets the frequency. The PCA9685 has one frequency for all of
its channels, the ESC output can have its own.

## MSP DisplayPort and OSD (SERIAL5, SC16IS740)

| Parameter | Value | |
|---|---|---|
| `SERIAL5_PROTOCOL` | 42 (DisplayPort) | default |
| `SERIAL5_BAUD` | 115 (115200) | default |
| `OSD_TYPE` | 5 (MSP_DISPLAYPORT) | default |
| `MSP_OPTIONS` | **to verify on the VTX** | |

The settings that the Walksnail Avatar needs beyond these have not been tested.

## Failsafe

| Parameter | |
|---|---|
| `THR_FAILSAFE` | 1 is the ArduPlane default, loss of the CRSF link triggers the RC failsafe |
| `THR_FS_VALUE` | **to set** if the receiver output at failsafe is used |
| `FS_SHORT_ACTN`, `FS_LONG_ACTN` | **to set** |

The pre-arm checks are not bypassed by the board. Verify the actions with the propeller removed.

## Logging (SD card)

| Parameter | |
|---|---|
| `LOG_BACKEND_TYPE` | file logging is the board default (`HAL_LOGGING_BACKENDS_DEFAULT`), MAVLink logging is available too |
| `LOG_DISARMED`, `LOG_FILE_DSRMROT` | **to set** |

The log directory is `/SDCARD/APM/LOGS`. Without a mounted card nothing is logged to a file.
