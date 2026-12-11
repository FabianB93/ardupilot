# esp32s3plane hardware reference

Source: the schematics `ESP32 S3 Camera Drone BMI088 VBAT Capacitor`, `POWER DECK`
and `GPS Deck Mini`. Items marked **[H]** need verification on the hardware or the netlist.

## GPIO

| Signal | GPIO | Note |
|---|---|---|
| I2C0 SDA / SCL | 4 / 5 | |
| I2C1 SDA / SCL | 39 / 38 | |
| SPI SCLK / MOSI / MISO | 1 / 2 / 42 | no device is enabled yet |
| MCP_CS | 17 | chip-select of the MCP23S08 |
| MPU_INT | 8 | BMI088 INT3 |
| GPS_RXD / GPS_TXD | 6 / 16 | reserved for ExpressLRS |
| SERVO_PWM | 18 | native ESC output |
| MOT_1..MOT_4 | 15, 7, 41, 40 | not used on this board |
| USB D- / D+ | 19 / 20 | |
| U0RXD / U0TXD | 44 / 43 | CP2102N |
| Camera | 21, 3, 9, 10, 11, 12, 13, 14, 45, 46, 47, 48 | not used on this board |

GPIO35..37 belong to the octal PSRAM and are unused.

## I2C devices

| Bus | Device | Address |
|---|---|---|
| I2C0 | BMI088 accelerometer | 0x18 |
| I2C0 | BMI088 gyroscope | 0x69 |
| I2C0 | IIS2MDC (internal) | 0x1E |
| I2C0 | PCA9685 (Power Deck) | 0x40 |
| I2C1 | BME280 | 0x77 **[H]** |
| I2C1 | INA260 (Power Deck) | 0x40 |
| I2C1 | MAX-M10S (GPS Deck) | 0x42 |
| I2C1 | IIS2MDC (GPS Deck) | 0x1E |
| I2C1 | BQ27441 | 0x55, not used on this board |

## SPI

All chip-selects are driven by the MCP23S08 (SPI, address 0x40, CS = GPIO17), not by
ESP32 GPIOs. The probable assignment is **[H]**:

| MCP23S08 | Signal |
|---|---|
| GP0 | CS_RF |
| GP1 | RF_CE |
| GP2 | CS_EXT1 (SC16IS740) |
| GP3..GP5 | LEDs |
| GP6 | CS_FL |
| GP7 | CS_SD |

The MCP23S08 powers up with all pins as inputs and the schematic shows no pull-ups
on CS_EXT1, CS_FL and CS_RF. It allows at most 5 MHz at 3.3 V.
The hwdef names the pins `MCP_CS_EXT1` (GP2) and `HAL_ESP32_MCP23S08_IDLE_CS_MASK` (0xC1 for GP0, GP6, GP7).
If the netlist shows another assignment, only these lines of the hwdef change.

## HAL serial ports

| ArduPilot | Hardware |
|---|---|
| SERIAL0 | UART0 (CP2102N) |
| SERIAL1 | WiFi MAVLink |
| SERIAL3 | UART1, GPIO6 RX / GPIO16 TX, ExpressLRS |
| SERIAL4 | MAX-M10S through I2C (DDC) |
| SERIAL5 | SC16IS740 through SPI |

## Logical outputs

| ArduPilot | Hardware |
|---|---|
| SERVO1 | PCA9685 LED7 (PWM_SERVO1) |
| SERVO2 | PCA9685 LED6 (PWM_SERVO2) |
| SERVO3 | GPIO18 (ESC) |
| SERVO4 | PCA9685 LED5 (PWM_SERVO3) |
| SERVO5 | PCA9685 LED10 (PWM_SERVO4) |
| SERVO6 | PCA9685 LED9 (PWM_SERVO5) |
| SERVO7 | PCA9685 LED8 (PWM_SERVO6) |

## Power Deck

| PCA9685 channel | Signal |
|---|---|
| LED7 | PWM_SERVO1 |
| LED6 | PWM_SERVO2 |
| LED5 | PWM_SERVO3 |
| LED10 | PWM_SERVO4 |
| LED9 | PWM_SERVO5 |
| LED8 | PWM_SERVO6 |

The SC16IS740 runs in SPI mode with a 14.7456 MHz crystal, has no interrupt connection
and its TX/RX are on the CAM connector.

## Known hardware discrepancies and limitations

1. The MAX-M10S UART pins on the GPS Deck are connected to the same nets as the
   ExpressLRS UART (GPIO6/GPIO16). The UART connection must be physically separated **[H]**.
2. The INA260 shunt appears bypassed in the schematic (same net name on both sides).
   Confirmed to be a simplification of the schematic symbol only.
3. The motor current does not flow through the INA260.
4. The SERVO connector pin 2 is VBAT, not 5 V. Only connect signal and GND of an ESC.
5. The flight controller is powered from the Power Deck 5 V output, not from the battery.
6. The PCA9685 OE pin is permanently tied to GND and EXTCLK is grounded (internal
   oscillator). The ESP32-S3 cannot disable the outputs, and the PCA9685 keeps the last
   PWM values when the I2C bus fails.
7. The SD card is on the shared SPI bus with its chip-select behind the MCP23S08, so the ESP-IDF SD drivers cannot be
   used. `SdCardSPI` drives it through the HAL SPI device. While the card is busy with a block write, the SPI bus is
   not available to the SC16IS740, which has to tolerate pauses of up to the card programming time.
8. The Power Deck CAM connector provides VOUT (5 V) for the Walksnail Avatar 1S Mini Lite.
   Verify the VTX supply requirements and the 5 V current budget **[H]**.
