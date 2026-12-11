# esp32s3plane architecture

The board reuses the ESP32 HAL, ArduPlane and the existing drivers. Board specific
code is in `libraries/AP_HAL_ESP32` and enabled by hwdef defines, so
other ESP32 boards are not affected.

## Serial ports

| ArduPilot | Hardware | Driver |
|---|---|---|
| SERIAL0 | UART0, CP2102N | `UARTDriver` |
| SERIAL1 | WiFi, MAVLink TCP | `WiFiDriver` |
| SERIAL3 | UART1 GPIO6/GPIO16, ExpressLRS | `UARTDriver` |
| SERIAL4 | MAX-M10S through I2C (DDC) | `UARTDriver_I2C_DDC` |
| SERIAL5 | SC16IS740 through SPI | `UARTDriver_SC16` |

The order of `ESP32_SERIAL` lines in the hwdef is the index in the UART table:
index 0 is the console, index 1 is SERIAL3. The WiFi link does not depend on
any other port.

## SPI and the MCP23S08 chip-selects

SCLK GPIO1, MOSI GPIO2, MISO GPIO42. All chip-selects of the devices on the bus are outputs of an
MCP23S08 (see `GPIOExpander_MCP23S08`), which is on the same bus with GPIO17 as its chip-select.

- A device uses `MCP_GPn` as its chip-select in `ESP32_SPIDEV`. `SPIDeviceDesc::cs` holds a GPIO
  number, or `ESP32_MCP23S08_CS_BASE + n` for an expander output.
- A transfer is: write the output latch (select), release the bus handle for
  the device transfer, then write the latch again (deselect). The expander
  latch is written while the SPI bus is not held by the device, because the
  bus handle blocks other devices.
- Callers hold the bus semaphore for the whole sequence, as for every SPI device.
  The expander also has a lock for its latch copy.
- `SPIDeviceManager::early_init()` creates the bus from `HAL_ESP32_Class::run()`, so the outputs are
  made inactive early. The latch is written before the pins become outputs. The pins in
  `HAL_ESP32_MCP23S08_IDLE_CS_MASK` belong to devices without a driver and are driven inactive too.
- The initialisation reads the registers back. Without a response, selecting a device fails and the transfer
  returns false.
- Cost: two extra SPI transactions per transfer. They have not been measured on the target.

## SD card

The ESP-IDF `sdspi` driver needs a native chip-select and its own SPI device, so it cannot share this bus. `SdCardSPI`
runs the SD SPI-mode protocol on the `sdcard` HAL SPI device and registers it as a FatFs disk with
`ff_diskio_register`, then mounts it at `/SDCARD` through the ESP-IDF VFS. The existing mount and retry code in `SdCard.cpp` and the IO
thread is used: the mount is tried again every 3 s while disarmed and no card is mounted. Logs go to
`/SDCARD/APM/LOGS`.

- A command, its response and the data of a block form one chip-select cycle. `SPIDevice::set_chip_select()` holds the
  chip-select (and the bus) across transfers, and `clock_pulse()` sends the power-up clocks with the chip-select inactive.
- The card is initialised at 400 kHz (CMD0, CMD8, ACMD41, CMD58, CMD9) and then runs at the high speed of the device (10 MHz).
  Version 1, version 2 and high capacity cards are handled.
- Only single block commands (CMD17, CMD24) are used, which is simple but slower than multi-block transfers.
  Every block write waits until the card has programmed it.
- Without a card the commands time out after 20 ms each, so a retry does not hold the bus for long.
- Transfers hold the bus semaphore, so the SC16IS740 and the expander wait until the current block is done.

## Actuator outputs

`RCOutput_Hybrid` derives from the native `RCOutput` (MCPWM, used for GPIO18). Util
accesses the native class through `hal.rcout`, so the hybrid has to be one.

- `HAL_ESP32_RCOUT_MAP` maps each ArduPilot output to a native pin or a PCA9685 channel.
- `write`, `read`, `set_freq`, `enable_ch` and `disable_ch` are routed by the map. The
  corked write and push follow the same path. Aircraft mixing stays in ArduPlane.
- The safety switch state is applied for both backends using the logical channel number.
  `RCOutput::safety_adjust()` is the hook for that.

`PCA9685Output` only stores values in the main thread. The I2C bus thread writes the channels in
one burst every 20 ms when they changed, configures the device, and every second checks
that the device is awake and rewrites the outputs. A failed transfer starts the
configuration again every 500 ms. The prescaler uses the nominal 25 MHz of the internal
oscillator, which can be changed with `HAL_ESP32_PCA9685_OSC_HZ`.

Start-up: the PCA9685 outputs are off from power-up on and after each configuration until the first
values were written. Outputs of a running PCA9685 are only stopped when the bus thread
configures it, which is after the first RCOutput initialisation.

## GPS through I2C

`UARTDriver_I2C_DDC` looks like a serial port to AP_GPS, so the u-blox backend and its
configuration are reused. The bus thread polls every 10 ms: it reads the number of waiting bytes
(registers 0xFD/0xFE) and reads at most 96 bytes from the data stream (0xFF), and writes at most 32 bytes. Every write starts with 0xFF, because a data byte of 0xFD to
0xFF at the start of a write would be taken as a register address. After a failure the receiver
is only probed every 200 ms. The GPS is on I2C1, so it does not share a bus with the IMU.

## SC16IS740

`UARTDriver_SC16` polls the FIFOs from the SPI bus thread every 2 ms (a FIFO of 64 bytes holds
5.5 ms at 115200 baud). It reads the FIFO levels first and then transfers the bytes in one
chip-select cycle. The divisor for 14.7456 MHz is 8 at 115200 baud, and rates with an
error of more than 2 % are refused. A device that lost its configuration is found by reading LCR
every second and is configured again. The SPI bus thread has the low priority 4 (`HAL_ESP32_SPI_BUS_PRIORITY`),
so a busy or missing VTX cannot delay the flight critical tasks. Buffers are fixed in size and allocated at start.

## Tasks

The existing task layout is used unchanged (see `Scheduler.h`): main task at priority 24, timer and UART tasks at 23, RCIN, I2C and IO at 5. The SPI bus thread of this board is at 4. The
I2C0 and I2C1 buses have their own threads, so the GPS and battery monitor do not delay the IMU.
No priority of the existing tasks was changed.

## Camera

`HAL_ESP32_H264_STREAMING` is not defined, so the video task is not created. The ESP-IDF
`CMakeLists.txt` builds the camera and H.264 components only for boards that define it,
and always builds `esp_psram`, which the camera component used to pull in. PSRAM stays enabled.

## Safety

- The brushed motor gate pins are not configured, they have pull-down resistors.
- Arming checks and failsafes are those of ArduPlane, nothing is bypassed.
- The PCA9685 cannot be disabled by the flight controller and keeps its last pulses when I2C fails.
  This cannot be solved in software. Connecting its output enable pin to a GPIO of the
  expander would allow it.
