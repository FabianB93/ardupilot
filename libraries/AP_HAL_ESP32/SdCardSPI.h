/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
  SD card in SPI mode on a device of the HAL SPI bus.

  The ESP-IDF sdspi driver needs a native chip-select GPIO and its own SPI
  device. Boards such as esp32s3plane have the chip-select behind a GPIO
  expander and share the SPI bus with other devices, so the card is driven
  here through the HAL SPI device instead and handed to FatFs as a disk.

  Only single block transfers are used. They are simple and safe, a write
  of a block takes as long as the card needs to program it.
*/

#pragma once

#include "AP_HAL_ESP32.h"

#ifdef HAL_ESP32_SD_SPIDEV

// mount the card at /SDCARD, true if the file system is available
bool sdcard_spidev_mount();

// unmount the file system and release the card
void sdcard_spidev_unmount();

#endif  // HAL_ESP32_SD_SPIDEV
