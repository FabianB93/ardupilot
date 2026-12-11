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
  Chip-select driver for an MCP23S08 SPI GPIO expander.

  On boards such as esp32s3plane the chip-selects of the other devices on
  the SPI bus are outputs of the expander, which itself sits on the same bus
  and has a native ESP32 chip-select. An ESP32 SPI device whose chip-select
  is MCP_GPn is selected by writing the expander output latch before the
  transfer and deselected by writing it again after the transfer.
*/

#pragma once

#include "AP_HAL_ESP32.h"

#ifdef HAL_ESP32_MCP23S08_CS

#include "Semaphores.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"

// SPIDeviceDesc.cs values at or above this value are expander pins
#define ESP32_MCP23S08_CS_BASE 0x100
#define MCP_GP0 (ESP32_MCP23S08_CS_BASE + 0)
#define MCP_GP1 (ESP32_MCP23S08_CS_BASE + 1)
#define MCP_GP2 (ESP32_MCP23S08_CS_BASE + 2)
#define MCP_GP3 (ESP32_MCP23S08_CS_BASE + 3)
#define MCP_GP4 (ESP32_MCP23S08_CS_BASE + 4)
#define MCP_GP5 (ESP32_MCP23S08_CS_BASE + 5)
#define MCP_GP6 (ESP32_MCP23S08_CS_BASE + 6)
#define MCP_GP7 (ESP32_MCP23S08_CS_BASE + 7)

#ifndef HAL_ESP32_MCP23S08_SPEED_HZ
// the device allows 5 MHz at 3.3 V
#define HAL_ESP32_MCP23S08_SPEED_HZ 4000000U
#endif

namespace ESP32
{

class MCP23S08CS
{
public:
    static bool is_expander_pin(int cs)
    {
        return cs >= ESP32_MCP23S08_CS_BASE;
    }

    /*
      configure the expander once the SPI bus is initialised. cs_mask is the
      set of expander outputs used as chip-selects, they are driven high
      before they become outputs
     */
    bool init(spi_host_device_t host, gpio_num_t cs_gpio, uint8_t cs_mask);

    // drive the chip-select of an expander pin active (low) or inactive (high)
    bool select(uint8_t pin);
    bool deselect(uint8_t pin);

    bool is_ready() const
    {
        return ready;
    }

private:
    static constexpr uint8_t OPCODE_WRITE = 0x40;
    static constexpr uint8_t OPCODE_READ = 0x41;
    static constexpr uint8_t REG_IODIR = 0x00;
    static constexpr uint8_t REG_OLAT = 0x0A;
    static constexpr uint8_t DESELECT_TRIES = 3;

    bool write_register(uint8_t reg, uint8_t value);
    bool read_register(uint8_t reg, uint8_t &value);
    bool transfer(const uint8_t *tx, uint8_t *rx);
    bool update_pin(uint8_t pin, bool high);

    spi_device_handle_t handle = nullptr;
    gpio_num_t cs_gpio = GPIO_NUM_NC;
    // shadow of the output latch, protected by sem
    uint8_t olat = 0;
    uint8_t cs_mask = 0;
    bool ready = false;
    Semaphore sem;
};

}

#endif  // HAL_ESP32_MCP23S08_CS
