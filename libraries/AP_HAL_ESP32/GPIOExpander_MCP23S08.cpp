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

#include <AP_HAL/AP_HAL.h>

#include "GPIOExpander_MCP23S08.h"

#ifdef HAL_ESP32_MCP23S08_CS

#include <string.h>
#include <stdio.h>

using namespace ESP32;

bool MCP23S08CS::init(spi_host_device_t host, gpio_num_t _cs_gpio, uint8_t _cs_mask)
{
    WITH_SEMAPHORE(sem);

    cs_gpio = _cs_gpio;
    cs_mask = _cs_mask;
    ready = false;

    // the expander chip-select is a native GPIO, kept inactive until used
    gpio_reset_pin(cs_gpio);
    gpio_set_direction(cs_gpio, GPIO_MODE_OUTPUT);
    gpio_set_level(cs_gpio, 1);

    spi_device_interface_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.mode = 0;
    cfg.clock_speed_hz = HAL_ESP32_MCP23S08_SPEED_HZ;
    cfg.spics_io_num = -1;
    cfg.queue_size = 2;
    if (spi_bus_add_device(host, &cfg, &handle) != ESP_OK) {
        printf("MCP23S08: spi_bus_add_device failed\n");
        return false;
    }

    // the latch is written before the pins become outputs so that no chip
    // is selected by a glitch. The outputs power up as inputs.
    olat = cs_mask;
    if (!write_register(REG_OLAT, olat) ||
        !write_register(REG_IODIR, uint8_t(~cs_mask))) {
        printf("MCP23S08: write failed\n");
        return false;
    }

    uint8_t latch = 0;
    uint8_t dir = 0;
    if (!read_register(REG_OLAT, latch) ||
        !read_register(REG_IODIR, dir) ||
        latch != olat || dir != uint8_t(~cs_mask)) {
        printf("MCP23S08: not responding (olat=0x%02x iodir=0x%02x)\n",
               (unsigned)latch, (unsigned)dir);
        return false;
    }

    ready = true;
    printf("MCP23S08: ready, chip-select mask 0x%02x\n", (unsigned)cs_mask);
    return true;
}

// one 3-byte transaction with the native chip-select of the expander
bool MCP23S08CS::transfer(const uint8_t *tx, uint8_t *rx)
{
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    t.length = 24;
    t.rxlength = 24;
    memcpy(t.tx_data, tx, 3);

    if (spi_device_acquire_bus(handle, portMAX_DELAY) != ESP_OK) {
        return false;
    }
    gpio_set_level(cs_gpio, 0);
    const esp_err_t err = spi_device_transmit(handle, &t);
    gpio_set_level(cs_gpio, 1);
    spi_device_release_bus(handle);

    if (err != ESP_OK) {
        return false;
    }
    if (rx != nullptr) {
        memcpy(rx, t.rx_data, 3);
    }
    return true;
}

bool MCP23S08CS::write_register(uint8_t reg, uint8_t value)
{
    const uint8_t tx[3] { OPCODE_WRITE, reg, value };
    return transfer(tx, nullptr);
}

bool MCP23S08CS::read_register(uint8_t reg, uint8_t &value)
{
    const uint8_t tx[3] { OPCODE_READ, reg, 0 };
    uint8_t rx[3] {};
    if (!transfer(tx, rx)) {
        return false;
    }
    value = rx[2];
    return true;
}

bool MCP23S08CS::update_pin(uint8_t pin, bool high)
{
    if (!ready || pin > 7 || (cs_mask & (1U << pin)) == 0) {
        return false;
    }
    WITH_SEMAPHORE(sem);
    const uint8_t next = high ? (olat | (1U << pin)) : (olat & ~(1U << pin));
    if (!write_register(REG_OLAT, next)) {
        return false;
    }
    olat = next;
    return true;
}

bool MCP23S08CS::select(uint8_t pin)
{
    return update_pin(pin, false);
}

bool MCP23S08CS::deselect(uint8_t pin)
{
    // a chip-select that stays active would leave the device on the bus
    for (uint8_t i = 0; i < DESELECT_TRIES; i++) {
        if (update_pin(pin, true)) {
            return true;
        }
    }
    return false;
}

#endif  // HAL_ESP32_MCP23S08_CS
