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

#include "UARTDriver_I2C_DDC.h"

#ifdef HAL_ESP32_GPS_DDC_BUS

#include <AP_Math/AP_Math.h>
#include <stdio.h>

extern const AP_HAL::HAL &hal;

using namespace ESP32;

void UARTDriver_I2C_DDC::_begin(uint32_t b, uint16_t rxS, uint16_t txS)
{
    // the baud rate has no meaning on I2C, it is only reported back
    baud = b;
    if (initialised) {
        return;
    }

    rx_buf.set_size(MAX(rxS, DEFAULT_RX_SIZE));
    tx_buf.set_size(MAX(txS, DEFAULT_TX_SIZE));

    dev = hal.i2c_mgr->get_device(bus, address, 400000, false, 10);
    if (!dev) {
        printf("GPS DDC: no I2C device\n");
        return;
    }
    dev->set_retries(1);
    dev->register_periodic_callback(HAL_ESP32_GPS_DDC_POLL_US,
                                    FUNCTOR_BIND_MEMBER(&UARTDriver_I2C_DDC::timer, void));
    initialised = true;
}

void UARTDriver_I2C_DDC::_end()
{
    // the bus callback cannot be removed, it stops transferring
    initialised = false;
    rx_buf.clear();
    tx_buf.clear();
}

// writes are asynchronous and bounded, so there is nothing to wait for
void UARTDriver_I2C_DDC::_flush()
{
}

uint32_t UARTDriver_I2C_DDC::txspace()
{
    return initialised ? tx_buf.space() : 0;
}

uint32_t UARTDriver_I2C_DDC::_available()
{
    return initialised ? rx_buf.available() : 0;
}

ssize_t UARTDriver_I2C_DDC::_read(uint8_t *buffer, uint16_t count)
{
    if (!initialised) {
        return -1;
    }
    return rx_buf.read(buffer, count);
}

size_t UARTDriver_I2C_DDC::_write(const uint8_t *buffer, size_t size)
{
    if (!initialised) {
        return 0;
    }
    return tx_buf.write(buffer, size);
}

bool UARTDriver_I2C_DDC::_discard_input()
{
    rx_buf.clear();
    return true;
}

uint64_t UARTDriver_I2C_DDC::receive_time_constraint_us(uint16_t nbytes)
{
    // the data is only known to have arrived before it was read from the receiver
    return last_rx_us;
}

// read what the receiver has queued, at most one chunk
bool UARTDriver_I2C_DDC::read_stream()
{
    uint8_t reg = REG_BYTES_AVAILABLE;
    uint8_t count_bytes[2];
    if (!dev->transfer(&reg, 1, count_bytes, 2)) {
        return false;
    }
    uint32_t avail = (uint32_t(count_bytes[0]) << 8) | count_bytes[1];
    if (avail == 0) {
        return true;
    }

    uint32_t n = MIN(avail, uint32_t(MAX_READ_CHUNK));
    n = MIN(n, rx_buf.space());
    if (n == 0) {
        // the reader is too slow, the receiver keeps the data meanwhile
        dropped_rx_bytes++;
        return true;
    }

    uint8_t buf[MAX_READ_CHUNK];
    reg = REG_DATA_STREAM;
    if (!dev->transfer(&reg, 1, buf, n)) {
        return false;
    }
    last_rx_us = AP_HAL::micros64();
    rx_buf.write(buf, n);
    return true;
}

// write queued data, at most one chunk. The data stream register is always
// sent first, because a data byte of 0xFD to 0xFF would be taken as an address
bool UARTDriver_I2C_DDC::write_stream()
{
    uint8_t buf[1 + MAX_WRITE_CHUNK];
    buf[0] = REG_DATA_STREAM;
    const uint32_t n = tx_buf.peekbytes(&buf[1], MAX_WRITE_CHUNK);
    if (n == 0) {
        return true;
    }
    if (!dev->transfer(buf, 1 + n, nullptr, 0)) {
        return false;
    }
    tx_buf.advance(n);
    return true;
}

// called from the I2C bus thread with the bus semaphore held
void UARTDriver_I2C_DDC::timer()
{
    if (!initialised) {
        return;
    }
    const uint32_t now = AP_HAL::millis();
    if (consecutive_failures > 0 && now - last_failure_ms < RETRY_INTERVAL_MS) {
        // not answering, probe slowly instead of occupying the bus
        return;
    }

    if (read_stream() && write_stream()) {
        consecutive_failures = 0;
        healthy = true;
        return;
    }
    consecutive_failures++;
    last_failure_ms = now;
    healthy = false;
}

#endif  // HAL_ESP32_GPS_DDC_BUS
