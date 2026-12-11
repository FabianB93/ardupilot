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

#include "UARTDriver_SC16.h"

#ifdef HAL_ESP32_SC16_SPI_DEVICE

#include <AP_Math/AP_Math.h>
#include <stdio.h>

extern const AP_HAL::HAL &hal;

using namespace ESP32;

#define SC16_READ_FLAG       0x80
#define SC16_REG_SHIFT       3
// the largest baud rate error the receiver tolerates
#define SC16_MAX_BAUD_ERROR  0.02f

uint16_t UARTDriver_SC16::divisor_for(uint32_t baud_rate)
{
    if (baud_rate == 0) {
        return 0;
    }
    // baud = xtal / (16 * divisor), with the prescaler of the device at 1
    const uint32_t div = (HAL_ESP32_SC16_XTAL_HZ + 8UL * baud_rate) / (16UL * baud_rate);
    if (div == 0 || div > 0xFFFF) {
        return 0;
    }
    const float actual = float(HAL_ESP32_SC16_XTAL_HZ) / (16.0f * div);
    if (fabsf(actual - float(baud_rate)) > SC16_MAX_BAUD_ERROR * baud_rate) {
        return 0;
    }
    return div;
}

void UARTDriver_SC16::_begin(uint32_t b, uint16_t rxS, uint16_t txS)
{
    if (b != 0 && b != baud) {
        baud = b;
        baud_changed = true;
    }
    if (initialised) {
        return;
    }

    rx_buf.set_size(MAX(rxS, MIN_RX_SIZE));
    tx_buf.set_size(MAX(txS, MIN_TX_SIZE));

    dev = hal.spi->get_device(device_name);
    if (!dev) {
        printf("SC16: no SPI device %s\n", device_name);
        return;
    }
    dev->set_speed(AP_HAL::Device::SPEED_HIGH);
    dev->register_periodic_callback(HAL_ESP32_SC16_POLL_US,
                                    FUNCTOR_BIND_MEMBER(&UARTDriver_SC16::timer, void));
    initialised = true;
}

void UARTDriver_SC16::_end()
{
    // the bus callback cannot be removed, it stops transferring
    initialised = false;
    rx_buf.clear();
    tx_buf.clear();
}

// writes are asynchronous and bounded, so there is nothing to wait for
void UARTDriver_SC16::_flush()
{
}

uint32_t UARTDriver_SC16::txspace()
{
    return initialised ? tx_buf.space() : 0;
}

uint32_t UARTDriver_SC16::_available()
{
    return initialised ? rx_buf.available() : 0;
}

ssize_t UARTDriver_SC16::_read(uint8_t *buffer, uint16_t count)
{
    if (!initialised) {
        return -1;
    }
    return rx_buf.read(buffer, count);
}

size_t UARTDriver_SC16::_write(const uint8_t *buffer, size_t size)
{
    if (!initialised) {
        return 0;
    }
    return tx_buf.write(buffer, size);
}

bool UARTDriver_SC16::_discard_input()
{
    rx_buf.clear();
    return true;
}

uint64_t UARTDriver_SC16::receive_time_constraint_us(uint16_t nbytes)
{
    return last_rx_us;
}

bool UARTDriver_SC16::read_register(uint8_t reg, uint8_t &value)
{
    const uint8_t cmd = SC16_READ_FLAG | (reg << SC16_REG_SHIFT);
    return dev->transfer(&cmd, 1, &value, 1);
}

bool UARTDriver_SC16::write_register(uint8_t reg, uint8_t value)
{
    const uint8_t buf[2] { uint8_t(reg << SC16_REG_SHIFT), value };
    return dev->transfer(buf, 2, nullptr, 0);
}

// program the baud rate divisor, which is accessed with the divisor latch bit set
bool UARTDriver_SC16::set_divisor()
{
    const uint16_t div = divisor_for(baud);
    if (div == 0) {
        printf("SC16: baud rate %u not possible\n", unsigned(baud));
        return false;
    }
    baud_changed = false;
    return write_register(REG_LCR, LCR_DIVISOR_LATCH) &&
           write_register(REG_DLL, div & 0xFF) &&
           write_register(REG_DLH, div >> 8) &&
           write_register(REG_LCR, LCR_8N1);
}

bool UARTDriver_SC16::configure()
{
    if (!write_register(REG_IOCONTROL, IOCONTROL_SOFT_RESET)) {
        return false;
    }
    hal.scheduler->delay_microseconds(1000);

    // check that the device is there, the pattern uses all bits
    uint8_t v = 0;
    if (!write_register(REG_SPR, 0x55) || !read_register(REG_SPR, v) || v != 0x55 ||
        !write_register(REG_SPR, 0xAA) || !read_register(REG_SPR, v) || v != 0xAA) {
        return false;
    }

    // 8N1, FIFOs enabled and empty, no interrupts as the pin is not connected
    if (!set_divisor() ||
        !write_register(REG_FCR, FCR_FIFO_ENABLE_RESET) ||
        !write_register(REG_IER, 0)) {
        return false;
    }
    return read_register(REG_LCR, v) && v == LCR_8N1;
}

// move what the receive FIFO holds into the receive buffer
bool UARTDriver_SC16::service_rx()
{
    uint8_t level;
    if (!read_register(REG_RXLVL, level)) {
        return false;
    }
    if (level == 0) {
        return true;
    }
    if (level > FIFO_SIZE) {
        // not a valid level, the bus does not answer
        return false;
    }

    const uint32_t n = MIN(uint32_t(level), rx_buf.space());
    if (n == 0) {
        // the reader is too slow, the FIFO overruns
        dropped_rx += level;
        return true;
    }

    uint8_t buf[FIFO_SIZE];
    const uint8_t cmd = SC16_READ_FLAG | (REG_RHR << SC16_REG_SHIFT);
    if (!dev->transfer(&cmd, 1, buf, n)) {
        return false;
    }
    last_rx_us = AP_HAL::micros64();
    rx_buf.write(buf, n);
    total_rx += n;
    return true;
}

// fill the transmit FIFO from the transmit buffer
bool UARTDriver_SC16::service_tx()
{
    const uint32_t pending = tx_buf.available();
    if (pending == 0) {
        return true;
    }
    uint8_t space;
    if (!read_register(REG_TXLVL, space)) {
        return false;
    }
    if (space > FIFO_SIZE) {
        return false;
    }
    const uint32_t n = MIN(pending, uint32_t(space));
    if (n == 0) {
        return true;
    }

    uint8_t buf[1 + FIFO_SIZE];
    buf[0] = REG_THR << SC16_REG_SHIFT;
    const uint32_t got = tx_buf.peekbytes(&buf[1], n);
    if (got == 0) {
        return true;
    }
    if (!dev->transfer(buf, 1 + got, nullptr, 0)) {
        return false;
    }
    tx_buf.advance(got);
    total_tx += got;
    return true;
}

// a device that was reset has lost its configuration
bool UARTDriver_SC16::check_device()
{
    uint8_t lcr, lsr;
    if (!read_register(REG_LCR, lcr) || lcr != LCR_8N1) {
        return false;
    }
    if (read_register(REG_LSR, lsr) && (lsr & LSR_ERROR_MASK)) {
        line_errors++;
    }
    return true;
}

void UARTDriver_SC16::failure(const char *what)
{
    failures++;
    state = State::INIT;
    const uint32_t now = AP_HAL::millis();
    if (now - last_report_ms > 5000) {
        last_report_ms = now;
        printf("SC16: %s failed (%u failures)\n", what, unsigned(failures));
    }
}

// called from the SPI bus thread with the bus semaphore held
void UARTDriver_SC16::timer()
{
    if (!initialised) {
        return;
    }
    const uint32_t now = AP_HAL::millis();

    if (state == State::INIT) {
        if (last_attempt_ms != 0 && now - last_attempt_ms < RETRY_INTERVAL_MS) {
            return;
        }
        last_attempt_ms = now;
        if (!configure()) {
            failure("configure");
            return;
        }
        state = State::RUNNING;
        last_check_ms = now;
        return;
    }

    if (baud_changed && !set_divisor()) {
        failure("baud rate");
        return;
    }

    if (now - last_check_ms >= CHECK_INTERVAL_MS) {
        last_check_ms = now;
        if (!check_device()) {
            failure("check");
            return;
        }
    }

    if (!service_rx()) {
        failure("receive");
        return;
    }
    if (!service_tx()) {
        failure("transmit");
    }
}

#endif  // HAL_ESP32_SC16_SPI_DEVICE
