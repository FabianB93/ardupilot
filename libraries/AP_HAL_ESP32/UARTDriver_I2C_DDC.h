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
  UART driver for a u-blox receiver on its I2C (DDC) interface.

  The receiver is seen as a serial port, so the existing AP_GPS u-blox
  backend is used unchanged. DDC is a byte stream with these registers:

    0xFD, 0xFE  number of bytes waiting to be read (16 bit, big endian)
    0xFF        data stream, read from or written to

  All I2C transfers are done from the I2C bus thread in small chunks, so
  neither the main loop nor other devices on the bus wait for the receiver.
*/

#pragma once

#include "AP_HAL_ESP32.h"

#ifdef HAL_ESP32_GPS_DDC_BUS

#include <AP_HAL/UARTDriver.h>
#include <AP_HAL/I2CDevice.h>
#include <AP_HAL/utility/OwnPtr.h>
#include <AP_HAL/utility/RingBuffer.h>

#ifndef HAL_ESP32_GPS_DDC_ADDR
#define HAL_ESP32_GPS_DDC_ADDR 0x42
#endif

#ifndef HAL_ESP32_GPS_DDC_POLL_US
// 100 Hz is enough for the 5 to 10 Hz navigation solution
#define HAL_ESP32_GPS_DDC_POLL_US 10000U
#endif

namespace ESP32
{

class UARTDriver_I2C_DDC : public AP_HAL::UARTDriver
{
public:
    UARTDriver_I2C_DDC(uint8_t _bus, uint8_t _address) :
        bus(_bus), address(_address) {}

    bool is_initialized() override
    {
        return initialised;
    }
    bool tx_pending() override
    {
        return tx_buf.available() > 0;
    }
    uint32_t txspace() override;

    uint32_t get_baud_rate() const override
    {
        return baud;
    }
    uint32_t bw_in_bytes_per_second() const override
    {
        return MAX_WRITE_CHUNK * (1000000U / HAL_ESP32_GPS_DDC_POLL_US);
    }
    uint64_t receive_time_constraint_us(uint16_t nbytes) override;

    // true while the receiver answers on the bus
    bool is_healthy() const
    {
        return healthy;
    }

protected:
    void _begin(uint32_t b, uint16_t rxS, uint16_t txS) override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    ssize_t _read(uint8_t *buffer, uint16_t count) override WARN_IF_UNUSED;
    void _end() override;
    void _flush() override;
    uint32_t _available() override;
    bool _discard_input() override;

private:
    static constexpr uint8_t REG_BYTES_AVAILABLE = 0xFD;
    static constexpr uint8_t REG_DATA_STREAM = 0xFF;
    // chunks are small, so that the bus is never occupied for long
    static constexpr uint8_t MAX_READ_CHUNK = 96;
    static constexpr uint8_t MAX_WRITE_CHUNK = 32;
    static constexpr uint32_t RETRY_INTERVAL_MS = 200;
    static constexpr uint16_t DEFAULT_RX_SIZE = 1024;
    static constexpr uint16_t DEFAULT_TX_SIZE = 512;

    void timer();
    bool read_stream();
    bool write_stream();

    const uint8_t bus;
    const uint8_t address;

    AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev;
    ByteBuffer rx_buf{0};
    ByteBuffer tx_buf{0};

    bool initialised;
    bool healthy;
    uint32_t baud;
    uint32_t last_failure_ms;
    uint32_t consecutive_failures;
    uint64_t last_rx_us;
    uint32_t dropped_rx_bytes;
};

}

#endif  // HAL_ESP32_GPS_DDC_BUS
