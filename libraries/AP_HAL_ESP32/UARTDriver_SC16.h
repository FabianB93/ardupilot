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
  UART driver for an NXP SC16IS740 UART with SPI interface.

  The SC16IS740 has 64 byte transmit and receive FIFOs. Its interrupt output
  is not connected on the supported boards, so the FIFOs are polled from the
  SPI bus thread. A FIFO of 64 bytes holds 5.5 ms of data at 115200 baud, so
  the poll interval has to be well below that.

  The generic serial port is independent of what is connected to it, the
  protocol is selected with the SERIALn_PROTOCOL parameters.

  The first byte of every SPI transfer is the register address:
    bit 7 read, bits 6:3 register, bits 2:1 channel (always 0), bit 0 unused.
  Several bytes of the transmit and receive FIFO can be transferred in one
  chip-select cycle, the address then stays at the FIFO register.
*/

#pragma once

#include "AP_HAL_ESP32.h"

#ifdef HAL_ESP32_SC16_SPI_DEVICE

#include <AP_HAL/UARTDriver.h>
#include <AP_HAL/SPIDevice.h>
#include <AP_HAL/utility/OwnPtr.h>
#include <AP_HAL/utility/RingBuffer.h>

#ifndef HAL_ESP32_SC16_XTAL_HZ
#define HAL_ESP32_SC16_XTAL_HZ 14745600U
#endif

#ifndef HAL_ESP32_SC16_POLL_US
#define HAL_ESP32_SC16_POLL_US 2000U
#endif

namespace ESP32
{

class UARTDriver_SC16 : public AP_HAL::UARTDriver
{
public:
    UARTDriver_SC16(const char *_device_name) :
        device_name(_device_name) {}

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
        return baud / 10;
    }
    uint64_t receive_time_constraint_us(uint16_t nbytes) override;

    // true while the device answers and is configured
    bool is_healthy() const
    {
        return state == State::RUNNING;
    }

    uint32_t get_total_rx_bytes() const override
    {
        return total_rx;
    }
    uint32_t get_total_tx_bytes() const override
    {
        return total_tx;
    }
    uint32_t get_total_dropped_rx_bytes() const override
    {
        return dropped_rx;
    }

    // baud rate divisor of the device for a baud rate, zero if it cannot be reached
    static uint16_t divisor_for(uint32_t baud_rate);

protected:
    void _begin(uint32_t b, uint16_t rxS, uint16_t txS) override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    ssize_t _read(uint8_t *buffer, uint16_t count) override WARN_IF_UNUSED;
    void _end() override;
    void _flush() override;
    uint32_t _available() override;
    bool _discard_input() override;

private:
    // register addresses, with LCR bit 7 = 0
    static constexpr uint8_t REG_RHR = 0x00;        // receive holding, read
    static constexpr uint8_t REG_THR = 0x00;        // transmit holding, write
    static constexpr uint8_t REG_IER = 0x01;
    static constexpr uint8_t REG_FCR = 0x02;        // write
    static constexpr uint8_t REG_LCR = 0x03;
    static constexpr uint8_t REG_MCR = 0x04;
    static constexpr uint8_t REG_LSR = 0x05;
    static constexpr uint8_t REG_SPR = 0x07;        // scratchpad
    static constexpr uint8_t REG_TXLVL = 0x08;      // free space in the transmit FIFO
    static constexpr uint8_t REG_RXLVL = 0x09;      // bytes in the receive FIFO
    static constexpr uint8_t REG_IOCONTROL = 0x0E;
    // with LCR bit 7 = 1
    static constexpr uint8_t REG_DLL = 0x00;
    static constexpr uint8_t REG_DLH = 0x01;

    static constexpr uint8_t LCR_DIVISOR_LATCH = 0x80;
    static constexpr uint8_t LCR_8N1 = 0x03;
    static constexpr uint8_t FCR_FIFO_ENABLE_RESET = 0x07;   // FIFO enable, reset both FIFOs
    static constexpr uint8_t IOCONTROL_SOFT_RESET = 0x08;
    static constexpr uint8_t LSR_ERROR_MASK = 0x1E;          // overrun, parity, framing, break
    static constexpr uint8_t FIFO_SIZE = 64;

    static constexpr uint32_t CHECK_INTERVAL_MS = 1000;
    static constexpr uint32_t RETRY_INTERVAL_MS = 500;
    static constexpr uint16_t MIN_RX_SIZE = 256;
    static constexpr uint16_t MIN_TX_SIZE = 1024;

    enum class State : uint8_t {
        INIT,
        RUNNING,
    };

    void timer();
    bool configure();
    bool set_divisor();
    bool read_register(uint8_t reg, uint8_t &value);
    bool write_register(uint8_t reg, uint8_t value);
    bool service_rx();
    bool service_tx();
    bool check_device();
    void failure(const char *what);

    const char *device_name;
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev;
    ByteBuffer rx_buf{0};
    ByteBuffer tx_buf{0};

    bool initialised;
    State state = State::INIT;
    uint32_t baud = 115200;
    bool baud_changed;

    uint32_t last_attempt_ms;
    uint32_t last_check_ms;
    uint32_t last_report_ms;
    uint32_t failures;
    uint32_t line_errors;
    uint64_t last_rx_us;
    uint32_t total_rx;
    uint32_t total_tx;
    uint32_t dropped_rx;
};

}

#endif  // HAL_ESP32_SC16_SPI_DEVICE
