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
  PCA9685 16 channel 12 bit PWM controller on an I2C bus.

  Output values are only stored by write(). All I2C transfers are done from
  the I2C bus thread, so that the main loop never waits for the bus. A
  failed or reset device is detected and re-initialised there.

  The PCA9685 output enable pin may be tied to ground in hardware, in which
  case the outputs cannot be disabled by the flight controller. If the I2C bus
  fails, the PCA9685 keeps generating its last pulse widths.
*/

#pragma once

#include "AP_HAL_ESP32.h"

#ifdef HAL_ESP32_PCA9685_BUS

#include <AP_HAL/I2CDevice.h>
#include <AP_HAL/utility/OwnPtr.h>
#include "Semaphores.h"

#ifndef HAL_ESP32_PCA9685_ADDR
#define HAL_ESP32_PCA9685_ADDR 0x40
#endif

#ifndef HAL_ESP32_PCA9685_OSC_HZ
// nominal frequency of the internal oscillator, which is not accurate. It
// can be corrected per board after measuring the pulse widths
#define HAL_ESP32_PCA9685_OSC_HZ 25000000U
#endif

namespace ESP32
{

class PCA9685Output
{
public:
    static constexpr uint8_t NUM_CHANNELS = 16;

    /*
      register the bus callback for the channels in chmask. The device is
      initialised later from the bus thread
     */
    void init(uint16_t chmask);

    // set the pulse width of a channel in microseconds. Zero turns the channel off
    void write(uint8_t chan, uint16_t period_us);

    // last value given to write()
    uint16_t read(uint8_t chan) const;

    // set the PWM frequency of all channels
    void set_freq(uint16_t freq_hz);
    uint16_t get_freq() const
    {
        return freq_hz;
    }

    // true once the device was initialised and is answering
    bool is_healthy() const
    {
        return state == State::RUNNING;
    }

private:
    enum class State : uint8_t {
        INIT,
        RUNNING,
    };

    static constexpr uint32_t PERIOD_US = 20000;
    static constexpr uint32_t CHECK_INTERVAL_MS = 1000;
    static constexpr uint32_t RETRY_INTERVAL_MS = 500;

    void timer();
    bool configure();
    bool write_register(uint8_t reg, uint8_t value);
    bool write_channels();
    bool check_device();
    void failure(const char *what);
    uint16_t counts_for(uint16_t period_us) const;

    AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev;

    // values are written from the main thread and read from the bus thread
    Semaphore sem;
    uint16_t value_us[NUM_CHANNELS] {};
    bool dirty = false;

    uint16_t chmask = 0;
    uint8_t first_chan = 0;
    uint8_t last_chan = 0;

    uint16_t freq_hz = 50;
    // frequency the prescaler really gives
    float actual_freq_hz = 50;
    bool freq_changed = false;

    State state = State::INIT;
    uint32_t last_attempt_ms = 0;
    uint32_t last_check_ms = 0;
    uint32_t last_report_ms = 0;
    uint32_t failures = 0;
};

}

#endif  // HAL_ESP32_PCA9685_BUS
