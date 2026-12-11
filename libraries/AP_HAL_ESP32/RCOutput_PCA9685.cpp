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

#include "RCOutput_PCA9685.h"

#ifdef HAL_ESP32_PCA9685_BUS

#include <AP_Math/AP_Math.h>
#include <stdio.h>

extern const AP_HAL::HAL &hal;

using namespace ESP32;

// register addresses
#define PCA9685_REG_MODE1         0x00
#define PCA9685_REG_LED0_ON_L     0x06
#define PCA9685_REG_PRE_SCALE     0xFE

// MODE1 bits
#define PCA9685_MODE1_RESTART     (1U << 7)
#define PCA9685_MODE1_AI          (1U << 5)
#define PCA9685_MODE1_SLEEP       (1U << 4)

// LEDn_OFF_H bit that holds the output off
#define PCA9685_LED_FULL_OFF_H    (1U << 4)

#define PCA9685_COUNTS            4096U
#define PCA9685_MIN_PRESCALE      3U
#define PCA9685_MAX_PRESCALE      255U
#define PCA9685_MIN_FREQ_HZ       24U
#define PCA9685_MAX_FREQ_HZ       1526U
// the oscillator needs 500 us to stabilise after leaving sleep mode
#define PCA9685_WAKEUP_DELAY_US   600U

void PCA9685Output::init(uint16_t _chmask)
{
    chmask = _chmask & 0xFFFFU;
    if (chmask == 0) {
        return;
    }
    first_chan = __builtin_ctz(chmask);
    last_chan = 31 - __builtin_clz(chmask);

    dev = hal.i2c_mgr->get_device(HAL_ESP32_PCA9685_BUS, HAL_ESP32_PCA9685_ADDR, 400000, false, 10);
    if (!dev) {
        printf("PCA9685: no I2C device\n");
        return;
    }
    dev->set_retries(1);
    dev->register_periodic_callback(PERIOD_US, FUNCTOR_BIND_MEMBER(&PCA9685Output::timer, void));
}

void PCA9685Output::write(uint8_t chan, uint16_t period_us)
{
    if (chan >= NUM_CHANNELS || !(chmask & (1U << chan))) {
        return;
    }
    WITH_SEMAPHORE(sem);
    if (value_us[chan] != period_us) {
        value_us[chan] = period_us;
        dirty = true;
    }
}

uint16_t PCA9685Output::read(uint8_t chan) const
{
    if (chan >= NUM_CHANNELS) {
        return 0;
    }
    return value_us[chan];
}

void PCA9685Output::set_freq(uint16_t freq)
{
    freq = constrain_int16(freq, PCA9685_MIN_FREQ_HZ, PCA9685_MAX_FREQ_HZ);
    WITH_SEMAPHORE(sem);
    if (freq != freq_hz) {
        freq_hz = freq;
        freq_changed = true;
    }
}

// pulse width in counts of the 12 bit counter, which counts one PWM period
uint16_t PCA9685Output::counts_for(uint16_t period_us) const
{
    const float counts = period_us * actual_freq_hz * PCA9685_COUNTS * 1.0e-6f;
    return constrain_float(counts, 1, PCA9685_COUNTS - 1);
}

bool PCA9685Output::write_register(uint8_t reg, uint8_t value)
{
    return dev->write_register(reg, value);
}

/*
  program the PWM frequency and start the oscillator. The prescaler can only
  be written in sleep mode, which stops all outputs for a short time
 */
bool PCA9685Output::configure()
{
    uint16_t freq;
    {
        WITH_SEMAPHORE(sem);
        freq = freq_hz;
        freq_changed = false;
    }

    const float osc = HAL_ESP32_PCA9685_OSC_HZ;
    const float prescale_f = roundf(osc / (PCA9685_COUNTS * float(freq))) - 1;
    const uint8_t prescale = constrain_float(prescale_f, PCA9685_MIN_PRESCALE, PCA9685_MAX_PRESCALE);

    if (!write_register(PCA9685_REG_MODE1, PCA9685_MODE1_SLEEP | PCA9685_MODE1_AI) ||
        !write_register(PCA9685_REG_PRE_SCALE, prescale) ||
        !write_register(PCA9685_REG_MODE1, PCA9685_MODE1_AI)) {
        return false;
    }
    hal.scheduler->delay_microseconds(PCA9685_WAKEUP_DELAY_US);
    if (!write_register(PCA9685_REG_MODE1, PCA9685_MODE1_RESTART | PCA9685_MODE1_AI)) {
        return false;
    }

    actual_freq_hz = osc / (PCA9685_COUNTS * (prescale + 1.0f));
    return true;
}

// write all channels between the first and last used one in a single burst
bool PCA9685Output::write_channels()
{
    const uint8_t num = last_chan - first_chan + 1;
    uint8_t buf[1 + NUM_CHANNELS * 4];
    buf[0] = PCA9685_REG_LED0_ON_L + 4 * first_chan;

    {
        WITH_SEMAPHORE(sem);
        dirty = false;
        for (uint8_t i = 0; i < num; i++) {
            const uint8_t chan = first_chan + i;
            uint8_t *p = &buf[1 + 4 * i];
            const uint16_t us = (chmask & (1U << chan)) ? value_us[chan] : 0;
            if (us == 0) {
                // ON = 0, OFF with the full-off bit set
                p[0] = 0;
                p[1] = 0;
                p[2] = 0;
                p[3] = PCA9685_LED_FULL_OFF_H;
            } else {
                const uint16_t off = counts_for(us);
                p[0] = 0;
                p[1] = 0;
                p[2] = off & 0xFF;
                p[3] = off >> 8;
            }
        }
    }
    return dev->transfer(buf, 1 + 4 * num, nullptr, 0);
}

// the device is in sleep mode or does not answer after a reset
bool PCA9685Output::check_device()
{
    uint8_t mode1;
    if (!dev->read_registers(PCA9685_REG_MODE1, &mode1, 1)) {
        return false;
    }
    return (mode1 & PCA9685_MODE1_SLEEP) == 0;
}

void PCA9685Output::failure(const char *what)
{
    failures++;
    state = State::INIT;
    const uint32_t now = AP_HAL::millis();
    if (now - last_report_ms > 5000) {
        last_report_ms = now;
        printf("PCA9685: %s failed (%u failures)\n", what, unsigned(failures));
    }
}

// called from the I2C bus thread with the bus semaphore held
void PCA9685Output::timer()
{
    const uint32_t now = AP_HAL::millis();

    if (state == State::INIT) {
        if (now - last_attempt_ms < RETRY_INTERVAL_MS && last_attempt_ms != 0) {
            return;
        }
        last_attempt_ms = now;
        if (!configure()) {
            failure("configure");
            return;
        }
        state = State::RUNNING;
        last_check_ms = now;
        // outputs remain off until the first values were written
        if (!write_channels()) {
            failure("write");
        }
        return;
    }

    if (freq_changed) {
        if (!configure() || !write_channels()) {
            failure("frequency change");
        }
        return;
    }

    if (now - last_check_ms >= CHECK_INTERVAL_MS) {
        last_check_ms = now;
        if (!check_device()) {
            failure("check");
            return;
        }
        // refresh the outputs in case the device lost them
        dirty = true;
    }

    if (dirty && !write_channels()) {
        failure("write");
    }
}

#endif  // HAL_ESP32_PCA9685_BUS
