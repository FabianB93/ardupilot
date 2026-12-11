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

#include "RCOutput_Hybrid.h"

#ifdef HAL_ESP32_RCOUT_HYBRID

#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL &hal;

using namespace ESP32;

const RCOutput_Hybrid::MapEntry RCOutput_Hybrid::channel_map[] = HAL_ESP32_RCOUT_MAP;

uint8_t RCOutput_Hybrid::num_channels()
{
    return ARRAY_SIZE(channel_map);
}

void RCOutput_Hybrid::init()
{
    RCOutput::init();

    uint16_t pca_mask = 0;
    for (uint8_t i = 0; i < num_channels(); i++) {
        if (channel_map[i].backend == BACKEND_PCA9685) {
            pca_mask |= 1U << channel_map[i].index;
        }
    }
    pca.init(pca_mask);
}

void RCOutput_Hybrid::set_freq(uint32_t chmask, uint16_t freq_hz)
{
    uint32_t native_mask = 0;
    bool use_pca = false;
    for (uint8_t i = 0; i < num_channels(); i++) {
        if (!(chmask & (1U << i))) {
            continue;
        }
        if (channel_map[i].backend == BACKEND_NATIVE) {
            native_mask |= 1U << channel_map[i].index;
        } else {
            use_pca = true;
        }
    }
    if (native_mask != 0) {
        RCOutput::set_freq(native_mask, freq_hz);
    }
    if (use_pca) {
        // the PCA9685 has a single frequency for all channels
        pca.set_freq(freq_hz);
    }
}

uint16_t RCOutput_Hybrid::get_freq(uint8_t chan)
{
    if (chan >= num_channels()) {
        return 0;
    }
    if (channel_map[chan].backend == BACKEND_NATIVE) {
        return RCOutput::get_freq(channel_map[chan].index);
    }
    return pca.get_freq();
}

void RCOutput_Hybrid::enable_ch(uint8_t chan)
{
    if (chan < num_channels() && channel_map[chan].backend == BACKEND_NATIVE) {
        RCOutput::enable_ch(channel_map[chan].index);
    }
}

void RCOutput_Hybrid::disable_ch(uint8_t chan)
{
    if (chan >= num_channels()) {
        return;
    }
    if (channel_map[chan].backend == BACKEND_NATIVE) {
        RCOutput::disable_ch(channel_map[chan].index);
    } else {
        pca.write(channel_map[chan].index, 0);
    }
}

// called by the native output with its own channel index
uint16_t RCOutput_Hybrid::safety_adjust(uint8_t native_chan, uint16_t period_us) const
{
    for (uint8_t i = 0; i < num_channels(); i++) {
        if (channel_map[i].backend == BACKEND_NATIVE && channel_map[i].index == native_chan) {
            return safe_value(i, period_us);
        }
    }
    return RCOutput::safety_adjust(native_chan, period_us);
}

uint16_t RCOutput_Hybrid::safe_value(uint8_t chan, uint16_t period_us) const
{
    const bool safety_on = hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED;
    if (safety_on && !(safety_mask & (1U << chan)) && chan < ARRAY_SIZE(safe_pwm)) {
        return safe_pwm[chan];
    }
    return period_us;
}

void RCOutput_Hybrid::write_pca(uint8_t chan, uint16_t period_us)
{
    if (pca_corked) {
        pca_pending[chan] = period_us;
        pca_pending_mask |= 1U << chan;
    } else {
        pca.write(channel_map[chan].index, safe_value(chan, period_us));
    }
}

void RCOutput_Hybrid::write(uint8_t chan, uint16_t period_us)
{
    if (chan >= num_channels()) {
        return;
    }
    if (channel_map[chan].backend == BACKEND_NATIVE) {
        RCOutput::write(channel_map[chan].index, period_us);
    } else {
        write_pca(chan, period_us);
    }
}

uint16_t RCOutput_Hybrid::read(uint8_t chan)
{
    if (chan >= num_channels()) {
        return 0;
    }
    if (channel_map[chan].backend == BACKEND_NATIVE) {
        return RCOutput::read(channel_map[chan].index);
    }
    return pca.read(channel_map[chan].index);
}

void RCOutput_Hybrid::read(uint16_t *period_us, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        period_us[i] = read(i);
    }
}

void RCOutput_Hybrid::set_output_mode(uint32_t mask, const enum output_mode mode)
{
    // only the native outputs have more than one output mode
    uint32_t native_mask = 0;
    for (uint8_t i = 0; i < num_channels(); i++) {
        if ((mask & (1U << i)) && channel_map[i].backend == BACKEND_NATIVE) {
            native_mask |= 1U << channel_map[i].index;
        }
    }
    if (native_mask != 0) {
        RCOutput::set_output_mode(native_mask, mode);
    }
}

void RCOutput_Hybrid::set_default_rate(uint16_t rate_hz)
{
    RCOutput::set_default_rate(rate_hz);
}

void RCOutput_Hybrid::cork()
{
    RCOutput::cork();
    pca_pending_mask = 0;
    pca_corked = true;
}

void RCOutput_Hybrid::push()
{
    RCOutput::push();

    if (!pca_corked) {
        return;
    }
    for (uint8_t i = 0; i < num_channels(); i++) {
        if (pca_pending_mask & (1U << i)) {
            pca.write(channel_map[i].index, safe_value(i, pca_pending[i]));
        }
    }
    pca_pending_mask = 0;
    pca_corked = false;
}

#endif  // HAL_ESP32_RCOUT_HYBRID
