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
  RCOutput that routes logical channels either to the native MCPWM outputs
  of the ESP32 (HAL_ESP32_RCOUT) or to a PCA9685 PWM controller on I2C.

  The channel map is a board definition:

    #define HAL_ESP32_RCOUT_MAP { RCOUT_PCA9685(7), RCOUT_NATIVE(0), ... }

  The n-th entry is the n-th ArduPilot output (SERVOn). RCOUT_NATIVE(i) is
  the i-th pin of HAL_ESP32_RCOUT and RCOUT_PCA9685(i) is PCA9685 channel i.
  No aircraft specific mixing is done here.

  The class derives from the native RCOutput because Util uses its safety
  state, and it applies the same safety handling to the PCA9685 channels.
*/

#pragma once

#include "RCOutput.h"
#include "RCOutput_PCA9685.h"

#if defined(HAL_ESP32_RCOUT_MAP) && defined(HAL_ESP32_PCA9685_BUS)

#define HAL_ESP32_RCOUT_HYBRID 1

#define RCOUT_NATIVE(index) { ESP32::RCOutput_Hybrid::BACKEND_NATIVE, (index) }
#define RCOUT_PCA9685(index) { ESP32::RCOutput_Hybrid::BACKEND_PCA9685, (index) }

namespace ESP32
{

class RCOutput_Hybrid : public RCOutput
{
public:
    enum Backend : uint8_t {
        BACKEND_NATIVE,
        BACKEND_PCA9685,
    };

    struct MapEntry {
        Backend backend;
        uint8_t index;
    };

    void init() override;

    void set_freq(uint32_t chmask, uint16_t freq_hz) override;
    uint16_t get_freq(uint8_t chan) override;

    void enable_ch(uint8_t chan) override;
    void disable_ch(uint8_t chan) override;

    void write(uint8_t chan, uint16_t period_us) override;
    uint16_t read(uint8_t chan) override;
    void read(uint16_t *period_us, uint8_t len) override;

    void set_output_mode(uint32_t mask, const enum output_mode mode) override;
    void set_default_rate(uint16_t rate_hz) override;

    void cork() override;
    void push() override;

protected:
    // the safety mask and safe pulse widths are indexed by logical channel
    uint16_t safety_adjust(uint8_t chan, uint16_t period_us) const override;

private:
    static const MapEntry channel_map[];
    static uint8_t num_channels();

    // PCA9685 value with the safety state applied
    uint16_t safe_value(uint8_t chan, uint16_t period_us) const;
    void write_pca(uint8_t chan, uint16_t period_us);

    PCA9685Output pca;

    bool pca_corked;
    uint32_t pca_pending_mask;
    uint16_t pca_pending[16];
};

}

#endif  // HAL_ESP32_RCOUT_MAP && HAL_ESP32_PCA9685_BUS
