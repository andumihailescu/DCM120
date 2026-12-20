#pragma once
#include "hardware/gpio.h"
struct pwm_config {};
inline uint pwm_gpio_to_slice_num(uint pin) { return (pin >> 1u) & 7u; }
inline uint pwm_gpio_to_channel(uint pin) { return pin & 1u; }
inline void pwm_set_enabled(uint, bool) {}
inline pwm_config pwm_get_default_config() { return {}; }
inline void pwm_config_set_clkdiv_int_frac4(pwm_config *, uint, uint) {}
inline void pwm_config_set_wrap(pwm_config *, std::uint16_t) {}
inline void pwm_init(uint, const pwm_config *, bool) {}
inline void pwm_set_chan_level(uint slice, uint channel, std::uint32_t level)
{
    FakeHardware::levels[slice][channel] = level;
}
inline void pwm_set_counter(uint, std::uint16_t) {}
