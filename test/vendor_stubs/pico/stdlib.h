#pragma once

#include "hardware/spi.h"

constexpr uint GPIO_FUNC_SPI = 1;
constexpr bool GPIO_OUT = true;
void gpio_set_function(uint, uint);
void gpio_init(uint);
void gpio_set_dir(uint, bool);
void gpio_put(uint, int);
void sleep_ms(uint32_t);
