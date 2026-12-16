#pragma once
#include <cstdint>

using gpio_num_t = int;
inline int g_gpioLevels[64] = {};
inline int gpio_get_level(gpio_num_t pin) { return g_gpioLevels[pin]; }
