// SPDX-License-Identifier: MIT
#pragma once

// Fake mirror of ESP-IDF's soc/gpio_struct.h. The register block has no
// layout here: the fake LL (hal/gpio_ll.h) only takes its address, and keeps
// the written levels in the host harness state of driver/gpio.h.

struct gpio_dev_t {};

inline gpio_dev_t GPIO;
