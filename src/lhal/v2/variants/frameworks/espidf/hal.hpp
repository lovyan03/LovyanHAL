// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_HPP

// Per-kind hub for the ESP-IDF framework variant. Each subfile is
// self-contained: `ESP_PLATFORM` gating, namespace scaffolding, and
// the `using namespace ::lhal::v2;` resolver all live inside the
// per-kind file. This hub is a thin file that only lists the kinds
// this variant offers; the tcp/ files are a remote-bus TRANSPORT, not
// a bus kind, so they appear here but not in _offer.hpp.
#include "hal/gpio/gpio.hpp"
#include "hal/i2c/i2c.hpp"
#include "hal/i2c/slave.hpp"
#include "hal/spi/spi.hpp"
#include "hal/spi/slave.hpp"
#include "hal/uart/uart.hpp"
#include "hal/uart/usb_jtag.hpp"
#include "hal/uart/usb_cdc.hpp"
#include "hal/i2s/i2s.hpp"
#include "hal/pdm/pdm.hpp"
#include "hal/runtime/runtime.hpp"
#include "hal/tcp/tcp.hpp"

#endif
