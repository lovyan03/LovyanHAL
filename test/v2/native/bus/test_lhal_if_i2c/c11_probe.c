/* SPDX-License-Identifier: MIT
 * Pure C translation unit verifying that <lhal_if/v2/bus/i2c.h> compiles cleanly
 * under C and works end-to-end without any C++ wrapper.
 */
#include <lhal_if/v2/bus/i2c.h>

#include <stddef.h>
#include <stdint.h>

int lhal_if_v2_c11_smoke(int16_t pin_scl, int16_t pin_sda, lhal_if_v2_status_t* out_transfer_status)
{
    if (lhal_if_v2_begin() != LHAL_IF_V2_OK) {
        return 1;
    }

    lhal_if_v2_i2c_handle_t h     = {NULL, NULL, 0u};
    lhal_if_v2_i2c_bus_config_t b = {pin_scl, pin_sda, 1u /* invalid flags */};
    if (lhal_if_v2_i2c_acquire(&b, &h) != LHAL_IF_V2_INVALID_ARGUMENT) {
        return 2;
    }

    lhal_if_v2_i2c_bus_config_t cfg = {pin_scl, pin_sda, 0u};
    if (lhal_if_v2_i2c_acquire(&cfg, &h) != LHAL_IF_V2_OK) {
        return 3;
    }
    if (h.ops == NULL || h.ops->transfer == NULL || h.token == 0u) {
        return 4;
    }

    /* Repeated-START readRegister from pure C. */
    uint8_t reg                  = 0xFDu;
    uint8_t rx[2]                = {0u, 0u};
    lhal_if_v2_i2c_target_t tgt  = {0x44u, 0u, 0u, 400000u, 0u};
    lhal_if_v2_i2c_msg_t msgs[2] = {
        {&reg, 1u, LHAL_IF_V2_I2C_FLAG_WRITE | LHAL_IF_V2_I2C_FLAG_NO_STOP},
        {rx, sizeof(rx), LHAL_IF_V2_I2C_FLAG_READ},
    };
    lhal_if_v2_status_t st = h.ops->transfer(h.ctx, h.token, &tgt, msgs, 2u);
    if (out_transfer_status != NULL) {
        *out_transfer_status = st;
    }
    if (st == LHAL_IF_V2_CLOSED || st == LHAL_IF_V2_INVALID_ARGUMENT || st == LHAL_IF_V2_UNSUPPORTED) {
        return 5;
    }

    /* Value copy of handle is also invalidated when the bus closes. */
    lhal_if_v2_i2c_handle_t copy = h;
    if (lhal_if_v2_i2c_close(&h) != LHAL_IF_V2_OK) {
        return 6;
    }
    if (h.token != 0u) {
        return 7;
    }
    if (copy.ops->transfer(copy.ctx, copy.token, &tgt, msgs, 2u) != LHAL_IF_V2_CLOSED) {
        return 8;
    }
    if (lhal_if_v2_i2c_close(&h) != LHAL_IF_V2_CLOSED) {
        return 9;
    }
    return 0;
}
