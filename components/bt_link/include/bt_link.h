#ifndef BT_LINK_H
#define BT_LINK_H

// bluetooth classic SPP link to the laptop app
// only moves raw bytes, frames are parsed somewhere else

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

// start BT, robot is visible as "robot_stefan"
esp_err_t bt_link_init(void);

// true when the app is connected
bool bt_link_connected(void);

// get received bytes, waits up to timeout_ms, returns how many were read (0 = nothing)
size_t bt_link_read(
    uint8_t *buf,
    size_t max_len,
    uint32_t timeout_ms
);

// send bytes to the app, ESP_ERR_INVALID_STATE when nobody is connected
esp_err_t bt_link_write(
    const uint8_t *data,
    size_t len
);

#endif
