#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * BLE stack init and cleanup
 */

#ifdef __cplusplus
extern "C" {
#endif

bool ble_app_start_ll_only(void);

void ble_app_get_key_storage_buff(uint8_t** addr, uint16_t* size);

#ifdef __cplusplus
}
#endif
