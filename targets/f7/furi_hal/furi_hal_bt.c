#include "ble_glue.h"
#include <core/check.h>
#include <gap.h>
#include <nimble_glue.h>
#include <furi_hal_bt.h>
#include <furi_ble/profile_interface.h>

#include <ble/ble.h>
#include <interface/patterns/ble_thread/shci/shci.h>

#include <stdbool.h>
#include <stm32wbxx.h>
#include <stm32wbxx_ll_hsem.h>

#include <hsem_map.h>

#include <furi_hal_version.h>
#include <furi_hal_power.h>
#include <furi_hal_bus.h>
#include <services/battery_service.h>
#include <furi.h>

#define TAG "FuriHalBt"

#define furi_hal_bt_DEFAULT_MAC_ADDR {0x6c, 0x7a, 0xd8, 0xac, 0x57, 0x72}

/* Time, in ms, to wait for mode transition before crashing */
#define C2_MODE_SWITCH_TIMEOUT 10000

static FuriMutex* core2_mtx = NULL;

// The BT service outlives the glue instance recreated by radio/profile restarts.
static BleGlueKeyStorageChangedCallback key_storage_callback = NULL;
static void* key_storage_context = NULL;

void furi_hal_bt_init(void) {
    FURI_LOG_I(TAG, "Start BT initialization");
    furi_hal_bus_enable(FuriHalBusHSEM);
    furi_hal_bus_enable(FuriHalBusIPCC);
    furi_hal_bus_enable(FuriHalBusAES2);
    furi_hal_bus_enable(FuriHalBusPKA);
    furi_hal_bus_enable(FuriHalBusCRC);

    if(!core2_mtx) {
        core2_mtx = furi_mutex_alloc(FuriMutexTypeNormal);
        furi_check(core2_mtx);
    }

    // Explicitly tell that we are in charge of CLK48 domain
    furi_check(LL_HSEM_1StepLock(HSEM, CFG_HW_CLK48_CONFIG_SEMID) == 0);

    // Start Core2
    ble_glue_init();
    if(key_storage_callback) {
        ble_glue_set_key_storage_changed_callback(key_storage_callback, key_storage_context);
    }
}

void furi_hal_bt_lock_core2(void) {
    furi_check(core2_mtx);
    furi_check(furi_mutex_acquire(core2_mtx, FuriWaitForever) == FuriStatusOk);
}

void furi_hal_bt_unlock_core2(void) {
    furi_check(core2_mtx);
    furi_check(furi_mutex_release(core2_mtx) == FuriStatusOk);
}

bool furi_hal_bt_start_radio_stack(void) {
    furi_hal_bt_lock_core2();

    bool res = false;

    // Explicitly tell that we are in charge of CLK48 domain
    furi_check(LL_HSEM_1StepLock(HSEM, CFG_HW_CLK48_CONFIG_SEMID) == 0);

    do {
        // Wait until C2 is started or timeout
        if(!ble_glue_wait_for_c2_start(FURI_HAL_BT_C2_START_TIMEOUT)) {
            FURI_LOG_E(TAG, "Core2 start failed");
            break;
        }

        // If C2 is running, start radio stack fw
        if(!furi_hal_bt_ensure_c2_mode(BleGlueC2ModeStack)) {
            break;
        }

        // NimBLE is the only host: the radio must be the link layer alone
        if(ble_glue_get_c2_info()->StackType != INFO_STACK_TYPE_BLE_HCI) {
            FURI_LOG_E(TAG, "Unsupported radio stack");
            // Don't stop SHCI for crypto enclave support
            break;
        }
        res = true;
    } while(false);

    furi_hal_bt_unlock_core2();

    gap_extra_beacon_init();
    return res;
}

FuriHalBtStack furi_hal_bt_get_radio_stack(void) {
    // Light and Full are radios with a host of their own
    return FuriHalBtStackUnknown;
}

bool furi_hal_bt_is_gatt_gap_supported(void) {
    return nimble_glue_is_started();
}

bool furi_hal_bt_is_testing_supported(void) {
    return nimble_glue_is_started();
}

bool furi_hal_bt_check_profile_type(
    FuriHalBleProfileBase* profile,
    const FuriHalBleProfileTemplate* profile_template) {
    if(!profile || !profile_template) {
        return false;
    }

    return profile->config == profile_template;
}

FuriHalBleProfileBase* furi_hal_bt_start_app(
    const FuriHalBleProfileTemplate* profile_template,
    FuriHalBleProfileParams params,
    const GapRootSecurityKeys* root_keys,
    GapEventCallback event_cb,
    void* context) {
    UNUSED(profile_template);
    UNUSED(params);
    UNUSED(root_keys);
    UNUSED(event_cb);
    UNUSED(context);
    // Profiles start through the BT service, see bt_profile_start()
    FURI_LOG_E(TAG, "Can't start BLE App - no host on the radio");
    return NULL;
}

void furi_hal_bt_reinit(void) {
    furi_hal_bt_lock_core2();

    furi_hal_power_insomnia_enter();
    FURI_LOG_I(TAG, "Disconnect and stop advertising");
    furi_hal_bt_stop_advertising();

    FURI_LOG_I(TAG, "Reset SHCI");
    furi_check(ble_glue_reinit_c2());
    ble_glue_stop();

    // enterprise delay
    furi_delay_ms(100);

    furi_hal_bus_disable(FuriHalBusHSEM);
    furi_hal_bus_disable(FuriHalBusIPCC);
    furi_hal_bus_disable(FuriHalBusAES2);
    furi_hal_bus_disable(FuriHalBusPKA);
    furi_hal_bus_disable(FuriHalBusCRC);

    furi_hal_bt_init();
    furi_hal_bt_unlock_core2();
    furi_hal_bt_start_radio_stack();
    furi_hal_power_insomnia_exit();
}

FuriHalBleProfileBase* furi_hal_bt_change_app(
    const FuriHalBleProfileTemplate* profile_template,
    FuriHalBleProfileParams profile_params,
    const GapRootSecurityKeys* root_keys,
    GapEventCallback event_cb,
    void* context) {
    return furi_hal_bt_start_app(profile_template, profile_params, root_keys, event_cb, context);
}

bool furi_hal_bt_is_active(void) {
    return nimble_glue_is_started() &&
           (nimble_glue_is_advertising() || nimble_glue_is_connected());
}

void furi_hal_bt_start_advertising(void) {
    if(nimble_glue_is_started()) {
        nimble_glue_set_advertising_enabled(true);
    }
}

void furi_hal_bt_stop_advertising(void) {
    if(nimble_glue_is_started()) {
        nimble_glue_set_advertising_enabled(false);
    }
}

void furi_hal_bt_update_battery_level(uint8_t battery_level) {
    if(nimble_glue_is_started()) {
        nimble_glue_set_battery_level(battery_level);
    }
}

void furi_hal_bt_update_power_state(bool charging) {
    if(nimble_glue_is_started()) {
        nimble_glue_set_power_state(charging);
    }
}

void furi_hal_bt_get_key_storage_buff(uint8_t** key_buff_addr, uint16_t* key_buff_size) {
    ble_app_get_key_storage_buff(key_buff_addr, key_buff_size);
}

void furi_hal_bt_set_key_storage_change_callback(
    BleGlueKeyStorageChangedCallback callback,
    void* context) {
    furi_check(callback);
    key_storage_callback = callback;
    key_storage_context = context;
    ble_glue_set_key_storage_changed_callback(callback, context);
}

void furi_hal_bt_nvm_sram_sem_acquire(void) {
    while(LL_HSEM_1StepLock(HSEM, CFG_HW_BLE_NVM_SRAM_SEMID)) {
        furi_thread_yield();
    }
}

void furi_hal_bt_nvm_sram_sem_release(void) {
    LL_HSEM_ReleaseLock(HSEM, CFG_HW_BLE_NVM_SRAM_SEMID, 0);
}

bool furi_hal_bt_clear_white_list(void) {
    if(!nimble_glue_is_started()) return false;
    nimble_glue_forget_bonds();
    return true;
}

void furi_hal_bt_dump_state(FuriString* buffer) {
    furi_check(buffer);

    if(nimble_glue_is_started()) {
        const BleGlueC2Info* info = ble_glue_get_c2_info();
        uint32_t dropped_evt, dropped_adv, dropped_acl;
        nimble_transport_furi_drops(&dropped_evt, &dropped_adv, &dropped_acl);
        furi_string_cat_printf(
            buffer,
            "NimBLE host, radio stack type %d, %d.%d.%d, advertising %d, connected %d, "
            "dropped evt %lu adv %lu acl %lu",
            info->StackType,
            info->VersionMajor,
            info->VersionMinor,
            info->VersionSub,
            nimble_glue_is_advertising(),
            nimble_glue_is_connected(),
            dropped_evt,
            dropped_adv,
            dropped_acl);
    } else {
        furi_string_cat_printf(buffer, "BLE not ready");
    }
}

bool furi_hal_bt_is_alive(void) {
    return ble_glue_is_alive();
}

// NimBLE owns the controller: tests go through the host. The HCILayer radio
// has no ACI_HAL_RX_START or raw RSSI, so continuous receive is a DTM RX test
// and the level comes from ACI_HAL_READ_RSSI while it runs.
static uint32_t furi_hal_bt_dtm_tx_packets;

void furi_hal_bt_start_tone_tx(uint8_t channel, uint8_t power) {
    if(nimble_glue_is_started()) nimble_glue_tone_start(channel, power);
}

void furi_hal_bt_stop_tone_tx(void) {
    if(nimble_glue_is_started()) nimble_glue_tone_stop();
}

void furi_hal_bt_start_packet_tx(uint8_t channel, uint8_t pattern, uint8_t datarate) {
    if(nimble_glue_is_started()) nimble_glue_dtm_tx_start(channel, pattern, datarate);
}

void furi_hal_bt_start_packet_rx(uint8_t channel, uint8_t datarate) {
    if(nimble_glue_is_started()) nimble_glue_dtm_rx_start(channel, datarate);
}

uint16_t furi_hal_bt_stop_packet_test(void) {
    uint16_t num_of_packets = 0;
    if(nimble_glue_is_started()) {
        nimble_glue_dtm_stop(&num_of_packets, &furi_hal_bt_dtm_tx_packets);
    }
    return num_of_packets;
}

void furi_hal_bt_start_rx(uint8_t channel) {
    furi_hal_bt_start_packet_rx(channel, 1);
}

float furi_hal_bt_get_rssi(void) {
    int8_t dbm;
    return nimble_glue_is_started() && nimble_glue_read_rssi(&dbm) ? dbm : 0.0f;
}

uint32_t furi_hal_bt_get_transmitted_packets(void) {
    return furi_hal_bt_dtm_tx_packets;
}

void furi_hal_bt_stop_rx(void) {
    furi_hal_bt_stop_packet_test();
}

bool furi_hal_bt_ensure_c2_mode(BleGlueC2Mode mode) {
    BleGlueCommandResult fw_start_res = ble_glue_force_c2_mode(mode);
    if(fw_start_res == BleGlueCommandResultOK) {
        return true;
    } else if(fw_start_res == BleGlueCommandResultRestartPending) {
        // Do nothing and wait for system reset
        furi_delay_ms(C2_MODE_SWITCH_TIMEOUT);
        furi_crash("Waiting for FUS->radio stack transition");
        return true;
    }

    FURI_LOG_E(TAG, "Failed to switch C2 mode: %d", fw_start_res);
    return false;
}

bool furi_hal_bt_extra_beacon_set_data(const uint8_t* data, uint8_t len) {
    return gap_extra_beacon_set_data(data, len);
}

uint8_t furi_hal_bt_extra_beacon_get_data(uint8_t* data) {
    return gap_extra_beacon_get_data(data);
}

bool furi_hal_bt_extra_beacon_set_config(const GapExtraBeaconConfig* config) {
    return gap_extra_beacon_set_config(config);
}

const GapExtraBeaconConfig* furi_hal_bt_extra_beacon_get_config(void) {
    return gap_extra_beacon_get_config();
}

bool furi_hal_bt_extra_beacon_start(void) {
    return gap_extra_beacon_start();
}

bool furi_hal_bt_extra_beacon_stop(void) {
    return gap_extra_beacon_stop();
}

bool furi_hal_bt_extra_beacon_is_active(void) {
    return gap_extra_beacon_get_state() == GapExtraBeaconStateStarted;
}
