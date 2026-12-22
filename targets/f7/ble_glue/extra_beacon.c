#include "extra_beacon.h"
#include <nimble_glue.h>
#include "gap.h"

#include <furi.h>

#define TAG "BleExtraBeacon"

// AN5289: 4.7, in order to use flash controller interval must be at least 25ms + advertisement, which is 30 ms
// Since we don't use flash controller anymore interval can be lowered to 20ms
#define GAP_MIN_ADV_INTERVAL_MS (20U)

typedef struct {
    GapExtraBeaconConfig last_config;
    GapExtraBeaconState extra_beacon_state;
    uint8_t extra_beacon_data[EXTRA_BEACON_MAX_DATA_SIZE];
    uint8_t extra_beacon_data_len;
    FuriMutex* state_mutex;
} ExtraBeacon;

static ExtraBeacon extra_beacon = {0};

void gap_extra_beacon_init(void) {
    if(extra_beacon.state_mutex) {
        // Already initialized - restore state if needed
        FURI_LOG_I(TAG, "Restoring state");
        gap_extra_beacon_set_data(
            extra_beacon.extra_beacon_data, extra_beacon.extra_beacon_data_len);
        if(extra_beacon.extra_beacon_state == GapExtraBeaconStateStarted) {
            extra_beacon.extra_beacon_state = GapExtraBeaconStateStopped;
            // A radio reset ends ST's beacon, not NimBLE's
            nimble_glue_beacon_stop();
            gap_extra_beacon_set_config(&extra_beacon.last_config);
        }

    } else {
        // First time init
        FURI_LOG_I(TAG, "Init");
        extra_beacon.extra_beacon_state = GapExtraBeaconStateStopped;
        extra_beacon.extra_beacon_data_len = 0;
        memset(extra_beacon.extra_beacon_data, 0, EXTRA_BEACON_MAX_DATA_SIZE);
        extra_beacon.state_mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    }
}

// NimBLE starts the beacon later, on its host thread, and that can fail
static void gap_extra_beacon_sync_nimble(void) {
    if(extra_beacon.extra_beacon_state == GapExtraBeaconStateStarted && nimble_glue_is_started() &&
       !nimble_glue_beacon_is_wanted()) {
        extra_beacon.extra_beacon_state = GapExtraBeaconStateStopped;
    }
}

bool gap_extra_beacon_set_config(const GapExtraBeaconConfig* config) {
    furi_check(extra_beacon.state_mutex);
    furi_check(config);

    furi_check(config->min_adv_interval_ms <= config->max_adv_interval_ms);
    furi_check(config->min_adv_interval_ms >= GAP_MIN_ADV_INTERVAL_MS);

    gap_extra_beacon_sync_nimble();
    if(extra_beacon.extra_beacon_state != GapExtraBeaconStateStopped) {
        return false;
    }

    furi_mutex_acquire(extra_beacon.state_mutex, FuriWaitForever);
    if(config != &extra_beacon.last_config) {
        memcpy(&extra_beacon.last_config, config, sizeof(GapExtraBeaconConfig));
    }
    furi_mutex_release(extra_beacon.state_mutex);

    return true;
}

bool gap_extra_beacon_start(void) {
    furi_check(extra_beacon.state_mutex);
    furi_check(extra_beacon.last_config.min_adv_interval_ms >= GAP_MIN_ADV_INTERVAL_MS);

    gap_extra_beacon_sync_nimble();
    if(extra_beacon.extra_beacon_state != GapExtraBeaconStateStopped) {
        return false;
    }
    if(!nimble_glue_is_started()) {
        return false;
    }

    FURI_LOG_I(TAG, "Starting");
    furi_mutex_acquire(extra_beacon.state_mutex, FuriWaitForever);
    const GapExtraBeaconConfig* config = &extra_beacon.last_config;
    // The additional beacon was a CPU2 host feature; NimBLE runs it instead
    if(!nimble_glue_beacon_start(
           extra_beacon.extra_beacon_data,
           extra_beacon.extra_beacon_data_len,
           config->min_adv_interval_ms,
           config->max_adv_interval_ms,
           config->adv_channel_map,
           config->address_type == GapAddressTypePublic,
           config->address)) {
        FURI_LOG_E(TAG, "Failed to start");
        furi_mutex_release(extra_beacon.state_mutex);
        return false;
    }
    extra_beacon.extra_beacon_state = GapExtraBeaconStateStarted;
    furi_mutex_release(extra_beacon.state_mutex);

    return true;
}

bool gap_extra_beacon_stop(void) {
    furi_check(extra_beacon.state_mutex);

    if(extra_beacon.extra_beacon_state != GapExtraBeaconStateStarted) {
        return false;
    }

    FURI_LOG_I(TAG, "Stopping");
    furi_mutex_acquire(extra_beacon.state_mutex, FuriWaitForever);
    nimble_glue_beacon_stop();
    extra_beacon.extra_beacon_state = GapExtraBeaconStateStopped;
    furi_mutex_release(extra_beacon.state_mutex);

    return true;
}

bool gap_extra_beacon_set_data(const uint8_t* data, uint8_t length) {
    furi_check(extra_beacon.state_mutex);
    furi_check(data);
    furi_check(length <= EXTRA_BEACON_MAX_DATA_SIZE);
    if(!nimble_glue_is_started()) {
        return false;
    }

    furi_mutex_acquire(extra_beacon.state_mutex, FuriWaitForever);
    if(data != extra_beacon.extra_beacon_data) {
        memcpy(extra_beacon.extra_beacon_data, data, length);
    }
    extra_beacon.extra_beacon_data_len = length;

    nimble_glue_beacon_set_data(data, length);
    furi_mutex_release(extra_beacon.state_mutex);

    return true;
}

uint8_t gap_extra_beacon_get_data(uint8_t* data) {
    furi_check(extra_beacon.state_mutex);
    furi_check(data);

    furi_mutex_acquire(extra_beacon.state_mutex, FuriWaitForever);
    memcpy(data, extra_beacon.extra_beacon_data, extra_beacon.extra_beacon_data_len);
    furi_mutex_release(extra_beacon.state_mutex);

    return extra_beacon.extra_beacon_data_len;
}

GapExtraBeaconState gap_extra_beacon_get_state(void) {
    furi_check(extra_beacon.state_mutex);

    gap_extra_beacon_sync_nimble();
    return extra_beacon.extra_beacon_state;
}

const GapExtraBeaconConfig* gap_extra_beacon_get_config(void) {
    furi_check(extra_beacon.state_mutex);

    if(extra_beacon.last_config.min_adv_interval_ms < GAP_MIN_ADV_INTERVAL_MS) {
        return NULL;
    }

    return &extra_beacon.last_config;
}
