#include "bt_i.h"
#include "bt_keys_storage.h"

#include <core/check.h>
#include <furi_hal_bt.h>
#include <furi_hal_bt_hci.h>
#include <services/battery_service.h>
#include <notification/notification_messages.h>
#include <gui/elements.h>
#include <assets_icons.h>
#include <profiles/serial_profile.h>
#include <nimble_glue.h>
#include <gatt_host_shim.h>
#include <ble_dispatch.h>

#define TAG "BtSrv"

#define ICON_SPACER 2

static void bt_draw_statusbar_callback(Canvas* canvas, void* context) {
    furi_assert(context);

    Bt* bt = context;
    uint8_t draw_offset = 0;
    if(bt->beacon_active) {
        canvas_draw_icon(canvas, 0, 0, &I_BLE_beacon_7x8);
        draw_offset += icon_get_width(&I_BLE_beacon_7x8) + ICON_SPACER;
    }
    if(bt->status == BtStatusAdvertising) {
        canvas_draw_icon(canvas, draw_offset, 0, &I_Bluetooth_Idle_5x8);
    } else if(bt->status == BtStatusConnected) {
        canvas_draw_icon(canvas, draw_offset, 0, &I_Bluetooth_Connected_16x8);
    }
}

static ViewPort* bt_statusbar_view_port_alloc(Bt* bt) {
    ViewPort* statusbar_view_port = view_port_alloc();
    view_port_set_width(statusbar_view_port, 5);
    view_port_draw_callback_set(statusbar_view_port, bt_draw_statusbar_callback, bt);
    view_port_enabled_set(statusbar_view_port, false);
    return statusbar_view_port;
}

static void bt_pin_code_view_port_draw_callback(Canvas* canvas, void* context) {
    furi_assert(context);
    Bt* bt = context;
    char pin_code_info[24];
    canvas_draw_icon(canvas, 0, 0, &I_BLE_Pairing_128x64);
    snprintf(pin_code_info, sizeof(pin_code_info), "Pairing code\n%06lu", bt->pin_code);
    elements_multiline_text_aligned(canvas, 64, 4, AlignCenter, AlignTop, pin_code_info);
    elements_button_left(canvas, "Quit");
}

static void bt_pin_code_view_port_input_callback(InputEvent* event, void* context) {
    furi_assert(context);
    Bt* bt = context;
    if(event->type == InputTypeShort) {
        if(event->key == InputKeyLeft || event->key == InputKeyBack) {
            view_port_enabled_set(bt->pin_code_view_port, false);
        }
    }
}

static void bt_storage_callback(const void* message, void* context) {
    furi_assert(context);
    Bt* bt = context;
    const StorageEvent* event = message;

    if(event->type == StorageEventTypeCardMount) {
        const BtMessage msg = {
            .type = BtMessageTypeReloadKeysSettings,
        };

        furi_check(
            furi_message_queue_put(bt->message_queue, &msg, FuriWaitForever) == FuriStatusOk);
    }
}

static ViewPort* bt_pin_code_view_port_alloc(Bt* bt) {
    ViewPort* view_port = view_port_alloc();
    view_port_draw_callback_set(view_port, bt_pin_code_view_port_draw_callback, bt);
    view_port_input_callback_set(view_port, bt_pin_code_view_port_input_callback, bt);
    view_port_enabled_set(view_port, false);
    return view_port;
}

static void bt_pin_code_show(Bt* bt, uint32_t pin_code) {
    bt->pin_code = pin_code;
    if(!bt->pin_code_view_port) {
        // Pin code view port
        bt->pin_code_view_port = bt_pin_code_view_port_alloc(bt);
        gui_add_view_port(bt->gui, bt->pin_code_view_port, GuiLayerFullscreen);
    }
    notification_message(bt->notification, &sequence_display_backlight_on);
    // NimBLE pairs by passkey only: without the number the peer cannot pair
    if(bt->suppress_pin_screen && !bt->nimble_active) return;

    gui_view_port_send_to_front(bt->gui, bt->pin_code_view_port);
    view_port_enabled_set(bt->pin_code_view_port, true);
}

static void bt_pin_code_hide(Bt* bt) {
    bt->pin_code = 0;
    if(bt->pin_code_view_port && view_port_is_enabled(bt->pin_code_view_port)) {
        view_port_enabled_set(bt->pin_code_view_port, false);
    }
}

static void bt_battery_level_changed_callback(const void* _event, void* context) {
    furi_assert(_event);
    furi_assert(context);

    Bt* bt = context;
    BtMessage message = {};
    const PowerEvent* event = _event;
    bool is_charging = false;
    switch(event->type) {
    case PowerEventTypeBatteryLevelChanged:
        message.type = BtMessageTypeUpdateBatteryLevel;
        message.data.battery_level = event->data.battery_level;
        furi_check(
            furi_message_queue_put(bt->message_queue, &message, FuriWaitForever) == FuriStatusOk);
        break;
    case PowerEventTypeStartCharging:
        is_charging = true;
        /* fallthrough */
    case PowerEventTypeFullyCharged:
    case PowerEventTypeStopCharging:
        message.type = BtMessageTypeUpdatePowerState;
        message.data.power_state_charging = is_charging;
        furi_check(
            furi_message_queue_put(bt->message_queue, &message, FuriWaitForever) == FuriStatusOk);
        break;
    }
}

Bt* bt_alloc(void) {
    Bt* bt = malloc(sizeof(Bt));
    bt->current_profile = NULL;
    // Keys storage
    bt->keys_storage = bt_keys_storage_alloc(BT_KEYS_STORAGE_PATH);
    // Alloc queue
    bt->message_queue = furi_message_queue_alloc(8, sizeof(BtMessage));

    // Setup statusbar view port
    bt->statusbar_view_port = bt_statusbar_view_port_alloc(bt);
    // Notification
    bt->notification = furi_record_open(RECORD_NOTIFICATION);
    // Gui
    bt->gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(bt->gui, bt->statusbar_view_port, GuiLayerStatusBarLeft);

    // Dialogs
    bt->dialogs = furi_record_open(RECORD_DIALOGS);

    // Power
    bt->power = furi_record_open(RECORD_POWER);
    FuriPubSub* power_pubsub = power_get_pubsub(bt->power);
    furi_pubsub_subscribe(power_pubsub, bt_battery_level_changed_callback, bt);

    return bt;
}

static void bt_statusbar_update(Bt* bt) {
    uint8_t active_icon_width = 0;
    if(bt->beacon_active) {
        active_icon_width = icon_get_width(&I_BLE_beacon_7x8) + ICON_SPACER;
    }
    if(bt->status == BtStatusAdvertising) {
        active_icon_width += icon_get_width(&I_Bluetooth_Idle_5x8);
    } else if(bt->status == BtStatusConnected) {
        active_icon_width += icon_get_width(&I_Bluetooth_Connected_16x8);
    }

    if(active_icon_width > 0) {
        view_port_set_width(bt->statusbar_view_port, active_icon_width);
        view_port_enabled_set(bt->statusbar_view_port, true);
        // view_port_enabled_set() is a no-op when it was already enabled, but the icon just changed
        view_port_update(bt->statusbar_view_port);
    } else {
        view_port_enabled_set(bt->statusbar_view_port, false);
    }
}

static void bt_show_warning(Bt* bt, const char* text) {
    if(!bt->dialog_message) {
        bt->dialog_message = dialog_message_alloc();
    }
    dialog_message_set_text(bt->dialog_message, text, 64, 28, AlignCenter, AlignCenter);
    dialog_message_set_buttons(bt->dialog_message, "Quit", NULL, NULL);
    dialog_message_show(bt->dialogs, bt->dialog_message);
}

// NimBLE serves the serial profile itself. App profiles start over the GATT
// shim, as furi_hal_bt_change_app would start them over CPU2.
static void bt_nimble_change_profile(Bt* bt, BtMessage* message) {
    const FuriHalBleProfileTemplate* template = message->data.profile.template;
    // Sized like BleProfileSerial, so its accessors find NULL services
    static struct {
        FuriHalBleProfileBase base;
        void* services[3];
    } serial_profile;

    // As stock, a profile change drops the link
    nimble_glue_disconnect();
    if(bt->nimble_profile_started) {
        bt->current_profile->config->stop(bt->current_profile);
        bt->nimble_profile_started = false;
    }

    FuriHalBleProfileBase* instance = NULL;
    if(!template || template == ble_profile_serial) {
        serial_profile.base.config = ble_profile_serial;
        instance = &serial_profile.base;
    } else {
        instance = template->start(message->data.profile.params);
        bt->nimble_profile_started = instance != NULL;
    }
    nimble_glue_set_hid_advertised(ble_gatt_host_shim_has_hid());
    ble_gatt_host_shim_commit();
    nimble_glue_set_advertising_enabled(bt->bt_settings.enabled);

    bt->current_profile = instance;
    if(message->profile_instance) *message->profile_instance = instance;
    if(message->result) *message->result = instance != NULL;
}

static void bt_change_profile(Bt* bt, BtMessage* message) {
    if(bt->nimble_active) {
        bt_nimble_change_profile(bt, message);
    } else {
        bt_show_warning(bt, "Radio stack doesn't support this app");
        if(message->result) {
            *message->result = false;
        }
        if(message->profile_instance) {
            *message->profile_instance = NULL;
        }
    }
}

static void bt_close_connection(Bt* bt) {
    if(bt->nimble_active) {
        nimble_glue_disconnect();
    }
}

static void bt_apply_settings(Bt* bt) {
    if(bt->bt_settings.enabled) {
        furi_hal_bt_start_advertising();
    } else {
        furi_hal_bt_stop_advertising();
    }
}

static void bt_handle_get_settings(Bt* bt, BtMessage* message) {
    *message->data.settings = bt->bt_settings;
}

static void bt_handle_set_settings(Bt* bt, BtMessage* message) {
    bt->bt_settings = *message->data.csettings;
    bt_apply_settings(bt);
    bt_settings_save(&bt->bt_settings);
}

// Mirrors the host state into the status bar and the PIN screen
static void bt_nimble_poll_callback(void* context) {
    Bt* bt = context;

    BtStatus status = BtStatusOff;
    if(nimble_glue_is_connected()) {
        status = BtStatusConnected;
    } else if(nimble_glue_is_advertising()) {
        status = BtStatusAdvertising;
    }
    // A state counts as shown only once its message is queued
    bool beacon = furi_hal_bt_extra_beacon_is_active();
    if(status != bt->status || beacon != bt->beacon_active) {
        BtStatus previous = bt->status;
        bool previous_beacon = bt->beacon_active;
        bt->status = status;
        bt->beacon_active = beacon;
        BtMessage message = {.type = BtMessageTypeUpdateStatus};
        if(furi_message_queue_put(bt->message_queue, &message, 0) != FuriStatusOk) {
            bt->status = previous;
            bt->beacon_active = previous_beacon;
        }
    }

    bool pairing = nimble_glue_is_pairing();
    if(pairing != bt->nimble_pin_shown) {
        // UpdateStatus hides the PIN screen
        BtMessage message = {.type = BtMessageTypeUpdateStatus};
        if(pairing) {
            message.type = BtMessageTypePinCodeShow;
            message.data.pin_code = nimble_glue_passkey();
        }
        if(furi_message_queue_put(bt->message_queue, &message, 0) == FuriStatusOk) {
            bt->nimble_pin_shown = pairing;
        }
    }
}

// The HID report map and reports and the battery level map onto NimBLE's
// services; the rest is served statically
static void bt_nimble_gatt_update(
    uint16_t char_uuid16,
    uint16_t report_ref,
    const uint8_t* data,
    uint16_t len,
    void* context) {
    UNUSED(context);
    if(char_uuid16 == 0x2A4D /* HID report */ && (report_ref >> 8) == 0x01 /* input */) {
        nimble_glue_hid_input_report(report_ref & 0xFF, data, len);
    } else if(char_uuid16 == 0x2A4B /* HID report map */) {
        nimble_glue_hid_set_report_map(data, len);
    } else if(char_uuid16 == 0x2A19 /* battery level */ && len >= 1) {
        nimble_glue_set_battery_level(data[0]);
    }
}

static const BleGattHostShim bt_nimble_gatt_shim = {
    .on_update = bt_nimble_gatt_update,
};

// The HCILayer radio has no host on CPU2: run NimBLE on the raw controller
static bool bt_nimble_start(Bt* bt) {
    nimble_transport_furi_attach();
    if(!furi_hal_bt_hci_acquire()) return false;
    if(!nimble_glue_start()) {
        furi_hal_bt_hci_release();
        return false;
    }
    ble_dispatch_init();
    ble_gatt_host_shim_set(&bt_nimble_gatt_shim);
    bt->nimble_active = true;
    FuriTimer* timer = furi_timer_alloc(bt_nimble_poll_callback, FuriTimerTypePeriodic, bt);
    furi_timer_start(timer, furi_ms_to_ticks(400));
    return true;
}

int32_t bt_srv(void* p) {
    UNUSED(p);
    Bt* bt = bt_alloc();

    if(furi_hal_rtc_get_boot_mode() != FuriHalRtcBootModeNormal) {
        FURI_LOG_W(TAG, "Skipping start in special boot mode");
        ble_glue_wait_for_c2_start(FURI_HAL_BT_C2_START_TIMEOUT);
        furi_record_create(RECORD_BT, bt);

        furi_thread_suspend(furi_thread_get_current_id());
        return 0;
    }

    if(furi_hal_bt_start_radio_stack() && bt_nimble_start(bt)) {
        bt_settings_load(&bt->bt_settings);
        bt_apply_settings(bt);
        // Bonds live on the card: pick them up if it mounts late
        Storage* storage = furi_record_open(RECORD_STORAGE);
        furi_pubsub_subscribe(storage_get_pubsub(storage), bt_storage_callback, bt);
        furi_record_close(RECORD_STORAGE);
    } else {
        FURI_LOG_E(TAG, "Radio stack start failed");
    }

    furi_record_create(RECORD_BT, bt);

    BtMessage message;

    while(1) {
        furi_check(
            furi_message_queue_get(bt->message_queue, &message, FuriWaitForever) == FuriStatusOk);
        FURI_LOG_D(
            TAG,
            "call %d, lock 0x%p, result 0x%p",
            message.type,
            (void*)message.lock,
            (void*)message.result);
        if(message.type == BtMessageTypeUpdateStatus) {
            // Update view ports
            bt_statusbar_update(bt);
            bt_pin_code_hide(bt);
            if(bt->status_changed_cb) {
                bt->status_changed_cb(bt->status, bt->status_changed_ctx);
            }
        } else if(message.type == BtMessageTypeUpdateBatteryLevel) {
            // Update battery level
            furi_hal_bt_update_battery_level(message.data.battery_level);
        } else if(message.type == BtMessageTypeUpdatePowerState) {
            furi_hal_bt_update_power_state(message.data.power_state_charging);
        } else if(message.type == BtMessageTypePinCodeShow) {
            // Display PIN code
            bt_pin_code_show(bt, message.data.pin_code);
        } else if(message.type == BtMessageTypeSetProfile) {
            bt_change_profile(bt, &message);
        } else if(message.type == BtMessageTypeDisconnect) {
            bt_close_connection(bt);
        } else if(message.type == BtMessageTypeForgetBondedDevices) {
            bt_keys_storage_delete(bt->keys_storage);
        } else if(message.type == BtMessageTypeGetSettings) {
            bt_handle_get_settings(bt, &message);
        } else if(message.type == BtMessageTypeSetSettings) {
            bt_handle_set_settings(bt, &message);
        } else if(message.type == BtMessageTypeReloadKeysSettings) {
            if(bt->nimble_active) {
                nimble_glue_reload_bonds();
            }
        }

        if(message.lock) api_lock_unlock(message.lock);
    }

    return 0;
}
