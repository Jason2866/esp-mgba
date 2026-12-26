// No messages from Bluetooth, like CONFIG_BT_STACK_NO_LOG. Comment out to find errors.
#define LOG_LOCAL_LEVEL ESP_LOG_NONE

#include "bt_gamepad.h"
#include "usb_gamepad_decode.h"

#include <stdatomic.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_hidh_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

// Internal to Bluedroid, see request_sniff()
#include "osi/thread.h"
#include "stack/btm_api.h"
#include "stack/btu.h"

static const char *TAG = "bt_gamepad";

#define PAIR_INQUIRY_LEN     24    // in units of 1.28 s
#define EVENT_TIMEOUT_MS     2000
#define SWITCH_TASK_STACK    4096
#define SWITCH_TASK_CORE     0     // like the Bluetooth tasks: core 1 draws and is the bottleneck

// A DualSense sends up to 800 reports a second, which takes a third of core 0. In sniff mode it
// may only send at a fixed interval, and always its latest state.
#define SNIFF_INTERVAL       12    // slots of 0.625 ms: 7.5 ms, twice per frame
#define SNIFF_ATTEMPT        2     // times per interval the controller is asked
#define SNIFF_MAX_REQUESTS   5     // in a row, for a controller that refuses
#define SNIFF_STABLE_MS      1000
#define SNIFF_POST_WAIT_MS   50

static _Atomic bt_gamepad_state_t s_state = BT_GAMEPAD_OFF;
static _Atomic uint32_t s_buttons;
static SemaphoreHandle_t s_hid_event;  // HID host initialized, disconnected or deinitialized
static _Atomic bool s_connected;
static _Atomic bool s_hid_ready;       // HID host initialized without an error
static bool s_found;                   // Bluetooth task only
static esp_bd_addr_t s_address;
static int s_sniff_requests;           // Bluetooth task only, like the next one
static TickType_t s_sniff_since;

static bool set_state_from(bt_gamepad_state_t from, bt_gamepad_state_t to)
{
    return atomic_compare_exchange_strong(&s_state, &from, to);
}

static void set_connectable(bool on)
{
    esp_bt_gap_set_scan_mode(on ? ESP_BT_CONNECTABLE : ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
}

static void set_sniff_mode(void *arg)
{
    tBTM_PM_PWR_MD mode = {
        .max = SNIFF_INTERVAL,
        .min = SNIFF_INTERVAL,
        .attempt = SNIFF_ATTEMPT,
        .timeout = 1,
        .mode = BTM_PM_MD_SNIFF | BTM_PM_MD_FORCE,
    };
    tBTM_STATUS status = BTM_SetPowerMode(BTM_PM_SET_ONLY_ID, s_address, &mode);
    if (status != BTM_CMD_STARTED && status != BTM_CMD_STORED && status != BTM_SUCCESS) {
        ESP_LOGW(TAG, "sniff mode: error %d", status);
    }
}

// ESP-IDF has no public call for this, and by itself enters sniff mode only after 30 s without
// reports. The power manager of the stack isn't locked: it must be called in the stack's own task.
static void request_sniff(void)
{
    if (s_sniff_requests >= SNIFF_MAX_REQUESTS) {
        return;
    }
    ++s_sniff_requests;
    if (!osi_thread_post(btu_get_current_thread(), set_sniff_mode, NULL, 0, SNIFF_POST_WAIT_MS)) {
        ESP_LOGW(TAG, "sniff mode: not requested");
    }
}

// ON or SEARCHING becomes CONNECTED. Any other state stays: BUSY belongs to the switch task,
// also when it was set just now. was: the state before.
static bool set_connected(bt_gamepad_state_t *was)
{
    *was = atomic_load(&s_state);
    while (*was == BT_GAMEPAD_ON || *was == BT_GAMEPAD_SEARCHING) {
        if (atomic_compare_exchange_weak(&s_state, was, BT_GAMEPAD_CONNECTED)) {
            return true;
        }
    }
    return false;
}

static void hid_callback(esp_hidh_cb_event_t event, esp_hidh_cb_param_t *param)
{
    switch (event) {
    case ESP_HIDH_DATA_IND_EVT: {
        uint32_t buttons;
        if (usb_pad_decode_bt(param->data_ind.data, param->data_ind.len, &buttons)) {
            atomic_store(&s_buttons, buttons);
        }
        break;
    }
    case ESP_HIDH_OPEN_EVT:
        if (param->open.conn_status == ESP_HIDH_CONN_STATE_CONNECTING) {
            break;
        }
        if (param->open.status == ESP_HIDH_OK && param->open.conn_status == ESP_HIDH_CONN_STATE_CONNECTED) {
            ESP_LOGW(TAG, "controller connected");
            atomic_store(&s_connected, true);
            memcpy(s_address, param->open.bd_addr, sizeof(s_address));
            bt_gamepad_state_t was;
            if (set_connected(&was)) {
                if (was == BT_GAMEPAD_SEARCHING) {
                    esp_bt_gap_cancel_discovery();
                }
                set_connectable(false);
                s_sniff_requests = 0;
                s_sniff_since = xTaskGetTickCount();
                request_sniff();
            }
        } else {
            ESP_LOGW(TAG, "connection failed (%d)", param->open.status);
            set_state_from(BT_GAMEPAD_SEARCHING, BT_GAMEPAD_ON);
        }
        break;
    case ESP_HIDH_CLOSE_EVT:
        if (param->close.conn_status != ESP_HIDH_CONN_STATE_DISCONNECTED) {
            break;
        }
        ESP_LOGW(TAG, "controller disconnected");
        atomic_store(&s_connected, false);
        atomic_store(&s_buttons, 0);
        if (set_state_from(BT_GAMEPAD_CONNECTED, BT_GAMEPAD_ON)) {
            set_connectable(true);
        }
        xSemaphoreGive(s_hid_event);
        break;
    case ESP_HIDH_INIT_EVT:
        atomic_store(&s_hid_ready, param->init.status == ESP_HIDH_OK);
        xSemaphoreGive(s_hid_event);
        break;
    case ESP_HIDH_DEINIT_EVT:
        xSemaphoreGive(s_hid_event);
        break;
    default:
        break;
    }
}

static bool is_gamepad(const esp_bt_gap_cb_param_t *param)
{
    for (int i = 0; i < param->disc_res.num_prop; ++i) {
        const esp_bt_gap_dev_prop_t *prop = &param->disc_res.prop[i];
        if (prop->type == ESP_BT_GAP_DEV_PROP_COD) {
            uint32_t cod;
            memcpy(&cod, prop->val, sizeof(cod));
            // major class peripheral, minor class gamepad
            return (cod & 0x1F00) == 0x0500 && (cod & 0x3C) == 0x08;
        }
    }
    return false;
}

static void gap_callback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT:
        if (!s_found && atomic_load(&s_state) == BT_GAMEPAD_SEARCHING && is_gamepad(param)) {
            s_found = true;
            memcpy(s_address, param->disc_res.bda, sizeof(s_address));
            esp_bt_gap_cancel_discovery();
        }
        break;
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED) {
            break;
        }
        if (atomic_load(&s_state) == BT_GAMEPAD_SEARCHING &&
                (!s_found || esp_bt_hid_host_connect(s_address) != ESP_OK)) {
            set_state_from(BT_GAMEPAD_SEARCHING, BT_GAMEPAD_ON);
        }
        break;
    case ESP_BT_GAP_MODE_CHG_EVT:
        if (param->mode_chg.mode == ESP_BT_PM_MD_SNIFF) {
            s_sniff_since = xTaskGetTickCount();
            ESP_LOGW(TAG, "a report every %u us", param->mode_chg.interval * 625u);
        } else if (atomic_load(&s_connected) && atomic_load(&s_state) == BT_GAMEPAD_CONNECTED) {
            if (xTaskGetTickCount() - s_sniff_since >= pdMS_TO_TICKS(SNIFF_STABLE_MS)) {
                s_sniff_requests = 0;
            }
            request_sniff();
        }
        break;
    case ESP_BT_GAP_CFM_REQ_EVT:
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat != ESP_BT_STATUS_SUCCESS) {
            // The controller was paired with something else since: forget the old key.
            ESP_LOGW(TAG, "pairing failed (%d)", param->auth_cmpl.stat);
            esp_bt_gap_remove_bond_device(param->auth_cmpl.bda);
        }
        break;
    default:
        break;
    }
}

static bool wait_hid_event(void)
{
    return xSemaphoreTake(s_hid_event, pdMS_TO_TICKS(EVENT_TIMEOUT_MS)) == pdTRUE;
}

static void stop(void)
{
    if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED) {
        esp_bt_gap_cancel_discovery();
        xSemaphoreTake(s_hid_event, 0);
        if (atomic_load(&s_connected) && esp_bt_hid_host_disconnect(s_address) == ESP_OK) {
            wait_hid_event();
        }
        xSemaphoreTake(s_hid_event, 0);
        if (esp_bt_hid_host_deinit() == ESP_OK) {
            wait_hid_event();
        }
        esp_bluedroid_disable();
    }
    if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_INITIALIZED) {
        esp_bluedroid_deinit();
    }
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED) {
        esp_bt_controller_disable();
    }
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED) {
        esp_bt_controller_deinit();
    }
    atomic_store(&s_connected, false);
    atomic_store(&s_buttons, 0);
}

#define RETURN_ON_ERROR(call) do { \
        esp_err_t err_ = (call); \
        if (err_ != ESP_OK) { \
            ESP_LOGE(TAG, "%s: %s", #call, esp_err_to_name(err_)); \
            return false; \
        } \
    } while (0)

static bool start(void)
{
    // Holds the keys of paired controllers.
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        RETURN_ON_ERROR(nvs_flash_erase());
        err = nvs_flash_init();
    }
    RETURN_ON_ERROR(err);

    esp_bt_controller_config_t controller = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    RETURN_ON_ERROR(esp_bt_controller_init(&controller));
    RETURN_ON_ERROR(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
    esp_bluedroid_config_t bluedroid = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    RETURN_ON_ERROR(esp_bluedroid_init_with_cfg(&bluedroid));
    RETURN_ON_ERROR(esp_bluedroid_enable());
    RETURN_ON_ERROR(esp_bt_gap_register_callback(gap_callback));

    // No display, no keyboard: the controller pairs without a code.
    esp_bt_io_cap_t io_cap = ESP_BT_IO_CAP_NONE;
    RETURN_ON_ERROR(esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io_cap, sizeof(io_cap)));

    RETURN_ON_ERROR(esp_bt_hid_host_register_callback(hid_callback));
    xSemaphoreTake(s_hid_event, 0);
    atomic_store(&s_hid_ready, false);
    RETURN_ON_ERROR(esp_bt_hid_host_init());
    if (!wait_hid_event() || !atomic_load(&s_hid_ready)) {
        ESP_LOGE(TAG, "HID host not initialized");
        return false;
    }
    return true;
}

static void switch_task(void *arg)
{
    if (arg) {
        if (start()) {
            atomic_store(&s_state, BT_GAMEPAD_ON);
            set_connectable(true);
            ESP_LOGW(TAG, "Bluetooth on, %d paired", esp_bt_gap_get_bond_device_num());
        } else {
            stop();
            atomic_store(&s_state, BT_GAMEPAD_FAILED);
        }
    } else {
        stop();
        atomic_store(&s_state, BT_GAMEPAD_OFF);
        ESP_LOGW(TAG, "Bluetooth off");
    }
    vTaskDelete(NULL);
}

void bt_gamepad_set_enabled(bool enable)
{
    bt_gamepad_state_t state = atomic_load(&s_state);
    bool is_off = state == BT_GAMEPAD_OFF || state == BT_GAMEPAD_FAILED;
    // The touch and the console task may both get here: only one of them switches.
    if (state == BT_GAMEPAD_BUSY || enable != is_off || !set_state_from(state, BT_GAMEPAD_BUSY)) {
        return;
    }
    if (!s_hid_event) {
        s_hid_event = xSemaphoreCreateBinary();
        if (!s_hid_event) {
            atomic_store(&s_state, state);
            return;
        }
    }
    if (xTaskCreatePinnedToCore(switch_task, "bt_switch", SWITCH_TASK_STACK, enable ? (void *)1 : NULL, 5, NULL,
                                SWITCH_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "no memory for the switch task");
        atomic_store(&s_state, state);
    }
}

void bt_gamepad_pair(void)
{
    if (!set_state_from(BT_GAMEPAD_ON, BT_GAMEPAD_SEARCHING)) {
        return;
    }
    s_found = false;
    if (esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, PAIR_INQUIRY_LEN, 0) != ESP_OK) {
        set_state_from(BT_GAMEPAD_SEARCHING, BT_GAMEPAD_ON);
    }
}

bt_gamepad_state_t bt_gamepad_state(void)
{
    return atomic_load(&s_state);
}

uint32_t bt_gamepad_get_buttons(void)
{
    return atomic_load(&s_buttons);
}
