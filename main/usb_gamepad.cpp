// SPDX-FileCopyrightText: 2026 John Park for Adafruit Industries
//
// SPDX-License-Identifier: MIT

#include "usb_gamepad.h"
#include "usb_gamepad_decode.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"

static const char *TAG = "usb_gamepad";

#define USB_GAMEPAD_MAX      4
#define HID_DESC_TYPE_HID    0x21
#define HID_DESC_TYPE_REPORT 0x22
#define MAX_REPORT_DESC      1024
#define CLOSE_TIMEOUT_MS     500
#define PENDING_MAX          8

typedef struct {
    bool used;
    bool closing;
    bool connected;
    bool supported;
    usb_device_handle_t dev;
    uint8_t addr;
    uint8_t iface;
    uint8_t ep_in;
    uint8_t ep_out;
    bool xinput;
    uint16_t vid;
    uint16_t pid;
    uint16_t mps;
    uint16_t report_desc_len;
    usb_transfer_t *xfer_in;
    usb_transfer_t *xfer_ctrl;
    usb_transfer_t *xfer_out;
    volatile bool in_busy;
    volatile bool ctrl_busy;
    volatile bool out_busy;
    uint32_t close_start_ms;
    usb_pad_layout_t layout;
    uint32_t buttons;
} pad_t;

static pad_t s_pads[USB_GAMEPAD_MAX];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static usb_host_client_handle_t s_client = NULL;

static uint8_t s_new_addrs[PENDING_MAX];
static int s_new_count = 0;
static usb_device_handle_t s_gone[PENDING_MAX];
static int s_gone_count = 0;

static uint32_t millis_now(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void ascii_from_usb_str(const usb_str_desc_t *sd, char *out, size_t n)
{
    out[0] = '\0';
    if (!sd || sd->bLength < 2) return;
    size_t chars = (sd->bLength - 2) / 2, j = 0;
    for (size_t i = 0; i < chars && j + 1 < n; i++) {
        uint16_t c = sd->wData[i];
        out[j++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
    }
    out[j] = '\0';
}

static void client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    (void)arg;
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        if (s_new_count < PENDING_MAX) s_new_addrs[s_new_count++] = msg->new_dev.address;
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        if (s_gone_count < PENDING_MAX) s_gone[s_gone_count++] = msg->dev_gone.dev_hdl;
    }
}

static void start_in(pad_t *p);

static void in_done_cb(usb_transfer_t *x)
{
    pad_t *p = (pad_t *)x->context;
    p->in_busy = false;
    if (x->status == USB_TRANSFER_STATUS_COMPLETED) {
        uint32_t buttons = 0;
        if (p->supported && usb_pad_decode(&p->layout, x->data_buffer, (uint16_t)x->actual_num_bytes, &buttons)) {
            portENTER_CRITICAL(&s_lock);
            p->buttons = buttons;
            portEXIT_CRITICAL(&s_lock);
        }
    } else if (x->status == USB_TRANSFER_STATUS_NO_DEVICE ||
               x->status == USB_TRANSFER_STATUS_CANCELED) {
        return;
    } else {
        if (x->status == USB_TRANSFER_STATUS_STALL) return;
    }
    if (!p->closing && usb_host_transfer_submit(x) == ESP_OK) p->in_busy = true;
}

static void out_done_cb(usb_transfer_t *x)
{
    ((pad_t *)x->context)->out_busy = false;
}

static void xinput_set_led(pad_t *p, int slot)
{
    if (!p->ep_out || !p->xfer_out || p->out_busy) return;
    uint8_t *b = p->xfer_out->data_buffer;
    b[0] = 0x01;
    b[1] = 0x03;
    b[2] = (uint8_t)(0x06 + (slot & 3));
    p->xfer_out->device_handle = p->dev;
    p->xfer_out->bEndpointAddress = p->ep_out;
    p->xfer_out->num_bytes = 3;
    p->xfer_out->callback = out_done_cb;
    p->xfer_out->context = p;
    if (usb_host_transfer_submit(p->xfer_out) == ESP_OK) p->out_busy = true;
}

static void ctrl_done_cb(usb_transfer_t *x)
{
    pad_t *p = (pad_t *)x->context;
    p->ctrl_busy = false;
    if (p->closing) return;

    const uint8_t *desc = NULL;
    uint16_t len = 0;
    if (x->status == USB_TRANSFER_STATUS_COMPLETED && x->actual_num_bytes > USB_SETUP_PACKET_SIZE) {
        desc = x->data_buffer + USB_SETUP_PACKET_SIZE;
        len = (uint16_t)(x->actual_num_bytes - USB_SETUP_PACKET_SIZE);
    }

    usb_pad_kind_t kind = usb_pad_layout_init(&p->layout, p->vid, p->pid, desc, len);
    p->supported = (kind != USB_PAD_UNSUPPORTED);
    ESP_LOGW(TAG, "USB gamepad slot %d (%04X:%04X): %s",
             (int)(p - s_pads) + 1, p->vid, p->pid,
             p->layout.name ? p->layout.name : "unsupported");

    start_in(p);
}

static void start_in(pad_t *p)
{
    p->xfer_in->device_handle = p->dev;
    p->xfer_in->bEndpointAddress = p->ep_in;
    p->xfer_in->num_bytes = p->mps;
    p->xfer_in->callback = in_done_cb;
    p->xfer_in->context = p;
    if (usb_host_transfer_submit(p->xfer_in) == ESP_OK) p->in_busy = true;
}

static void open_device(uint8_t addr)
{
    usb_device_handle_t dev;
    if (usb_host_device_open(s_client, addr, &dev) != ESP_OK) {
        return;
    }

    const usb_device_desc_t *dd = NULL;
    const usb_config_desc_t *cd = NULL;
    usb_device_info_t info;
    usb_host_get_device_descriptor(dev, &dd);
    usb_host_get_active_config_descriptor(dev, &cd);
    usb_host_device_info(dev, &info);

    char product[40];
    ascii_from_usb_str(info.str_desc_product, product, sizeof(product));
    ESP_LOGW(TAG, "USB device addr %u: %04X:%04X \"%s\"", addr, dd->idVendor, dd->idProduct, product);

    int off = 0;
    const usb_standard_desc_t *d = (const usb_standard_desc_t *)cd;
    int iface = -1, ep_in = -1, ep_out = 0, mps = 0, rlen = 0, cur_iface = -1;
    bool cur_is_hid = false, cur_is_xinput = false, xinput = false;
    while ((d = usb_parse_next_descriptor(d, cd->wTotalLength, &off)) != NULL) {
        const uint8_t *b = (const uint8_t *)d;
        if (d->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
            if (iface >= 0) break;
            cur_iface = b[2];
            cur_is_hid = (b[5] == USB_CLASS_HID) && (b[3] == 0);
            cur_is_xinput = (b[5] == 0xFF && b[6] == 0x5D && b[7] == 0x01 && b[3] == 0);
            rlen = 0;
        } else if (cur_is_hid && d->bDescriptorType == HID_DESC_TYPE_HID && d->bLength >= 9) {
            if (b[6] == HID_DESC_TYPE_REPORT) rlen = b[7] | (b[8] << 8);
        } else if ((cur_is_hid || cur_is_xinput) && d->bDescriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
            const usb_ep_desc_t *ep = (const usb_ep_desc_t *)d;
            if ((ep->bmAttributes & 0x03) != 0x03) continue;
            if (ep->bEndpointAddress & 0x80) {
                if (ep_in < 0) {
                    iface = cur_iface;
                    ep_in = ep->bEndpointAddress;
                    mps = ep->wMaxPacketSize & 0x7FF;
                    xinput = cur_is_xinput;
                }
            } else if (cur_is_xinput) {
                ep_out = ep->bEndpointAddress;
            }
        }
    }

    if (iface < 0) {
        usb_host_device_close(s_client, dev);
        return;
    }

    pad_t *p = NULL;
    for (int i = 0; i < USB_GAMEPAD_MAX; i++) {
        if (!s_pads[i].used) {
            p = &s_pads[i];
            break;
        }
    }
    if (!p) {
        usb_host_device_close(s_client, dev);
        return;
    }

    if (usb_host_interface_claim(s_client, dev, (uint8_t)iface, 0) != ESP_OK) {
        usb_host_device_close(s_client, dev);
        return;
    }

    int slot = (int)(p - s_pads);
    memset(p, 0, sizeof(*p));
    p->used = true;
    p->connected = true;
    p->dev = dev;
    p->addr = addr;
    p->iface = (uint8_t)iface;
    p->ep_in = (uint8_t)ep_in;
    p->ep_out = (uint8_t)ep_out;
    p->xinput = xinput;
    p->vid = dd->idVendor;
    p->pid = dd->idProduct;
    p->mps = (uint16_t)mps;
    if (rlen <= 0 || rlen > MAX_REPORT_DESC) rlen = MAX_REPORT_DESC;
    p->report_desc_len = (uint16_t)rlen;

    if (xinput) {
        if (usb_host_transfer_alloc(mps, 0, &p->xfer_in) != ESP_OK ||
            (ep_out && usb_host_transfer_alloc(8, 0, &p->xfer_out) != ESP_OK)) {
            return;
        }
        usb_pad_layout_xinput(&p->layout);
        p->supported = true;
        xinput_set_led(p, slot);
        start_in(p);
        return;
    }

    if (usb_host_transfer_alloc(mps, 0, &p->xfer_in) != ESP_OK ||
        usb_host_transfer_alloc(USB_SETUP_PACKET_SIZE + rlen, 0, &p->xfer_ctrl) != ESP_OK) {
        return;
    }

    usb_setup_packet_t *sp = (usb_setup_packet_t *)p->xfer_ctrl->data_buffer;
    sp->bmRequestType = 0x81;
    sp->bRequest = USB_B_REQUEST_GET_DESCRIPTOR;
    sp->wValue = (HID_DESC_TYPE_REPORT << 8);
    sp->wIndex = (uint16_t)iface;
    sp->wLength = (uint16_t)rlen;
    p->xfer_ctrl->device_handle = dev;
    p->xfer_ctrl->bEndpointAddress = 0;
    p->xfer_ctrl->num_bytes = USB_SETUP_PACKET_SIZE + rlen;
    p->xfer_ctrl->callback = ctrl_done_cb;
    p->xfer_ctrl->context = p;
    if (usb_host_transfer_submit_control(s_client, p->xfer_ctrl) == ESP_OK) p->ctrl_busy = true;
    else ctrl_done_cb(p->xfer_ctrl);
}

static void begin_close(usb_device_handle_t dev)
{
    for (int i = 0; i < USB_GAMEPAD_MAX; i++) {
        pad_t *p = &s_pads[i];
        if (!p->used || p->dev != dev || p->closing) continue;
        p->closing = true;
        p->close_start_ms = millis_now();
        portENTER_CRITICAL(&s_lock);
        p->connected = false;
        p->buttons = 0;
        portEXIT_CRITICAL(&s_lock);
        usb_host_endpoint_halt(dev, p->ep_in);
        usb_host_endpoint_flush(dev, p->ep_in);
        if (p->ep_out) {
            usb_host_endpoint_halt(dev, p->ep_out);
            usb_host_endpoint_flush(dev, p->ep_out);
        }
        ESP_LOGW(TAG, "USB gamepad slot %d unplugged", i + 1);
        return;
    }
    usb_host_device_close(s_client, dev);
}

static void finish_closes(void)
{
    for (int i = 0; i < USB_GAMEPAD_MAX; i++) {
        pad_t *p = &s_pads[i];
        if (!p->used || !p->closing) continue;
        bool busy = p->in_busy || p->ctrl_busy || p->out_busy;
        bool timed_out = (millis_now() - p->close_start_ms) >= CLOSE_TIMEOUT_MS;
        if (busy && !timed_out) continue;

        usb_host_interface_release(s_client, p->dev, p->iface);
        usb_host_device_close(s_client, p->dev);
        if (!p->in_busy && p->xfer_in) usb_host_transfer_free(p->xfer_in);
        if (!p->ctrl_busy && p->xfer_ctrl) usb_host_transfer_free(p->xfer_ctrl);
        if (!p->out_busy && p->xfer_out) usb_host_transfer_free(p->xfer_out);
        p->used = false;
        p->closing = false;
    }
}

static void usb_lib_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) usb_host_device_free_all();
    }
}

static void usb_client_task(void *arg)
{
    (void)arg;
    for (;;) {
        usb_host_client_handle_events(s_client, pdMS_TO_TICKS(10));
        while (s_new_count > 0) {
            uint8_t a = s_new_addrs[0];
            for (int i = 1; i < s_new_count; i++) s_new_addrs[i - 1] = s_new_addrs[i];
            s_new_count--;
            open_device(a);
        }
        while (s_gone_count > 0) {
            usb_device_handle_t d = s_gone[0];
            for (int i = 1; i < s_gone_count; i++) s_gone[i - 1] = s_gone[i];
            s_gone_count--;
            begin_close(d);
        }
        finish_closes();
    }
}

#ifdef CONFIG_USB_HOST_ENABLE_ENUM_FILTER_CALLBACK
static bool enum_filter_accept_all(const usb_device_desc_t *dev_desc, uint8_t *bConfigurationValue)
{
    (void)dev_desc;
    (void)bConfigurationValue;
    return true;
}
#endif

bool usb_gamepad_init(void)
{
    if (s_client) return true;

    usb_host_config_t cfg = {};
    cfg.intr_flags = ESP_INTR_FLAG_LEVEL1;
    cfg.peripheral_map = 0;
#ifdef CONFIG_USB_HOST_ENABLE_ENUM_FILTER_CALLBACK
    cfg.enum_filter_cb = enum_filter_accept_all;
#endif
    esp_err_t err = usb_host_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "usb_host_install failed: %s", esp_err_to_name(err));
        return false;
    }
    xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, NULL, 5, NULL, 1);

    usb_host_client_config_t ccfg = {};
    ccfg.is_synchronous = false;
    ccfg.max_num_event_msg = 8;
    ccfg.async.client_event_callback = client_event_cb;
    ccfg.async.callback_arg = NULL;
    err = usb_host_client_register(&ccfg, &s_client);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "usb_host_client_register failed: %s", esp_err_to_name(err));
        return false;
    }
    xTaskCreatePinnedToCore(usb_client_task, "usb_client", 6144, NULL, 5, NULL, 1);
    return true;
}

uint32_t usb_gamepad_get_buttons(void)
{
    uint32_t buttons = 0;
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < USB_GAMEPAD_MAX; i++) {
        if (s_pads[i].connected) {
            buttons |= s_pads[i].buttons;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return buttons;
}
