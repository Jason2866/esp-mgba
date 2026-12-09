/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO., LTD
 * SPDX-License-Identifier: LicenseRef-Espressif-Modified-MIT
 *
 * See LICENSE file for details.
 */

#include "esp_log.h"
#include "esp_err.h"
#include "esp_board_entry.h"

#if __has_include(<esp_lcd_touch_gt1151.h>)
#include "esp_lcd_touch_gt1151.h"
#endif  /* __has_include(<esp_lcd_touch_gt1151.h>) */

static const char *TAG = "S31_KORVO1_SETUP_DEVICE";

#if __has_include(<esp_lcd_touch_gt1151.h>)
__attribute__((weak)) esp_err_t lcd_touch_factory_entry_t(esp_lcd_panel_io_handle_t io,
                                                          const esp_lcd_touch_config_t *touch_dev_config,
                                                          esp_lcd_touch_handle_t *ret_touch)
{
    esp_err_t ret = esp_lcd_touch_new_i2c_gt1151(io, touch_dev_config, ret_touch);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create GT1151 touch driver: %s", esp_err_to_name(ret));
        return ret;
    }

    return ESP_OK;
}
#endif  /* __has_include(<esp_lcd_touch_gt1151.h>) */

/*
 * Re-register sub-device entries for this board.
 *
 * pioarduino's linker invocation does not preserve the --whole-archive bracket
 * around libespressif__esp_board_manager.a, so objects whose only content is a
 * static-const struct in .esp_board_entries_desc are dropped at link time.
 *
 * ESP_BOARD_SUBTYPE_ENTRY_IMPLEMENT is the public registration API. Using it
 * here — in setup_device.c, which is compiled as part of gen_bmgr_codes
 * (linked with --whole-archive) — places the entries in the final binary
 * without touching any managed_components file.
 */
int dev_power_ctrl_sub_gpio_init(void *cfg, int cfg_size, void **device_handle);
int dev_power_ctrl_sub_gpio_deinit(void *device_handle);
ESP_BOARD_SUBTYPE_ENTRY_IMPLEMENT(power_ctrl, gpio,
                                  dev_power_ctrl_sub_gpio_init,
                                  dev_power_ctrl_sub_gpio_deinit);

int dev_fs_fat_sub_sdmmc_init(void *cfg, int cfg_size, void **device_handle);
int dev_fs_fat_sub_sdmmc_deinit(void *device_handle);
ESP_BOARD_SUBTYPE_ENTRY_IMPLEMENT(fs_fat, sdmmc,
                                  dev_fs_fat_sub_sdmmc_init,
                                  dev_fs_fat_sub_sdmmc_deinit);

int dev_lcd_touch_sub_i2c_init(void *cfg, int cfg_size, void **device_handle);
int dev_lcd_touch_sub_i2c_deinit(void *device_handle);
ESP_BOARD_SUBTYPE_ENTRY_IMPLEMENT(lcd_touch, i2c,
                                  dev_lcd_touch_sub_i2c_init,
                                  dev_lcd_touch_sub_i2c_deinit);

int dev_led_strip_sub_rmt_init(void *cfg, int cfg_size, void **device_handle);
int dev_led_strip_sub_rmt_deinit(void *device_handle);
ESP_BOARD_SUBTYPE_ENTRY_IMPLEMENT(led_strip, rmt,
                                  dev_led_strip_sub_rmt_init,
                                  dev_led_strip_sub_rmt_deinit);
