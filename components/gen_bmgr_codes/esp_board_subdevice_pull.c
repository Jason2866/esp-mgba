/*
 * Forces the linker to pull sub-device objects out of
 * libespressif__esp_board_manager.a so their .esp_board_entries_desc
 * linker-section descriptors survive into the final binary.
 *
 * Global (non-static) array so the linker sees real undefined references
 * that must be resolved from libespressif__esp_board_manager.a.
 */
#include "esp_err.h"

esp_err_t dev_power_ctrl_sub_gpio_init(void *config, void **handle);
esp_err_t dev_fs_fat_sub_sdmmc_init(void *config, void **handle);
esp_err_t dev_lcd_touch_sub_i2c_init(void *config, void **handle);
esp_err_t dev_led_strip_sub_rmt_init(void *config, void **handle);

void *const esp_board_subdevice_pull[] = {
    (void *)dev_power_ctrl_sub_gpio_init,
    (void *)dev_fs_fat_sub_sdmmc_init,
    (void *)dev_lcd_touch_sub_i2c_init,
    (void *)dev_led_strip_sub_rmt_init,
};
