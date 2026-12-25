#pragma once
#include <stdio.h>
#define ESP_LOGE(tag, format, ...) printf("%s: " format "\n", tag, ##__VA_ARGS__)
#define ESP_LOGW ESP_LOGE
#define ESP_LOGI(tag, format, ...) ((void)tag)
#define ESP_LOGD ESP_LOGI
