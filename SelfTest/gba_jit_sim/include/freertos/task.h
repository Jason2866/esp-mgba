// No second core: creating a task fails, and the core draws by itself.
#pragma once
#include "FreeRTOS.h"
#define xTaskCreatePinnedToCore(fn, name, stack, arg, prio, handle, core) (*(handle) = 0, (void)(fn), 0)
#define xTaskNotifyGive(task) ((void)(task))
#define ulTaskNotifyTake(clear, ticks) ((uint32_t)0)
#define xTaskGetCurrentTaskHandle() ((TaskHandle_t)0)
#define vTaskDelay(ticks) ((void)(ticks))
#define taskYIELD() ((void)0)
