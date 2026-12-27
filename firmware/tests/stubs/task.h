#ifndef STUB_TASK_H
#define STUB_TASK_H
#include "FreeRTOS.h"
/* v0.33: chỉ cpu_load.c dùng (tests/test_cpu_load.c định nghĩa) */
typedef enum { eRunning = 0, eReady } eTaskState;
typedef struct { UBaseType_t xTaskNumber; } TaskStatus_t;
void         vTaskGetInfo(TaskHandle_t h, TaskStatus_t *s, BaseType_t stack, eTaskState st);
TaskHandle_t xTaskGetIdleTaskHandle(void);
#endif
