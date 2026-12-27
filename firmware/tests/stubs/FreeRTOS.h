/* Bản giả FreeRTOS cho test chạy zdt_can.c trên máy tính (tests/test_can_bus_sim.c). Một luồng, thời gian mô phỏng. */
#ifndef STUB_FREERTOS_H
#define STUB_FREERTOS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint32_t TickType_t;
typedef long     BaseType_t;
typedef unsigned long UBaseType_t;
typedef void    *TaskHandle_t;
typedef struct StubQueue *QueueHandle_t;
typedef QueueHandle_t SemaphoreHandle_t;
#define pdTRUE  1
#define pdFALSE 0
#define pdPASS  1
#define portMAX_DELAY 0xFFFFFFFFu
#define portTICK_PERIOD_MS 1u
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#define tskIDLE_PRIORITY 0
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL()  ((void)0)
#define portYIELD_FROM_ISR(x) ((void)(x))
void stub_assert(int ok, const char *what);
#define configASSERT(x) stub_assert((x) ? 1 : 0, #x)
TickType_t  xTaskGetTickCount(void);
#define xTaskGetTickCountFromISR xTaskGetTickCount
uint32_t    ulTaskNotifyTake(BaseType_t clear, TickType_t ticks);
void        vTaskDelay(TickType_t t);
BaseType_t  xTaskNotifyGive(TaskHandle_t t);
void        vTaskNotifyGiveFromISR(TaskHandle_t t, BaseType_t *w);
BaseType_t  xTaskCreate(void (*fn)(void *), const char *n, unsigned stack, void *arg, unsigned prio, TaskHandle_t *h);
QueueHandle_t xQueueCreate(UBaseType_t len, size_t item);
BaseType_t  xQueueSend(QueueHandle_t q, const void *it, TickType_t w);
BaseType_t  xQueueSendFromISR(QueueHandle_t q, const void *it, BaseType_t *w);
BaseType_t  xQueueReceive(QueueHandle_t q, void *it, TickType_t w);
BaseType_t  xQueuePeek(QueueHandle_t q, void *it, TickType_t w);
UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q);
SemaphoreHandle_t xSemaphoreCreateBinary(void);
SemaphoreHandle_t xSemaphoreCreateMutex(void);
BaseType_t  xSemaphoreGive(SemaphoreHandle_t s);
void        vTaskDelayUntil(TickType_t *last, TickType_t period);
#define configTICK_RATE_HZ 1000
BaseType_t  xSemaphoreTake(SemaphoreHandle_t s, TickType_t w);
BaseType_t  xSemaphoreGiveFromISR(SemaphoreHandle_t s, BaseType_t *w);
#endif
