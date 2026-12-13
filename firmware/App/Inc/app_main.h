/**
 * @file    app_main.h
 * @brief   Điểm vào ứng dụng.
 *
 *  Trong app_freertos.c (do CubeMX sinh):
 *    - USER CODE BEGIN RTOS_THREADS    : gọi App_Init();
 *    - USER CODE BEGIN StartDefaultTask: gọi App_DefaultTaskLoop();  (không trả về)
 */
#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>

#define APP_MAX_TASKS   12

/* Lỗi nghiêm trọng: ghi lại rồi reset (xem app_main.c). Gọi từ các vùng USER CODE của CubeMX. */
enum { APP_FAULT_NONE = 0, APP_FAULT_HARD = 1, APP_FAULT_STACK = 2, APP_FAULT_MALLOC = 3,
       APP_FAULT_ASSERT = 4, APP_FAULT_ERROR = 5 };
void App_OnHardFault(uint32_t exc_lr);
void App_OnStackOverflow(const char *task_name);
void App_OnMallocFailed(void);
void App_OnAssert(const char *file, int line);
void App_OnErrorHandler(void);

typedef struct {
    const char  *name;
    UBaseType_t  stack_free_words;  /* số word stack chưa từng dùng (high-water mark) */
} AppTaskInfo;

/* Số liệu theo dõi - thêm vào Live Watch khi debug */
extern volatile AppTaskInfo g_app_tasks[APP_MAX_TASKS];
extern volatile uint32_t    g_app_task_count;
extern volatile size_t      g_app_heap_min_free;   /* byte heap trống nhỏ nhất từng ghi nhận */

void App_Init(void);              /* tạo mọi task của firmware, gọi trước osKernelStart() */

/* Nhịp sống của các task được watchdog theo dõi: mỗi vòng lặp gọi App_Heartbeat một lần */
typedef enum { APP_HB_SERVO = 0, APP_HB_POLL, APP_HB_TLM, APP_HB_HOME, APP_HB_TRAJ, APP_HB_COUNT } AppHb;
void    App_Heartbeat(AppHb id);

/* Chẩn đoán (lệnh GET_DIAG / GET_TASKS) */
uint8_t App_ResetCause(void);     /* 1 nguồn/BOR, 2 chân NRST, 3 phần mềm, 4 IWDG, 5 WWDG, 6 low-power, 0 ? */
uint8_t App_BuildDiag(uint8_t *out);                 /* trả về số byte */
uint8_t App_BuildTaskNames(uint8_t *out, uint8_t max);
void App_DefaultTaskLoop(void);
void App_RequestBootloader(void);   /* gọi từ task: lát sau chip nhảy vào bootloader ROM (USART1) */   /* thân của defaultTask: nháy LED + cập nhật số liệu stack/heap */
void App_TrackTask(TaskHandle_t h);
bool App_PcWatchdogTripped(void);

#endif
