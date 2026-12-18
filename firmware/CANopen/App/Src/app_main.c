#include "app_main.h"
#include "app_config.h"
#include "co.h"
#include "main.h"
#include "pc_link.h"
#include "zl_servo.h"
#include <string.h>
/* OpenOCD cần biến này để hiển thị danh sách task FreeRTOS khi debug */
__attribute__((used)) const volatile int uxTopUsedPriority = configMAX_PRIORITIES - 1;

volatile AppTaskInfo g_app_tasks[APP_MAX_TASKS];
volatile uint32_t g_app_task_count;
volatile size_t g_app_heap_min_free;

static TaskHandle_t s_task_handles[APP_MAX_TASKS];
static volatile TickType_t s_hb[APP_HB_COUNT]; /* lần cuối mỗi task báo còn sống */
static uint8_t s_reset_cause;

/* ---- Ghi lại lỗi nghiêm trọng trước khi reset (TAMP->BKP2R..BKP6R giữ được qua reset mềm) ----
 * BKP2R = FAULT_MAGIC | loại; BKP3R = PC (assert: số dòng); BKP4R = SCB->CFSR; BKP5R = LR;
 * BKP6R = 4 ký tự đầu tên task (tràn stack / HardFault trong task) hoặc tên file (assert). */
#define FAULT_MAGIC 0xFA170000u
typedef struct
{
    uint8_t type;
    uint32_t pc, cfsr, lr;
    char name[4];
} FaultRec;
static FaultRec s_fault;       /* lỗi trước lần reset này (type 0 = không có) */
static uint8_t s_hb_fail_last; /* task treo trước lần reset do IWDG (bit = AppHb) */
static volatile bool s_wdg_on;

void App_Heartbeat(AppHb id)
{
    if (id < APP_HB_COUNT)
        s_hb[id] = xTaskGetTickCount();
}
uint8_t App_ResetCause(void) { return s_reset_cause; }

void App_TrackTask(TaskHandle_t h)
{
    if (h && g_app_task_count < APP_MAX_TASKS)
    {
        s_task_handles[g_app_task_count] = h;
        g_app_tasks[g_app_task_count].name = pcTaskGetName(h);
        g_app_task_count++;
    }
}
static void backup_access(void);

void App_Init(void)
{
    /* Đọc thử để biến được tham chiếu: nếu không, linker (--gc-sections) bỏ mất biến dù có
     * __attribute__((used)), và OpenOCD báo "uxTopUsedPriority is not defined" (mất danh sách
     * task). */
    (void)uxTopUsedPriority;

    /* Nguyên nhân reset lần này (đọc rồi xoá cờ) + cờ "vào bootloader" để lại trước khi reset */
    uint32_t csr = RCC->CSR;
    s_reset_cause = (csr & RCC_CSR_IWDGRSTF)   ? 4
                    : (csr & RCC_CSR_WWDGRSTF) ? 5
                    : (csr & RCC_CSR_LPWRRSTF) ? 6
                    : (csr & RCC_CSR_SFTRSTF)  ? 3
                    : (csr & RCC_CSR_BORRSTF)  ? 1
                    : (csr & RCC_CSR_PINRSTF)  ? 2
                                               : 0;
    RCC->CSR |= RCC_CSR_RMVF;
    backup_access();
    s_hb_fail_last = (uint8_t)(TAMP->BKP1R & 0xFFu); /* task bị treo trước lần reset do IWDG */
    if (s_reset_cause != 4)
        TAMP->BKP1R = 0;
    if ((TAMP->BKP2R & 0xFFFF0000u) == FAULT_MAGIC)
    { /* lần chạy trước kết thúc bằng lỗi */
        s_fault.type = (uint8_t)(TAMP->BKP2R & 0xFFu);
        s_fault.pc = TAMP->BKP3R;
        s_fault.cfsr = TAMP->BKP4R;
        s_fault.lr = TAMP->BKP5R;
        uint32_t nm = TAMP->BKP6R;
        memcpy(s_fault.name, &nm, 4);
        TAMP->BKP2R = 0;
    }
    Servo_Init();
    PcLink_Init();
    port_init();
}
/* Cho phép ghi thanh ghi dự phòng (TAMP->BKPxR giữ được qua reset phần mềm / IWDG) */
static void backup_access(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN;
    (void)RCC->APB1ENR1;
    PWR->CR1 |= PWR_CR1_DBP;
}

void App_DefaultTaskLoop(void)
{
    App_TrackTask(xTaskGetCurrentTaskHandle());
    TickType_t boot = xTaskGetTickCount();
    TickType_t led_t = boot;
    bool failed_logged = false;
    for (;;)
    {
        TickType_t now = xTaskGetTickCount();

#if APP_WATCHDOG_ENABLE
        /* Bật IWDG sau khi mọi task đã chạy ổn định: LSI 32 kHz / 64 = 500 Hz, 1000 -> ~2 s */
        if (!s_wdg_on && (now - boot) > pdMS_TO_TICKS(APP_WATCHDOG_START_MS))
        {
            DBGMCU->APB1FZR1 |=
                DBGMCU_APB1FZR1_DBG_IWDG_STOP; /* dừng chương trình để debug: IWDG đứng theo */
            IWDG->KR = 0xCCCCu;                /* bật */
            IWDG->KR = 0x5555u;                /* mở khoá PR/RLR */
            IWDG->PR = 4u;                     /* /64 */
            IWDG->RLR = 999u;
            for (uint32_t i = 0; i < 100000u && IWDG->SR != 0u; i++)
            {
            }
            IWDG->KR = 0xAAAAu;
            s_wdg_on = true;
        }
        if (s_wdg_on)
        {
            uint8_t dead = 0;
            for (uint32_t i = 0; i < APP_HB_COUNT; i++)
                if ((now - s_hb[i]) > pdMS_TO_TICKS(APP_HB_TIMEOUT_MS))
                    dead |= (uint8_t)(1u << i);
            if (dead == 0)
            {
                IWDG->KR = 0xAAAAu; /* mọi task còn sống: cho ăn */
            }
            else if (!failed_logged)
            {
                TAMP->BKP1R = dead; /* ghi lại task bị treo, IWDG sẽ reset trong ~2 s */
                failed_logged = true;
            }
        }
#endif

#ifdef LED_Pin
        if ((now - led_t) >= pdMS_TO_TICKS(APP_LED_PERIOD_MS))
        {
            led_t = now;
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        }
#else
        (void)led_t;
#endif
        for (uint32_t i = 0; i < g_app_task_count; i++)
            g_app_tasks[i].stack_free_words = uxTaskGetStackHighWaterMark(s_task_handles[i]);
        g_app_heap_min_free = xPortGetMinimumEverFreeHeapSize();
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)); /* 10 lần/s; thức dậy ngay khi có yêu cầu */
    }
}

/* =================== Chẩn đoán (GET_DIAG / GET_TASKS) ================= */
static uint8_t *dw32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
    return p + 4;
}

uint8_t App_BuildDiag(uint8_t *out)
{
    uint8_t *p = out;
    p = dw32(p, (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
    *p++ = s_reset_cause;
    *p++ = s_wdg_on ? 1 : 0;
    *p++ = s_hb_fail_last;
    *p++ = (uint8_t)g_app_task_count;
    p = dw32(p, (uint32_t)g_app_heap_min_free);
    p = dw32(p, PcLink_CrcErrors());
    p = dw32(p, PcLink_FramesOk());
    p = dw32(p, Servo_TimeoutCount());
    p = dw32(p, Servo_TrimCount());
    for (uint32_t i = 0; i < g_app_task_count; i++)
    {
        uint32_t w = g_app_tasks[i].stack_free_words;
        *p++ = (uint8_t)w;
        *p++ = (uint8_t)(w >> 8);
    }
    /* v0.18: lỗi nghiêm trọng trước lần reset này (17 byte) */
    *p++ = s_fault.type;
    p = dw32(p, s_fault.pc);
    p = dw32(p, s_fault.cfsr);
    p = dw32(p, s_fault.lr);
    memcpy(p, s_fault.name, 4);
    p += 4;
    return (uint8_t)(p - out);
}

uint8_t App_BuildTaskNames(uint8_t *out, uint8_t max)
{
    uint8_t n = 0;
    for (uint32_t i = 0; i < g_app_task_count; i++)
    {
        const char *s = g_app_tasks[i].name;
        if (i && n < max)
            out[n++] = ',';
        while (s && *s && n < max)
            out[n++] = (uint8_t)*s++;
    }
    return n;
}

/* =================== Callback HAL dùng chung cho mọi UART ================= */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == PcLink_Huart())
        PcLink_UartRxEvent(Size);
    else if (huart == Servo_Huart())
        Servo_UartRxEvent(Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == PcLink_Huart())
        PcLink_UartTxCplt();
    else if (huart == Servo_Huart())
        Servo_UartTxCplt();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == PcLink_Huart())
        PcLink_UartError();
    else if (huart == Servo_Huart())
        Servo_UartError();
}

static void fault_store_reset(uint8_t type, uint32_t pc, uint32_t lr, const char *name)
{
    __disable_irq();
    backup_access();
    uint32_t nm = 0;
    if (name)
        for (int i = 0; i < 4 && name[i]; i++)
            nm |= (uint32_t)(uint8_t)name[i] << (8 * i);
    TAMP->BKP3R = pc;
    TAMP->BKP4R = SCB->CFSR;
    TAMP->BKP5R = lr;
    TAMP->BKP6R = nm;
    TAMP->BKP2R = FAULT_MAGIC | type;
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)
        __BKPT(0);
    NVIC_SystemReset();
}

void App_OnHardFault(uint32_t exc_lr)
{
    uint32_t pc = 0, lr = 0;
    const char *name = "ISR";
    if (exc_lr & 0x4u)
    { /* lỗi trong task (stack PSP): khung ngăn xếp tự động */
        const uint32_t *f = (const uint32_t *)__get_PSP();
        lr = f[5];
        pc = f[6];
        name = pcTaskGetName(NULL);
    }
    fault_store_reset(APP_FAULT_HARD, pc, lr, name);
}

void App_OnStackOverflow(const char *task_name)
{
    fault_store_reset(APP_FAULT_STACK, 0, 0, task_name);
}
void App_OnMallocFailed(void) { fault_store_reset(APP_FAULT_MALLOC, 0, 0, "heap"); }
void App_OnErrorHandler(void) { fault_store_reset(APP_FAULT_ERROR, 0, 0, "HAL"); }

void App_OnAssert(const char *file, int line)
{
    const char *b = file; /* tên file, bỏ đường dẫn */
    for (const char *q = file; q && *q; q++)
        if (*q == '/' || *q == '\\')
            b = q + 1;
    fault_store_reset(APP_FAULT_ASSERT, (uint32_t)line, 0, b);
}
