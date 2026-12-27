/**
 * @file    app_main.c
 * @brief   Tạo các task, task đọc trạng thái định kỳ, task telemetry,
 *          thân của defaultTask, và phân phối callback UART của HAL.
 *
 *  Sơ đồ task (ưu tiên cao -> thấp):
 *    canRx  (+5) : ghép gói phản hồi CAN, cập nhật trạng thái motor
 *    canTx  (+4) : chia gói & gửi lệnh CAN theo thứ tự
 *    pcRx   (+3) : nhận khung từ máy tính, gọi lớp robot
 *    servo  (+3) : gửi lệnh / đọc vị trí servo bus
 *    pcTx   (+2) : gửi mọi gói về máy tính
 *    poll   (+1) : đọc vị trí + cờ, rải đều từng khớp; nhường lịch sau lô khi quỹ đạo chạy
 *    tlm    (+1) : gửi telemetry, watchdog liên lạc PC
 *    home   (+2) : quét nút Start, chạy chuỗi homing J1..J6 + bù lệch
 *    traj   (+4) : phát quỹ đạo có bộ đệm đúng nhịp dt (TRAJ_*)
 *    defaultTask (CubeMX, osPriorityLow): theo dõi stack/heap, watchdog IWDG (cho ăn khi mọi task còn sống)
 */
#include "app_main.h"
#include <string.h>
#include "app_config.h"
#include "zdt_can.h"
#include "zl_servo.h"
#include "pc_link.h"
#include "robot.h"
#include "home_seq.h"
#include "motion.h"
#include "monitor.h"
#include "traj.h"
#include "main.h"
#include "app_time.h"
#include "cpu_load.h"

#define TASK_PRIO_POLL  (tskIDLE_PRIORITY + 1)
#define TASK_PRIO_TLM   (tskIDLE_PRIORITY + 1)

/* OpenOCD cần biến này để hiển thị danh sách task FreeRTOS khi debug */
__attribute__((used)) const volatile int uxTopUsedPriority = configMAX_PRIORITIES - 1;

volatile AppTaskInfo g_app_tasks[APP_MAX_TASKS];
volatile uint32_t    g_app_task_count;
volatile size_t      g_app_heap_min_free;

static TaskHandle_t  s_task_handles[APP_MAX_TASKS];
static volatile bool s_pc_wd_tripped;

/* ---- watchdog + chẩn đoán ---- */
#define BOOT_MAGIC   0xB007B007u                     /* TAMP->BKP0R: vào bootloader sau khi reset */
static volatile TickType_t s_hb[APP_HB_COUNT];        /* lần cuối mỗi task báo còn sống */
static uint8_t       s_reset_cause;

/* ---- Ghi lại lỗi nghiêm trọng trước khi reset (TAMP->BKP2R..BKP6R giữ được qua reset mềm) ----
 * BKP2R = FAULT_MAGIC | loại; BKP3R = PC (assert: số dòng); BKP4R = SCB->CFSR; BKP5R = LR;
 * BKP6R = 4 ký tự đầu tên task (tràn stack / HardFault trong task) hoặc tên file (assert). */
#define FAULT_MAGIC  0xFA170000u
typedef struct { uint8_t type; uint32_t pc, cfsr, lr; char name[4]; } FaultRec;
static FaultRec s_fault;                                 /* lỗi trước lần reset này (type 0 = không có) */
static uint8_t       s_hb_fail_last;                  /* task treo trước lần reset do IWDG (bit = AppHb) */
static volatile bool s_wdg_on;

void App_Heartbeat(AppHb id) { if (id < APP_HB_COUNT) s_hb[id] = xTaskGetTickCount(); }
uint8_t App_ResetCause(void) { return s_reset_cause; }

void App_TrackTask(TaskHandle_t h)
{
    if (h && g_app_task_count < APP_MAX_TASKS) {
        s_task_handles[g_app_task_count] = h;
        g_app_tasks[g_app_task_count].name = pcTaskGetName(h);
        g_app_task_count++;
    }
}

static uint8_t *dw32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); return p + 4; }

bool App_PcWatchdogTripped(void) { return s_pc_wd_tripped; }

/* ------------------------------ task poll ------------------------------- */
/* Đọc trạng thái RẢI ĐỀU: mỗi nhịp chỉ đọc 1 khớp (period / 6), thay vì dồn
 * 12 lệnh đọc vào cùng một lúc. Lệnh đọc đi vào hàng đợi ưu tiên THẤP nên
 * không bao giờ chặn lệnh điều khiển.
 * Trong phiên quỹ đạo: lúc có lô lệnh thì việc đọc do lịch sau lô đảm nhận (Zdt_PostBatchActive), PollTask chỉ đọc khi đang nạp
 * hoặc hụt điểm. */
static void PollTask(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(ZDT_BOOT_DELAY_MS));

    /* v0.29: KHÔNG gửi lệnh chuyển động nào lúc khởi động. MCU có thể khởi động lại (watchdog, lỗi, nạp firmware) khi robot
     * đang kẹp vật ở tư thế bất kỳ; trước đây gripper bị đưa về 1800 us và J7 về 0 ngay lúc này. J7 về 0 nay là bước đầu
     * của homing (home_seq.c). */

    /* Đọc phiên bản firmware driver (F1/FC cần >= V2.0.0) */
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        Zdt_ReadReq(g_joint_cfg[j].addr, 0x1F);
        Zdt_ReadReq(g_joint_cfg[j].addr, 0x1A);         /* chiều dương motor (MotDir) */
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    TickType_t last  = xTaskGetTickCount();
    uint8_t    joint = 0;
    uint32_t   round = 0;

    for (;;) {
        /* v0.26.1: trong phiên quỹ đạo, PollTask chỉ đọc khi KHÔNG có lô lệnh (đang nạp, hụt điểm): bus rảnh, đọc dày */
        bool     in_traj = Traj_Active();
        uint32_t period  = in_traj ? ZDT_POLL_PERIOD_ONLINE_MS : ZDT_POLL_PERIOD_MS;
        bool     read_flags = !in_traj || (round % ZDT_POLL_FLAGS_DIV_TRAJ) == 0;

        Motion_Service();                              /* v0.29: driver mất nguồn -> bỏ homing, dừng robot */
        Mon_Service();                                 /* v0.30: sai số bám + hộp đen (chỉ đo và ghi) */
        Zdt_AutoOffService();                          /* không cho driver tự gửi vị trí (va chạm CAN) */
        uint8_t addr = g_joint_cfg[joint].addr;
        /* v0.26: khi quỹ đạo chạy, việc đọc do lịch sau lô đảm nhận (đúng pha, không chen giữa các lô) */
        if (!Zdt_PostBatchActive()) {
            if (!Zdt_AutoPosAlive(addr)) Zdt_PollReq(addr, 0x36);   /* vị trí thực (khi driver không tự gửi) */
            if (read_flags) Zdt_PollReq(addr, 0x3C);  /* cờ home + cờ motor */
            if (!Zdt_State(addr)->drv_flags_valid) Zdt_PollReq(addr, 0x1A);   /* chưa biết chiều: đọc lại */
            /* v0.27: vừa gửi 9A: đọc cờ dày (mỗi bước ~8 ms) cho tới khi thấy "đang home", để không bỏ sót lần home rất ngắn */
            for (uint8_t j = 0; j < NUM_STEPPERS; j++)
                if (Zdt_HomeWaitBusy(g_joint_cfg[j].addr)) Zdt_PollReq(g_joint_cfg[j].addr, 0x3C);
            /* v0.27: đọc cấu hình driver (Response, cửa sổ tới đích) để chẩn đoán. Chỉ khi robot rảnh, mỗi lần 1 driver:
             * chưa có thì hỏi lại sau ~1.5 s, có rồi thì làm mới sau ~12 s (người dùng có thể vừa đổi trên menu). */
            if (joint == 0 && !in_traj && !HomeSeq_IsRunning() && round % ZDT_CFG_READ_DIV == 0) {
                uint32_t k = round / ZDT_CFG_READ_DIV;            /* +1 mỗi 250 ms */
                uint8_t  a = g_joint_cfg[k % NUM_STEPPERS].addr;
                if (!Zdt_State(a)->cfg_valid || (k / NUM_STEPPERS) % 8u == 0) Zdt_PollReq(a, 0x42);
            }
        }

        if (++joint >= NUM_STEPPERS) { joint = 0; round++; }
        App_Heartbeat(APP_HB_POLL);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(period / NUM_STEPPERS));
    }
}

/* ------------------------------ task telemetry -------------------------- */
static void TelemetryTask(void *arg)
{
    (void)arg;
    uint8_t buf[ROBOT_STATE_MAX];
    TickType_t next = xTaskGetTickCount();

    for (;;) {
        App_Heartbeat(APP_HB_TLM);
        uint16_t period = PcLink_TelemetryPeriod();
        TickType_t now = xTaskGetTickCount();
        if (period != 0 && (int32_t)(now - next) >= 0) {
            uint8_t n = Robot_BuildState(buf);
            PcLink_PostTelemetry(buf, n);              /* v0.24: SEQ = bộ đếm, PC đếm được gói mất */
            next += pdMS_TO_TICKS(period);
            if ((int32_t)(now - next) > 0) next = now + pdMS_TO_TICKS(period);   /* bị trễ: không gửi dồn */
        } else if (period == 0) {
            next = now;
        }
        /* ngủ tới lần gửi kế tiếp, tối đa 100 ms (để còn báo nhịp sống cho watchdog) */
        TickType_t dly = (period != 0 && (int32_t)(next - now) > 0) ? (next - now) : pdMS_TO_TICKS(100);
        if (dly > pdMS_TO_TICKS(100)) dly = pdMS_TO_TICKS(100);
        vTaskDelay(dly);

#if PC_WATCHDOG_MS > 0
        /* Mất liên lạc với máy tính -> dừng mọi khớp (một lần mỗi lần mất) */
        TickType_t last_rx = PcLink_LastRxTick();
        bool lost = (last_rx != 0) &&
                    (xTaskGetTickCount() - last_rx) > pdMS_TO_TICKS(PC_WATCHDOG_MS);
        if (lost && !s_pc_wd_tripped) Robot_Stop(0xFF);
        s_pc_wd_tripped = lost;
#endif
    }
}

/* ------------------------------ khởi tạo -------------------------------- */
static void jump_to_bootloader(void);
static void backup_access(void);

void App_Init(void)
{
    /* Đọc thử để biến được tham chiếu: nếu không, linker (--gc-sections) bỏ mất biến dù có
     * __attribute__((used)), và OpenOCD báo "uxTopUsedPriority is not defined" (mất danh sách task). */
    (void)uxTopUsedPriority;

    /* Nguyên nhân reset lần này (đọc rồi xoá cờ) + cờ "vào bootloader" để lại trước khi reset */
    uint32_t csr = RCC->CSR;
    s_reset_cause = (csr & RCC_CSR_IWDGRSTF) ? 4 : (csr & RCC_CSR_WWDGRSTF) ? 5 :
                    (csr & RCC_CSR_LPWRRSTF) ? 6 : (csr & RCC_CSR_SFTRSTF)  ? 3 :
                    (csr & RCC_CSR_BORRSTF)  ? 1 : (csr & RCC_CSR_PINRSTF)  ? 2 : 0;
    RCC->CSR |= RCC_CSR_RMVF;
    backup_access();
    s_hb_fail_last = (uint8_t)(TAMP->BKP1R & 0xFFu);       /* task bị treo trước lần reset do IWDG */
    if (s_reset_cause != 4) TAMP->BKP1R = 0;
    if ((TAMP->BKP2R & 0xFFFF0000u) == FAULT_MAGIC) {      /* lần chạy trước kết thúc bằng lỗi */
        s_fault.type = (uint8_t)(TAMP->BKP2R & 0xFFu);
        s_fault.pc   = TAMP->BKP3R;
        s_fault.cfsr = TAMP->BKP4R;
        s_fault.lr   = TAMP->BKP5R;
        uint32_t nm  = TAMP->BKP6R;
        memcpy(s_fault.name, &nm, 4);
        TAMP->BKP2R = 0;
    }
    if (TAMP->BKP0R == BOOT_MAGIC) {                       /* PC yêu cầu nạp qua UART trước khi reset */
        TAMP->BKP0R = 0;
        jump_to_bootloader();                              /* chưa có task nào chạy, IWDG chưa bật */
    }

    AppTime_Init();         /* v0.24: DWT->CYCCNT để đo nhịp / độ trễ */
    Cpu_Init();
    Robot_Init();           /* tạo mutex trước khi task nào chạy */
    Zdt_Init();
    Servo_Init();
    PcLink_Init();          /* sau Zdt/Servo vì đăng ký hook */
    HomeSeq_Init();

    TaskHandle_t h;
    configASSERT(xTaskCreate(PollTask, "poll", 384, NULL, TASK_PRIO_POLL, &h) == pdPASS);
    App_TrackTask(h);
    configASSERT(xTaskCreate(TelemetryTask, "tlm", 256, NULL, TASK_PRIO_TLM, &h) == pdPASS);
    App_TrackTask(h);
    Traj_Init();
}

/* ===================== Nhảy vào bootloader ROM (nạp qua UART) =====================
 * Thay cho việc gạt BOOT0: máy tính gửi PC_CMD_BOOTLOADER, chip trả OK, dừng motor rồi nhảy vào
 * bootloader có sẵn trong ROM (0x1FFF0000). Bootloader nhận lệnh trên USART1 (PA9/PA10), 8E1,
 * tự dò baud (tools/flash_uart.py dùng 115200). Nạp xong lệnh "Go" chạy lại firmware mới. */
#define SYSMEM_BASE   0x1FFF0000UL

static volatile bool s_boot_req;
static TaskHandle_t  s_default_task;
static volatile uint32_t s_boot_sp, s_boot_entry;

void App_RequestBootloader(void)
{
    s_boot_req = true;
    if (s_default_task) xTaskNotifyGive(s_default_task);
}

/* Cho phép ghi thanh ghi dự phòng (TAMP->BKPxR giữ được qua reset phần mềm / IWDG) */
static void backup_access(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN;
    (void)RCC->APB1ENR1;
    PWR->CR1 |= PWR_CR1_DBP;
}

/* Gọi từ App_Init khi thấy BOOT_MAGIC (sau reset): đi thẳng vào bootloader ROM.
 * Không nhảy trực tiếp từ task vì IWDG đã chạy thì không tắt được - bootloader sẽ bị reset giữa chừng. */
static void jump_to_bootloader(void)
{
    vTaskSuspendAll();
    __disable_irq();

    HAL_RCC_DeInit();                               /* về HSI 16 MHz, tắt PLL/HSE (giống lúc reset) */
    SysTick->CTRL = 0; SysTick->LOAD = 0; SysTick->VAL = 0;

    /* reset ngoại vi (UART, FDCAN, TIM6, DMA...) về trạng thái sau reset; không đụng GPIO / flash */
    __HAL_RCC_APB1_FORCE_RESET();  __HAL_RCC_APB1_RELEASE_RESET();
    WRITE_REG(RCC->APB1RSTR2, 0xFFFFFFFFU); WRITE_REG(RCC->APB1RSTR2, 0);
    __HAL_RCC_APB2_FORCE_RESET();  __HAL_RCC_APB2_RELEASE_RESET();
    __HAL_RCC_DMA1_FORCE_RESET();  __HAL_RCC_DMA1_RELEASE_RESET();
    __HAL_RCC_DMA2_FORCE_RESET();  __HAL_RCC_DMA2_RELEASE_RESET();
    __HAL_RCC_DMAMUX1_FORCE_RESET(); __HAL_RCC_DMAMUX1_RELEASE_RESET();

    for (uint32_t i = 0; i < 8; i++) {              /* tắt và xoá mọi ngắt đang chờ */
        NVIC->ICER[i] = 0xFFFFFFFFu;
        NVIC->ICPR[i] = 0xFFFFFFFFu;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;

    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();         /* 0x00000000 -> bộ nhớ hệ thống */

    s_boot_sp    = *(volatile uint32_t *)(SYSMEM_BASE);
    s_boot_entry = *(volatile uint32_t *)(SYSMEM_BASE + 4u);

    __set_CONTROL(0);                               /* task đang dùng PSP -> về MSP, chế độ đặc quyền */
    __ISB();
    __set_MSP(s_boot_sp);
    __enable_irq();
    ((void (*)(void))s_boot_entry)();
    for (;;) { }
}

void App_DefaultTaskLoop(void)
{
    App_TrackTask(xTaskGetCurrentTaskHandle());
    s_default_task = xTaskGetCurrentTaskHandle();
    TickType_t boot   = xTaskGetTickCount();
    TickType_t led_t  = boot;
    bool       failed_logged = false;
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        if (s_boot_req) {
            vTaskDelay(pdMS_TO_TICKS(150));         /* chờ gói trả lời + lệnh dừng CAN gửi xong */
            TAMP->BKP0R = BOOT_MAGIC;               /* sau reset, App_Init sẽ nhảy vào bootloader */
            NVIC_SystemReset();
        }

#if APP_WATCHDOG_ENABLE
        /* Bật IWDG sau khi mọi task đã chạy ổn định: LSI 32 kHz / 64 = 500 Hz, 1000 -> ~2 s */
        if (!s_wdg_on && (now - boot) > pdMS_TO_TICKS(APP_WATCHDOG_START_MS)) {
            DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;   /* dừng chương trình để debug: IWDG đứng theo */
            IWDG->KR  = 0xCCCCu;                    /* bật */
            IWDG->KR  = 0x5555u;                    /* mở khoá PR/RLR */
            IWDG->PR  = 4u;                         /* /64 */
            IWDG->RLR = 999u;
            for (uint32_t i = 0; i < 100000u && IWDG->SR != 0u; i++) { }
            IWDG->KR  = 0xAAAAu;
            s_wdg_on = true;
        }
        if (s_wdg_on) {
            uint8_t dead = 0;
            for (uint32_t i = 0; i < APP_HB_COUNT; i++)
                if ((now - s_hb[i]) > pdMS_TO_TICKS(APP_HB_TIMEOUT_MS)) dead |= (uint8_t)(1u << i);
            if (dead == 0) {
                IWDG->KR = 0xAAAAu;                 /* mọi task còn sống: cho ăn */
            } else if (!failed_logged) {
                TAMP->BKP1R = dead;                 /* ghi lại task bị treo, IWDG sẽ reset trong ~2 s */
                failed_logged = true;
            }
        }
#endif

#ifdef LED_Pin
        if ((now - led_t) >= pdMS_TO_TICKS(APP_LED_PERIOD_MS)) {
            led_t = now;
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        }
#else
        (void)led_t;
#endif
        for (uint32_t i = 0; i < g_app_task_count; i++)
            g_app_tasks[i].stack_free_words = uxTaskGetStackHighWaterMark(s_task_handles[i]);
        g_app_heap_min_free = xPortGetMinimumEverFreeHeapSize();
        Cpu_Service(s_task_handles, g_app_task_count);
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));   /* 10 lần/s; thức dậy ngay khi có yêu cầu */
    }
}

/* =================== Chẩn đoán (GET_DIAG / GET_TASKS) ================= */

uint8_t App_BuildDiag(uint8_t *out)
{
    uint8_t *p = out;
    TrajStatus ts;
    Traj_GetStatus(&ts);
    p = dw32(p, (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
    *p++ = s_reset_cause;
    *p++ = s_wdg_on ? 1 : 0;
    *p++ = s_hb_fail_last;
    *p++ = (uint8_t)g_app_task_count;
    p = dw32(p, (uint32_t)g_app_heap_min_free);
    p = dw32(p, Zdt_BusOffCount());
    p = dw32(p, Zdt_TxDropCount());
    p = dw32(p, PcLink_CrcErrors());
    p = dw32(p, PcLink_FramesOk());
    p = dw32(p, Servo_TimeoutCount());
    p = dw32(p, Servo_TrimCount());
    p = dw32(p, ts.underruns);
    p = dw32(p, ts.late_ticks);
    p = dw32(p, Robot_TrajTxFailCount());
    for (uint32_t i = 0; i < g_app_task_count; i++) {
        uint32_t w = g_app_tasks[i].stack_free_words;
        *p++ = (uint8_t)w; *p++ = (uint8_t)(w >> 8);
    }
    /* v0.18: lỗi nghiêm trọng trước lần reset này (17 byte) */
    *p++ = s_fault.type;
    p = dw32(p, s_fault.pc);
    p = dw32(p, s_fault.cfsr);
    p = dw32(p, s_fault.lr);
    memcpy(p, s_fault.name, 4); p += 4;
    return (uint8_t)(p - out);
}

uint8_t App_BuildTaskNames(uint8_t *out, uint8_t max)
{
    uint8_t n = 0;
    for (uint32_t i = 0; i < g_app_task_count; i++) {
        const char *s = g_app_tasks[i].name;
        if (i && n < max) out[n++] = ',';
        while (s && *s && n < max) out[n++] = (uint8_t)*s++;
    }
    return n;
}

/* =================== Callback HAL dùng chung cho mọi UART ================= */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == PcLink_Huart())      PcLink_UartRxEvent(Size);
    else if (huart == Servo_Huart())  Servo_UartRxEvent(Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == PcLink_Huart())      PcLink_UartTxCplt();
    else if (huart == Servo_Huart())  Servo_UartTxCplt();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == PcLink_Huart())      PcLink_UartError();
    else if (huart == Servo_Huart())  Servo_UartError();
}

/* =================== Lỗi nghiêm trọng: ghi lại rồi reset ngay =======================
 * Trước đây: HardFault / configASSERT lặp vô hạn (IWDG reset sau ~2 s, không biết lỗi ở đâu),
 * tràn stack thì hook rỗng (chạy tiếp với bộ nhớ hỏng). Giờ: ghi PC, CFSR, LR, tên task vào thanh ghi
 * dự phòng, reset ngay (driver ZDT tự giữ vị trí cuối; servo giữ lực). Lần khởi động sau,
 * `pc_tool.py COMx diag` in ra lỗi; tra PC bằng: arm-none-eabi-addr2line -e Control_My_Robot.elf <PC>.
 * Đang debug (có ST-Link gắn): dừng tại BKPT thay vì reset để xem ngay trong debugger. */
static void fault_store_reset(uint8_t type, uint32_t pc, uint32_t lr, const char *name)
{
    __disable_irq();
    backup_access();
    uint32_t nm = 0;
    if (name) for (int i = 0; i < 4 && name[i]; i++) nm |= (uint32_t)(uint8_t)name[i] << (8 * i);
    TAMP->BKP3R = pc;
    TAMP->BKP4R = SCB->CFSR;
    TAMP->BKP5R = lr;
    TAMP->BKP6R = nm;
    TAMP->BKP2R = FAULT_MAGIC | type;
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) __BKPT(0);
    NVIC_SystemReset();
}

void App_OnHardFault(uint32_t exc_lr)
{
    uint32_t pc = 0, lr = 0;
    const char *name = "ISR";
    if (exc_lr & 0x4u) {                       /* lỗi trong task (stack PSP): khung ngăn xếp tự động */
        const uint32_t *f = (const uint32_t *)__get_PSP();
        lr = f[5];
        pc = f[6];
        name = pcTaskGetName(NULL);
    }
    fault_store_reset(APP_FAULT_HARD, pc, lr, name);
}

void App_OnStackOverflow(const char *task_name) { fault_store_reset(APP_FAULT_STACK, 0, 0, task_name); }
void App_OnMallocFailed(void)                    { fault_store_reset(APP_FAULT_MALLOC, 0, 0, "heap"); }
void App_OnErrorHandler(void)                    { fault_store_reset(APP_FAULT_ERROR, 0, 0, "HAL"); }

void App_OnAssert(const char *file, int line)
{
    const char *b = file;                      /* tên file, bỏ đường dẫn */
    for (const char *q = file; q && *q; q++) if (*q == '/' || *q == '\\') b = q + 1;
    fault_store_reset(APP_FAULT_ASSERT, (uint32_t)line, 0, b);
}
