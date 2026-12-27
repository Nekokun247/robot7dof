/**
 * @file    cpu_load.c
 * @brief   v0.33: đo tải CPU (xem cpu_load.h). Chạy được trên máy tính với FreeRTOS giả: tests/test_cpu_load.c.
 */
#include "cpu_load.h"
#include "main.h"
#include "app_time.h"
#include "traj.h"

static uint8_t *dw32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); return p + 4; }

static CpuLoad  s_cpu;
static uint64_t s_cpu_base[CPU_SLOTS];                   /* mốc đầu cửa sổ đo toàn bộ (clear = 1 dời mốc) */
static uint64_t s_cpu_run[CPU_N_SCOPE - 1][CPU_SLOTS];   /* cộng dồn riêng cho các đoạn ~100 ms nằm trọn trong một loại phiên */
static uint8_t  s_idle_slot, s_task_slot[CPU_TASK_SLOTS];  /* ngăn của task idle (= CPU rảnh), của các task theo thứ tự GET_TASKS */
static uint32_t s_n_task;
static uint16_t s_cpu_peak[CPU_N_SCOPE];                 /* tải lớn nhất trong một đoạn ~100 ms, 0.01 % */

void Cpu_Init(void) { s_cpu.last = AppTime_Cyc(); }

static uint32_t cpu_to(uint32_t slot)
{
    uint32_t m = __get_PRIMASK();
    __disable_irq();                                     /* ~20 lệnh: ngắt nào cũng có thể gọi tới đây */
    uint32_t old = cpu_switch(&s_cpu, AppTime_Cyc(), slot);
    __set_PRIMASK(m);
    return old;
}
void     Cpu_TaskIn(uint32_t tcb_no) { (void)cpu_to(cpu_task_slot(tcb_no)); }
uint32_t Cpu_IsrEnter(uint32_t isr)  { return cpu_to(CPU_TASK_SLOTS + isr); }
void     Cpu_IsrExit(uint32_t old)   { (void)cpu_to(old); }

static void cpu_snapshot(CpuLoad *o)
{
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    (void)cpu_switch(&s_cpu, AppTime_Cyc(), s_cpu.cur);  /* chốt phần đang chạy dở */
    *o = s_cpu;
    __set_PRIMASK(m);
}

/* Robot đang làm gì: 0 = không có phiên, CPU_TRAJ = quỹ đạo nạp trước, CPU_ONLINE = điểm đặt trực tuyến (nhịp 10 ms) */
static uint8_t cpu_scope(void)
{
    if (!Traj_Active()) return 0;
    TrajStatus ts;
    Traj_GetStatus(&ts);
    return (ts.dt_ms <= CPU_ONLINE_DT_MS) ? CPU_ONLINE : CPU_TRAJ;
}

/* defaultTask gọi mỗi ~100 ms. Bridge giữ cổng UART lúc robot làm việc nên không hỏi được tải đúng lúc đó: MCU tự tách sẵn. */
void Cpu_Service(TaskHandle_t const *task, uint32_t n)
{
    if (s_n_task != n || !s_idle_slot) {                 /* ngăn của từng task = số thứ tự tạo; không quét stack, không dò trạng thái */
        TaskStatus_t ti;
        if (n > CPU_TASK_SLOTS) n = CPU_TASK_SLOTS;
        for (uint32_t i = 0; i < n; i++) { vTaskGetInfo(task[i], &ti, pdFALSE, eReady); s_task_slot[i] = (uint8_t)cpu_task_slot((uint32_t)ti.xTaskNumber); }
        vTaskGetInfo(xTaskGetIdleTaskHandle(), &ti, pdFALSE, eReady);
        s_idle_slot = (uint8_t)cpu_task_slot((uint32_t)ti.xTaskNumber);
        s_n_task = n;
    }
    static CpuLoad prev;
    static uint8_t scope0;
    static bool    have;
    CpuLoad c;
    uint8_t scope = cpu_scope();
    cpu_snapshot(&c);
    for (uint32_t i = 0; i < CPU_SLOTS; i++) { uint64_t now = c.acc[i]; c.acc[i] = now - prev.acc[i]; prev.acc[i] = now; }
    if (have) {
        uint16_t busy = (uint16_t)(10000u - cpu_x100(c.acc[s_idle_slot], cpu_total(&c)));
        taskENTER_CRITICAL();                            /* số 64 bit, pcRx đọc và xoá */
        if (busy > s_cpu_peak[CPU_ALL]) s_cpu_peak[CPU_ALL] = busy;
        if (scope != 0 && scope == scope0) {
            for (uint32_t i = 0; i < CPU_SLOTS; i++) s_cpu_run[scope - 1u][i] += c.acc[i];
            if (busy > s_cpu_peak[scope]) s_cpu_peak[scope] = busy;
        }
        taskEXIT_CRITICAL();
    }
    have = true;
    scope0 = scope;
}

uint8_t Cpu_BuildReport(uint8_t *out, uint8_t scope, bool clear)
{
    CpuLoad c;
    cpu_snapshot(&c);
    taskENTER_CRITICAL();
    uint16_t peak = s_cpu_peak[scope];
    for (uint32_t i = 0; i < CPU_SLOTS; i++) {
        uint64_t now = c.acc[i];
        c.acc[i] = (scope == CPU_ALL) ? now - s_cpu_base[i] : s_cpu_run[scope - 1u][i];
        if (clear) { if (scope == CPU_ALL) s_cpu_base[i] = now; else s_cpu_run[scope - 1u][i] = 0; }
    }
    if (clear) s_cpu_peak[scope] = 0;
    taskEXIT_CRITICAL();
    uint64_t tot = cpu_total(&c), rest = tot;
    uint8_t *p = out;
    uint32_t win_ms = (uint32_t)(tot / (AppTime_CycPerUs() * 1000u));
    p = dw32(p, win_ms);
#define W16(x) do { uint16_t w_ = (x); *p++ = (uint8_t)w_; *p++ = (uint8_t)(w_ >> 8); } while (0)
    W16(tot ? (uint16_t)(10000u - cpu_x100(c.acc[s_idle_slot], tot)) : 0u);
    W16(peak);
#ifdef DEBUG
    *p++ = 1;                                            /* build Debug (-Og): chậm hơn Release */
#else
    *p++ = 0;
#endif
    *p++ = CPU_ISR_N;
    for (uint32_t i = 0; i < CPU_ISR_N; i++) { W16(cpu_x100(c.acc[CPU_TASK_SLOTS + i], tot)); rest -= c.acc[CPU_TASK_SLOTS + i]; }
    *p++ = (uint8_t)s_n_task;
    for (uint32_t i = 0; i < s_n_task; i++) { W16(cpu_x100(c.acc[s_task_slot[i]], tot)); rest -= c.acc[s_task_slot[i]]; }
    W16(cpu_x100(rest - c.acc[s_idle_slot], tot));       /* phần không thuộc task nào ở trên (task timer của FreeRTOS...) */
#undef W16
    return (uint8_t)(p - out);
}
