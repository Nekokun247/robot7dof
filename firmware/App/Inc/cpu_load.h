/**
 * @file    cpu_load.h
 * @brief   v0.33: đo tải CPU từng task và từng nhóm ngắt bằng DWT->CYCCNT. Chỉ đo, không đổi cách chạy.
 *          Phần tính toán là mã thuần, test trên máy tính bằng firmware/tests/test_cpu_load.c.
 *
 *  Tại mỗi thời điểm CPU thuộc về đúng MỘT ngăn (một task, hoặc một nhóm ngắt). Mỗi lần đổi ngăn (đổi task, vào ngắt, ra ngắt),
 *  khoảng thời gian từ lần đổi trước được cộng cho ngăn cũ. Vì vậy tổng các ngăn = thời gian trôi qua, và ngắt chen giữa một task
 *  (hay giữa một ngắt khác) không bị tính cho task đó.
 *
 *  Chỗ gọi: hook traceTASK_SWITCHED_IN (FreeRTOSConfig.h, vùng USER CODE) và đầu / cuối các ngắt (stm32g4xx_it.c, vùng USER CODE).
 *  KHÔNG đo riêng được: SysTick, PendSV và chính phần đo; chúng nằm trong ngăn đang chạy, chủ yếu là idle.
 *  -> tải thật cao hơn số báo một chút (vài phần nghìn cho mỗi 1000 lần đổi task / giây).
 */
#ifndef CPU_LOAD_H
#define CPU_LOAD_H

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

enum { CPU_ISR_CAN = 0, CPU_ISR_PC, CPU_ISR_SERVO, CPU_ISR_TICK, CPU_ISR_N };
#define CPU_TASK_SLOTS  16u                          /* ngăn = số thứ tự tạo task (uxTCBNumber, từ 1); 0 = khác / trước khi chạy RTOS */
#define CPU_SLOTS       (CPU_TASK_SLOTS + CPU_ISR_N)

enum { CPU_ALL = 0, CPU_TRAJ, CPU_ONLINE, CPU_N_SCOPE };      /* LINK_DIAG trang 8, 9, 10: toàn bộ / quỹ đạo nạp trước / trực tuyến */
#define CPU_ONLINE_DT_MS 10u                         /* phiên có nhịp <= mức này coi là trực tuyến (bridge.yaml: online_dt_ms) */

typedef struct {
    uint64_t acc[CPU_SLOTS];                         /* chu kỳ CPU cộng dồn từ lúc bật nguồn */
    uint32_t last;                                   /* CYCCNT lần đổi ngăn gần nhất */
    uint32_t cur;
} CpuLoad;

/* Đổi ngăn; trả về ngăn cũ. Người gọi phải che mọi ngắt có gọi hàm này. now - last đúng khi < 25 s (ngắt 1 kHz luôn chạy). */
static inline uint32_t cpu_switch(CpuLoad *c, uint32_t now, uint32_t slot)
{
    uint32_t old = c->cur;
    c->acc[old] += (uint32_t)(now - c->last);
    c->last = now;
    c->cur = slot;
    return old;
}

static inline uint32_t cpu_task_slot(uint32_t tcb_no) { return tcb_no < CPU_TASK_SLOTS ? tcb_no : 0u; }

/* phần của `part` trong `total`, đơn vị 0.01 % (0..10000), làm tròn */
static inline uint16_t cpu_x100(uint64_t part, uint64_t total)
{
    if (total == 0u) return 0u;
    uint64_t v = (part * 10000u + total / 2u) / total;
    return (uint16_t)(v > 10000u ? 10000u : v);
}

static inline uint64_t cpu_total(const CpuLoad *c)
{
    uint64_t t = 0;
    for (uint32_t i = 0; i < CPU_SLOTS; i++) t += c->acc[i];
    return t;
}

void     Cpu_Init(void);                             /* ngay sau AppTime_Init */
void     Cpu_TaskIn(uint32_t tcb_no);                /* từ traceTASK_SWITCHED_IN */
uint32_t Cpu_IsrEnter(uint32_t isr);                 /* CPU_ISR_*; trả về giá trị phải đưa lại cho Cpu_IsrExit */
void     Cpu_IsrExit(uint32_t old);
void     Cpu_Service(TaskHandle_t const *task, uint32_t n);          /* defaultTask gọi mỗi ~100 ms; task[]: theo thứ tự GET_TASKS */
uint8_t  Cpu_BuildReport(uint8_t *out, uint8_t scope, bool clear);   /* scope = CPU_ALL..; bố cục: pc_link.c, trang 8..10 */

#endif /* CPU_LOAD_H */
