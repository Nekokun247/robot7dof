/**
 * @file    app_time.h
 * @brief   v0.24: đồng hồ độ phân giải cao cho việc ĐO (không dùng để định thời).
 *
 *  Dùng bộ đếm chu kỳ CPU DWT->CYCCNT (170 MHz, 32 bit, quay vòng sau ~25 s): không cần timer
 *  ngoại vi nào, không phải sửa cấu hình CubeMX. Hiệu hai thời điểm tính bằng phép trừ không dấu,
 *  đúng với mọi khoảng < 25 s.
 *
 *  Nhịp điều khiển vẫn do vTaskDelayUntil (tick 1 kHz từ thạch anh 8 MHz qua PLL) quyết định như
 *  v0.23 - cách này đã chạy ổn trên robot. Bộ đếm này chỉ đo xem nhịp thật có đúng không.
 */
#ifndef APP_TIME_H
#define APP_TIME_H

#include "main.h"
#include <stdint.h>

/* Bật DWT->CYCCNT. Gọi một lần lúc khởi động (App_Init). Debugger có thể dùng chung DWT: không sao. */
static inline void AppTime_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t AppTime_Cyc(void) { return DWT->CYCCNT; }

/* Số chu kỳ CPU trong 1 µs (170 ở 170 MHz) */
static inline uint32_t AppTime_CycPerUs(void)
{
    uint32_t c = SystemCoreClock / 1000000u;
    return c ? c : 1u;
}

static inline uint32_t AppTime_CycToUs(uint32_t cyc) { return cyc / AppTime_CycPerUs(); }

#endif /* APP_TIME_H */
