#include "app_main.h"
#include "co.h"
#include "commission.h"
#include "co_scan.h"
#if CO_ARM || CO_PROFILE || CO_AUX
#error "v0.1.2 commissioning must remain read-only"
#endif
#include "fdcan.h"
#include "pc_link.h"
#include "telemetry_diag.h"
#include "queue.h"
#include "zl_servo.h"
#include <string.h>
static Master master;
static Scan scan;
static uint8_t heartbeat_state[AXES];
static QueueHandle_t rx;
static TaskHandle_t owner;
static volatile uint32_t bus_error, ms, rx_lost, tx_errors;
static Frame batch[7];
static volatile unsigned cursor, total;
static bool permit;
static uint32_t heartbeat[6];
static uint8_t live;
static uint32_t telemetry_seq, telemetry_skipped, missed_ticks, control_deadline_misses;
static uint32_t telemetry_late_max_us;
static volatile uint32_t sync_event_lost;
static SyncStats sync_stats;

static void telemetry_report(uint32_t now, uint32_t timestamp_us)
{
    uint8_t data[PC_TELEMETRY_V2_SIZE];
    uint8_t *p = data + port_report(data);
    taskENTER_CRITICAL();
    const uint32_t values[] = {
        telemetry_seq, now, timestamp_us, telemetry_skipped, missed_ticks,
        telemetry_late_max_us, rx_lost, tx_errors, bus_error,
        sync_stats.events, sync_stats.periods, sync_stats.min_us,
        sync_stats.periods ? (uint32_t)(sync_stats.sum_us / sync_stats.periods) : 0,
        sync_stats.max_us, sync_stats.excluded, sync_event_lost, control_deadline_misses, App_ResetCause(),
        (uint32_t)xPortGetMinimumEverFreeHeapSize()
    };
    _Static_assert(95 + sizeof values + 20 == PC_TELEMETRY_V2_SIZE, "telemetry layout");
    for (unsigned i = 0; i < sizeof values / sizeof values[0]; i++, p += 4)
        putle(p, values[i], 4);
    PcLink_ReportTxDiag(p);
    taskEXIT_CRITICAL();
    configASSERT(p + 20 == data + sizeof data);
    PcLink_Post(PC_TELEMETRY_CMD, (uint8_t)telemetry_seq, data, sizeof data);
}

// FIFO mode only. A SYNC enters the peripheral only after the previous
// group of six RPDOs has drained. ISR and task share a single producer.
static void fill(void)
{
    while (cursor < total && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1))
    {
        Frame *f = &batch[cursor];
        FDCAN_TxHeaderTypeDef h = {.Identifier = f->id,
                                   .IdType = FDCAN_STANDARD_ID,
                                   .TxFrameType = FDCAN_DATA_FRAME,
                                   .DataLength = f->len,
                                   .FDFormat = FDCAN_CLASSIC_CAN,
                                   .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
                                   .BitRateSwitch = FDCAN_BRS_OFF,
                                   .TxEventFifoControl = f->id == 0x80 ? FDCAN_STORE_TX_EVENTS : FDCAN_NO_TX_EVENTS};
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, f->d) != HAL_OK)
        {
            tx_errors++;
            bus_error = 1;
            total = 0;
            return;
        }
        cursor++;
    }
}
bool port_send(const Frame *f, unsigned n)
{
    /* Defense in depth: this image can only transmit whitelisted SDO uploads. */
    if (n != 1 || !scan_read_frame(f))
        return false;
    taskENTER_CRITICAL();
    bool ok = n <= 7 && cursor == total && hfdcan1.Instance->TXBRP == 0 && !bus_error;
    if (ok)
    {
        memcpy(batch, f, n * sizeof *f);
        cursor = 0;
        total = n;
        fill();
    }
    else
        tx_errors++;
    taskEXIT_CRITICAL();
    return ok && !bus_error;
}
void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef *h)
{
    if (h == &hfdcan1 && !bus_error)
        fill();
}
void HAL_FDCAN_TxEventFifoCallback(FDCAN_HandleTypeDef *h, uint32_t flags)
{
    if (h != &hfdcan1)
        return;
    bool lost = (flags & FDCAN_IT_TX_EVT_FIFO_ELT_LOST) != 0;
    if (lost)
    {
        sync_event_lost++;
        sync_stats.valid = false;
    }
    while (h->Instance->TXEFS & FDCAN_TXEFS_EFFL)
    {
        FDCAN_TxEventFifoTypeDef event;
        if (HAL_FDCAN_GetTxEvent(h, &event) != HAL_OK)
        {
            sync_event_lost++;
            sync_stats.valid = false;
            return;
        }
        if (event.Identifier == 0x80 && !lost)
            sync_observe(&sync_stats, (uint16_t)event.TxTimestamp, TIM2->CNT);
    }
}
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *h, uint32_t flags)
{
    if (h == &hfdcan1 && (flags & FDCAN_IT_BUS_OFF))
        bus_error = 1;
}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t flags)
{
    if (h != &hfdcan1)
        return;
    if (flags & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
    {
        rx_lost++;
        bus_error = 1;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0))
    {
        FDCAN_RxHeaderTypeDef r;
        uint8_t b[64];
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &r, b) != HAL_OK)
        {
            bus_error = 1;
            break;
        }
        if (r.IdType != FDCAN_STANDARD_ID || r.RxFrameType != FDCAN_DATA_FRAME ||
            r.FDFormat != FDCAN_CLASSIC_CAN || r.DataLength > 8)
            continue;
        Frame f = {.id = r.Identifier, .len = r.DataLength};
        memcpy(f.d, b, f.len);
        if (xQueueSendFromISR(rx, &f, NULL) != pdTRUE)
        {
            rx_lost++;
            bus_error = 1;
        }
    }
}
void TIM7_DAC_IRQHandler(void)
{
    BaseType_t wake = pdFALSE;
    TIM7->SR = 0;
    ms++;
    vTaskNotifyGiveFromISR(owner, &wake);
    portYIELD_FROM_ISR(wake);
}
static void tick_start(void)
{
    configASSERT(HAL_RCC_GetPCLK1Freq() == 170000000);
    /* TIM2 is otherwise unused by this project. Free-running 1 MHz
     * counter, no IRQ, independent of missed TIM7 notifications. */
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->CR1 = 0;
    TIM2->PSC = 169;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    TIM2->CR1 = TIM_CR1_CEN;
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->PSC = 169;
    TIM7->ARR = 999;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0;
    HAL_NVIC_SetPriority(TIM7_DAC_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);
    TIM7->DIER = TIM_DIER_UIE;
    TIM7->CR1 = TIM_CR1_CEN;
}
static void run(void *arg)
{
    (void)arg;
    configASSERT(HAL_FDCAN_Start(&hfdcan1) == HAL_OK);
    tick_start();
    unsigned held = 0;
    uint32_t last_telemetry = 0;
    for (;;)
    {
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY), now = ms;
        if (ticks > 1)
            missed_ticks += ticks - 1;
        App_Heartbeat(APP_HB_CAN);
        if (HAL_GPIO_ReadPin(START_BTN_GPIO_Port, START_BTN_Pin) == GPIO_PIN_RESET)
        {
            if (held < 1000)
                held++;
        }
        else
            held = 0;
        permit = held >= 1000;
        if (bus_error)
            co_fault(&master, BUS);
        Frame f;
        for (unsigned i = 0; i < 64 && xQueueReceive(rx, &f, 0) == pdTRUE; i++)
        {
            if (f.id >= 0x701 && f.id <= 0x706 && f.len == 1)
            {
                unsigned j = f.id - 0x701;
                heartbeat[j] = now;
                heartbeat_state[j] = f.d[0];
                live |= 1u << j;
            }
            scan_rx(&scan, &f, now);
            co_rx(&master, &f, now);
        }
        for (unsigned j = 0; j < 6; j++)
            if (now - heartbeat[j] > 2500)
                live &= ~(1u << j);
        uint8_t scan_before = scan.state;
        scan_tick(&scan, now, bus_error != 0, port_send);
        if (scan_before == SCAN_RUNNING && scan.state != SCAN_RUNNING) {
            /* Stop a retained read request if CAN automatic retransmission stalls. */
            taskENTER_CRITICAL();
            total = cursor;
            hfdcan1.Instance->TXBCR = hfdcan1.Instance->TXBRP;
            taskEXIT_CRITICAL();
        }
        uint32_t slots = telemetry_due(now, &last_telemetry, PERIOD_MS);
        if (slots)
        {
            telemetry_seq += slots;
            telemetry_skipped += slots - 1;
            uint32_t timestamp_us = TIM2->CNT;
            uint32_t late_us = timestamp_us - last_telemetry * 1000u;
            if (late_us > telemetry_late_max_us && late_us < 0x80000000u)
                telemetry_late_max_us = late_us;
            telemetry_report(now, timestamp_us);
        }
    }
}
uint8_t port_cmd(uint8_t job, uint8_t seq, const uint8_t *p, uint8_t len)
{
    (void)job; (void)seq; (void)p; (void)len;
    return LOCKED;
}

uint8_t port_scan_start(void)
{
    vTaskSuspendAll();
    uint8_t ret = master.phase != IDLE || bus_error ? BUS :
                  scan_start(&scan, ms) ? OK : BUSY;
    xTaskResumeAll();
    return ret;
}

uint8_t port_scan_page(uint8_t node, uint8_t page, uint8_t *out)
{
    if (node < 1 || node > AXES || page >= (SCAN_OBJECTS + SCAN_PAGE_SIZE - 1) / SCAN_PAGE_SIZE)
        return 0;
    const unsigned j = node - 1, first = page * SCAN_PAGE_SIZE;
    unsigned count = SCAN_OBJECTS - first;
    if (count > SCAN_PAGE_SIZE) count = SCAN_PAGE_SIZE;
    uint8_t *p = out;
    vTaskSuspendAll();
    *p++ = scan.state; *p++ = node; *p++ = page; *p++ = count;
    *p++ = !!(live & (1u << j)); *p++ = heartbeat_state[j];
    putle(p, live & (1u << j) ? ms - heartbeat[j] : UINT32_MAX, 4); p += 4;
    *p++ = SCAN_OBJECTS;
    for (unsigned i = first; i < first + count; ++i) {
        const ScanObject *o = &scan_objects[i];
        const ScanEntry *r = &scan.result[j][i];
        putle(p, o->index, 2); p += 2;
        *p++ = o->sub; *p++ = o->size; *p++ = r->status;
        putle(p, r->value, 4); p += 4;
    }
    xTaskResumeAll();
    return (uint8_t)(p - out);
}

uint8_t port_report(uint8_t *p)
{
    uint8_t *start = p;
    taskENTER_CRITICAL();
    *p++ = master.phase;
    *p++ = master.error;
    *p++ = master.mode;
    *p++ = master.mask;
    *p++ = master.node;
    *p++ = master.step;
    *p++ = master.expired;
    *p++ = permit;
    putle(p, master.cycles, 4);
    p += 4;
    putle(p, master.abort_code, 4);
    p += 4;
    for (unsigned i = 0; i < 6; i++)
    {
        Axis *a = &master.a[i];
        putle(p, a->actual, 4);
        p += 4;
        putle(p, a->velocity, 4);
        p += 4;
        putle(p, a->sw, 2);
        p += 2;
        putle(p, a->emcy, 2);
        p += 2;
    }
    putle(p, master.index, 2);
    p += 2;
    *p++ = master.sub;
    *p++ = master.seq;
    *p++ = master.seen1;
    *p++ = master.seen2;
    *p++ = (CO_ARM ? 0x80 : 0) | live;
    taskEXIT_CRITICAL();
    return (uint8_t)(p - start);
}
void port_init(void)
{
    rx = xQueueCreate(64, sizeof(Frame));
    configASSERT(rx);
    FDCAN_FilterTypeDef filter = {.IdType = FDCAN_STANDARD_ID,
                                  .FilterType = FDCAN_FILTER_RANGE,
                                  .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
                                  .FilterID1 = 0x81,
                                  .FilterID2 = 0x706};
    configASSERT(HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) == HAL_OK);
    configASSERT(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                              FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK);
    configASSERT(HAL_FDCAN_ConfigTimestampCounter(&hfdcan1, FDCAN_TIMESTAMP_PRESC_1) == HAL_OK);
    configASSERT(HAL_FDCAN_EnableTimestampCounter(&hfdcan1, FDCAN_TIMESTAMP_INTERNAL) == HAL_OK);
    configASSERT(HAL_FDCAN_ActivateNotification(&hfdcan1,
                                                FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                                    FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                                    FDCAN_IT_BUS_OFF | FDCAN_IT_TX_FIFO_EMPTY |
                                                    FDCAN_IT_TX_EVT_FIFO_NEW_DATA |
                                                    FDCAN_IT_TX_EVT_FIFO_ELT_LOST,
                                                0) == HAL_OK);
    configASSERT(xTaskCreate(run, "canopen", 768, NULL, 40, &owner) == pdPASS);
    App_TrackTask(owner);
}
