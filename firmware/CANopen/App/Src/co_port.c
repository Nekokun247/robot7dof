#include "app_main.h"
#include "co.h"
#include "commission.h"
#include "co_scan.h"
#include "home_audit.h"
#include "feedback_audit.h"
#include "home_shadow.h"
#include "co_hold.h"
#include "co_group.h"
#include "robot_runtime.h"
#include "pdo_probe.h"
#include "group_drive.h"
#include "ros_motion.h"
#include "app_config.h"
#include "traj_shadow.h"
#if CO_ARM || CO_PROFILE || CO_AUX
#error "Legacy motion modes must remain disabled"
#endif
#include "fdcan.h"
#include "pc_link.h"
#include "telemetry_diag.h"
#include "sync_slot.h"
#include "can_trace.h"
#include "queue.h"
#include "zl_servo.h"
#include <string.h>
static Master master;
static Scan scan;
static Group group;
#if CO_HOME_WIRE || (!CO_HOLD_NODE && !CO_GROUP_BENCH && !CO_PDO_PROBE && !CO_HOME_AUDIT && !CO_TRAJ_RX)
#define LOCKED_RUNTIME 1
static RobotRuntime runtime;
#else
#define LOCKED_RUNTIME 0
#endif

#if CO_FEEDBACK_AUDIT
static FeedbackAudit feedback_audit;
#elif CO_HOME_AUDIT
static HomeAudit home_audit;
#endif
#if CO_PDO_PROBE || CO_GROUP_BENCH
static Probe probe;
static uint32_t group_done_ms;
static bool probe_active(void)
{
    return probe.state>P_IDLE && probe.state<P_DONE;
}
#endif
static Hold hold;
static bool hold_abort_done, recovery_cancelled;
static uint8_t last_start_reason=UINT8_MAX, last_start_status=UINT8_MAX;
static uint8_t heartbeat_state[AXES];
typedef struct { Frame frame; uint16_t stamp; } RxItem;
static QueueHandle_t rx;
static TaskHandle_t owner;
static volatile uint32_t bus_error, ms, rx_lost, tx_errors;
static volatile SyncSlot sync_slot;
static volatile uint32_t tick_anchor_us;
static volatile uint8_t phase_error;
static volatile uint32_t slot_count, slot_misses, slot_late_max_us;
static uint32_t rpdo_count, rpdo_gap_count, rpdo_gap_min_us, rpdo_gap_max_us;
static uint16_t last_paired_rpdo_stamp,last_paired_sync_stamp;
static volatile bool permit;
#if CO_LOCAL_HOME
static HomeSwitch start_switch;
static bool servo_parking;
static uint8_t servo_park_error;
static uint32_t park_deadline, park_check;
#endif
#if CO_GROUP_BENCH && !CO_LOCAL_HOME
static uint32_t crc_at_start;
#endif
#if CO_GROUP_BENCH
static void drive_interlock(void)
{
    if (probe.state>=P_RESTORE || probe.error) return;
#if !CO_LOCAL_HOME
    if (!permit || HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)!=GPIO_PIN_RESET ||
        ms-probe.keep>=HOLD_KEEP_MS || PcLink_CrcErrors()!=crc_at_start)
        probe_fault(&probe,INTERLOCK,0);
#endif
}
#endif

static uint32_t heartbeat[6];
static uint8_t live;
static uint8_t preop_mask(void)
{
    uint8_t mask=0;
    for(unsigned j=0;j<AXES;j++)
        if((live&(1u<<j)) && heartbeat_state[j]==127) mask|=1u<<j;
    return mask;
}
static uint32_t telemetry_seq, telemetry_skipped, missed_ticks, control_deadline_misses;
static uint32_t telemetry_late_max_us;
static volatile uint32_t sync_event_lost;
static SyncStats sync_stats;
static uint32_t active_sync_min,active_sync_max,active_sync_periods;
static uint32_t passive_sync_min,passive_sync_max,passive_sync_periods,transition_sync_us;
static bool passive_sync_seen;
static CanTrace can_trace;
static PeakTrace peak_trace;

#if CO_CSP_MODEL
/* T13-only bounded history: no formatting, UART or OD reads in IRQ.
 * Capture before recovery overwrites the live phase/masks. Same serialized
 * owner/IRQ mask as Probe; page reads allowed only after terminal state. */
static CanTrace probe_trace;
static void probe_trace_add(uint8_t kind,uint16_t id,uint16_t stamp,uint8_t detail,uint32_t aux)
{
    if (probe_trace.frozen || probe.state==P_IDLE || probe.state>=P_RESTORE) return;
    CanTraceRecord r={.tim2_us=TIM2->CNT,.cycle=probe.cycles,.aux=aux,
        .id=id,.stamp=stamp,.can_now=(uint16_t)hfdcan1.Instance->TSCV,
        .kind=kind,.detail=detail};
    can_trace_add(&probe_trace,r);
}
static void probe_trace_finish(void)
{
    if (probe_trace.frozen || (!probe.error && probe.state<P_RESTORE)) return;
    uint32_t now=TIM2->CNT;
    uint16_t can_now=(uint16_t)hfdcan1.Instance->TSCV;
    if (probe.error)
        can_trace_add(&probe_trace,(CanTraceRecord){.tim2_us=now,.can_now=can_now,
            .cycle=probe.fault_cycle,.id=probe.fault_id,.kind=CT_FAULT,.detail=probe.error,
            .aux=((uint32_t)probe.failed_state<<8)|probe.failed_phase});
    /* Terminal here means end of the timing capture, not PRE-OP confirmation.
     * stamp is unused, aux holds the exact failing SYNC interval if measured. */
    can_trace_add(&probe_trace,(CanTraceRecord){.tim2_us=now,.can_now=can_now,
        .cycle=probe.cycles,.kind=CT_TERMINAL,.detail=probe.error,
        .aux=probe.fault_period_us});
    can_trace_freeze(&probe_trace);
}
#endif

/* stamp is a hardware SOF timestamp only for CT_RX / CT_TX_EVENT.
 * can_now is sampled from the same clock near TIM2. No PSR read (LEC side effect).
 * aux carries due time, expected interval, TX pending mask or fault origin. */
static void trace(uint8_t kind,uint16_t id,uint16_t stamp,uint8_t detail,uint32_t aux)
{
    if(can_trace.frozen || hold.stage==H_IDLE) return;
    CanTraceRecord r={.tim2_us=TIM2->CNT,.cycle=hold.cycles,.aux=aux,
        .id=id,.stamp=stamp,.can_now=(uint16_t)hfdcan1.Instance->TSCV,
        .kind=kind,.detail=detail};
    can_trace_add(&can_trace,r);
}
static void trace_terminal(void)
{
    if(can_trace.frozen || (hold.stage!=H_DONE && hold.stage!=H_FAIL)) return;
    taskENTER_CRITICAL();
    trace(CT_TERMINAL,0,0,hold.error,hold.stage);
    can_trace_freeze(&can_trace);
    taskEXIT_CRITICAL();
}

#if CO_ROS2
static RosMotion motion;
static int32_t observed[AXES];
static uint32_t observed_at;
static uint16_t ros_period=20;
static bool physical_start;
static uint8_t stop_servos;

static bool ros_ready(void)
{
    const HomeRun *h=&bench.run;
    return physical_start && permit && probe.state==P_RUN && !probe.error &&
        bench.stage==H_SESSION_HOLD && h->phase==HR_HOLD && !h->home_error &&
        h->homed==ALL_AXES && h->enabled==ALL_AXES && !h->park_request &&
        !h->parking && !servo_parking && !h->servo_request && !h->stop_inhibit &&
        !h->cancel_request && !h->start_request && !stop_servos &&
        ms-observed_at<=2*PERIOD_MS && live==ALL_AXES && !bus_error &&
        !rx_lost && !tx_errors && Servo_IsOnline(SERVO_ID_J7);
}

static void ros_stop(void)
{
    rm_abort(&motion);
    stop_servos=3;
}

static void ros_service(bool on)
{
    physical_start=on;
    if(rm_active(&motion) && (!on || probe.error || probe.state!=P_RUN ||
                             ms-motion.last_rx>=motion.watchdog ||
                             !Servo_IsOnline(SERVO_ID_J7)))ros_stop();
    /* Never generate an unplanned return path from a ROS working pose.
     * Keep T29 parking at zero. A fresh START edge may initiate HOME. */
    HomeRun *h=&bench.run;
    if(h->park_request){
        for(unsigned j=0;j<AXES;j++){
            int64_t d=(int64_t)probe.target[j]-h->zero[j];
            if((d<0?-d:d)>hr_position_tolerance(j)){
                h->park_request=false;h->stop_inhibit=true;
                break;
            }
        }
        if(h->park_request)memcpy(probe.target,h->zero,sizeof probe.target);
    }
    for(unsigned i=0;i<2;i++)if(stop_servos&(1u<<i)){
        Servo_StreamEnd(i);
        if(Servo_Stop(i))stop_servos&=~(1u<<i);
    }
}

/* Called by the CAN owner only, after a complete epoch and before RPDO1..6. */
void port_ros_tick(HomeRun *h,Probe *p,uint32_t now)
{
    if(h->phase!=HR_HOLD){
        if(rm_active(&motion))ros_stop();
        memset(h->tracking,0,sizeof h->tracking);
        return;
    }
    int32_t previous[AXES];
    memcpy(previous,p->target,sizeof previous);
    memcpy(observed,p->actual,sizeof observed);observed_at=now;
    RosOutput output;
    if(rm_active(&motion) && !ros_ready())ros_stop();
    rm_tick(&motion,h,p,now,&output);
    if(output.stop || (output.grip && (!Servo_IsOnline(1) ||
       !Servo_Move(1,output.grip,GRIPPER_MOVE_MS)))){
        memcpy(p->target,previous,sizeof previous);
        ros_stop();
    }else if(output.j7){
        Servo_StreamTarget(0,output.j7,output.duration);
        if(output.slot)Servo_StreamSlot(output.duration);
    }else if(output.finish)Servo_StreamEnd(0);
    for(unsigned j=0;j<AXES;j++){
        int64_t d=(int64_t)p->target[j]-previous[j];
        h->tracking[j][1]=h->tracking[j][0];
        h->tracking[j][0]=(uint32_t)(d<0?-d:d);
    }
}

static void ros_state(uint8_t *b)
{
    HomeRun *h=&bench.run;
    memset(b,0,RM_TLM);
    putle(b,observed_at && h->phase==HR_HOLD?observed_at:ms,4);
    b[4]=live|(Servo_IsOnline(0)?64:0)|(Servo_IsOnline(1)?128:0);
    b[5]=(ros_ready()?0x41:0)|(rm_active(&motion)?16:0)|
         (h->phase!=HR_IDLE && h->phase!=HR_HOLD?32:0)|(h->parking||servo_parking?128:0);
    b[7]=probe.error?0:h->homed;
    for(unsigned j=0;j<AXES;j++){
        if(h->phase!=HR_HOLD || h->homed!=ALL_AXES)continue;
        putle(b+8+8*j,(uint32_t)rm_angle(h,j,observed[j]),4);
        int64_t d=(int64_t)observed[j]-probe.target[j];
        if((d<0?-d:d)<=hr_position_tolerance(j))b[6]|=1u<<j;
    }
    uint16_t pwm=Servo_GetPwm(0);
    if(pwm)putle(b+56,(uint32_t)(((int32_t)pwm-J7_CENTER_US)*27/2),4);
    putle(b+60,pwm,2);putle(b+62,Servo_GetPwm(1),2);
    b[64]=motion.state;b[65]=rm_active(&motion)?motion.next-motion.played:0;
    putle(b+66,motion.underruns,2);putle(b+68,motion.played,4);putle(b+72,motion.next,4);
    putle(b+76,Servo_GetCmd(0),2);b[78]=App_ResetCause();
    b[80]=Servo_GripState(1);putle(b+81,Servo_GetCmd(1),2);
}

/* Serialized with the CAN owner. No wait on UART, servo or CAN completion. */
static uint8_t ros_dispatch(uint8_t cmd,const uint8_t *p,uint8_t len,uint8_t *b,uint8_t *n)
{
    *n=0;
    if(cmd==1 && !len){
        memset(b,0,14);b[0]=FW_VERSION_MAJOR;b[1]=FW_VERSION_MINOR;*n=14;return 0;
    }
    if(cmd==2 && !len){ros_state(b);*n=RM_TLM;return 0;}
    if(cmd==3 && len==2){
        unsigned period=getle(p,2);
        if(period && (period<10 || period>1000 || period%10))return 2;
        ros_period=period;return 0;
    }

    if(cmd==0x12 && (!len || (len==1 && p[0]==255))){
        ros_stop();
        if(bench.run.phase!=HR_HOLD || bench.run.parking || bench.run.park_request ||
           bench.run.servo_request || servo_parking){
            bench.run.park_request=bench.run.servo_request=false;
            bench.run.cancel_request=true;bench.run.start_request=false;
            bench.run.stop_inhibit=true;
        }
        return 0;
    }
    if(cmd==0x18){
        if(len!=5 || p[0]!=1)return 2;
        unsigned pwm=getle(p+1,2),duration=getle(p+3,2);
        if(pwm<GRIPPER_MIN_US || pwm>GRIPPER_MAX_US || !duration || duration>9999)return 3;
        if(!ros_ready() || !Servo_IsOnline(1))return 6;
        return Servo_Move(1,pwm,duration)?0:4;
    }
    if(cmd!=0x16 && cmd!=0x28 && (cmd<0x34 || cmd>0x37))return 5;
    int32_t start[7]={0};
    if(cmd==0x34){
        if(!ros_ready())return 8;
        for(unsigned j=0;j<AXES;j++)start[j]=rm_angle(&bench.run,j,probe.target[j]);
        start[6]=((int32_t)Servo_GetPwm(0)-J7_CENTER_US)*27/2;
    }
    bool active=rm_active(&motion);
    uint8_t status=rm_command(&motion,cmd,p,len,b,n,ms,ros_ready(),start);
    if(active && motion.state==RM_ABORTED)ros_stop();
    return status;
}
uint8_t port_ros_command(uint8_t cmd,const uint8_t *p,uint8_t len,uint8_t *b,uint8_t *n)
{
    taskENTER_CRITICAL();
    uint8_t result=ros_dispatch(cmd,p,len,b,n);
    taskEXIT_CRITICAL();
    return result;
}
#endif

static void telemetry_report(uint32_t now, uint32_t timestamp_us)
{
#if CO_ROS2
    (void)now;(void)timestamp_us;
    uint8_t data[RM_TLM];
    taskENTER_CRITICAL();
    ros_state(data);
    taskEXIT_CRITICAL();
#else
    uint8_t data[PC_TELEMETRY_V3_SIZE];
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
    p+=20;
    /* last correlated TPDO2 target and cycle; not the next scheduled target */
    putle(p,(uint32_t)hold.sample_target,4);p+=4;
    putle(p,hold.sample_cycle,4);p+=4;
    putle(p,hold.sample_delta,4);p+=4;
    *p++=hold.sample_stage;*p++=hold.sample_supervision;
    *p++=hold.recovery;*p++=hold.recovery_sw_valid;
    configASSERT(p == data + sizeof data);
#endif
    PcLink_Post(PC_TELEMETRY_CMD, (uint8_t)telemetry_seq, data, sizeof data);
}

/* One validated RPDO at most, then a separately timed SYNC. No queued
 * batches or FIFO-empty ISR producer. All HAL TX calls are serialized
 * against FDCAN IRQs using the FreeRTOS interrupt mask. */
static bool tx_frame(const Frame *f,bool event,uint8_t marker)
{
#if CO_FEEDBACK_AUDIT
    if(event || !fa_allowed(&feedback_audit,f)) return false;
#endif
#if CO_HOME_WIRE
    if(probe_active() && !hw_allow_tx(&probe,f,event,marker,(uint16_t)hfdcan1.Instance->TSCV))
        return false;
#endif
    FDCAN_TxHeaderTypeDef h={.Identifier=f->id,.IdType=FDCAN_STANDARD_ID,
        .TxFrameType=FDCAN_DATA_FRAME,.DataLength=f->len,.FDFormat=FDCAN_CLASSIC_CAN,
        .ErrorStateIndicator=FDCAN_ESI_ACTIVE,.BitRateSwitch=FDCAN_BRS_OFF,
        .TxEventFifoControl=event?FDCAN_STORE_TX_EVENTS:FDCAN_NO_TX_EVENTS,
        .MessageMarker=marker};
    trace(CT_REQUEST,(uint16_t)f->id,0,marker,hfdcan1.Instance->TXBRP);
#if CO_CSP_MODEL
    probe_trace_add(CT_REQUEST,(uint16_t)f->id,0,marker,hfdcan1.Instance->TXBRP);
#endif
    if(HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&h,f->d)!=HAL_OK) {
        tx_errors++;bus_error=1;return false;
    }
    return true;
}
#if CO_HOME_AUDIT
#if !CO_FEEDBACK_AUDIT
static uint32_t shadow_clock_us(void){return TIM2->CNT;}
#endif
static bool audit_healthy(void)
{
    return preop_mask()==ALL_AXES && master.phase==IDLE && !master.error && !phase_error && !bus_error && !rx_lost &&
        !tx_errors && !missed_ticks && hold.stage==H_IDLE && scan.state==SCAN_IDLE &&
        group.state==G_IDLE && HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)==GPIO_PIN_SET;
}
#if CO_FEEDBACK_AUDIT
static bool feedback_healthy(void)
{
    return audit_healthy() && !permit && !PcLink_CrcErrors();
}
static bool feedback_tx(const Frame *f)
{
    /* Owner already holds the critical section. Final TX whitelist also
     * guards every other caller of tx_frame in this exclusive build. */
    return feedback_healthy() && !hfdcan1.Instance->TXBRP && tx_frame(f,false,0);
}
uint8_t port_home_audit(const uint8_t *p,uint8_t len,uint8_t *out,uint8_t *size)
{
    uint8_t ret=INVALID;
    *size=0;
    taskENTER_CRITICAL();
    if(len==4 && !memcmp(p,"T21!",4)){
        if(!feedback_healthy() || hfdcan1.Instance->TXBRP) ret=INTERLOCK;
        else ret=fa_start(&feedback_audit,ms)?OK:BUSY;
    } else if(len==1 && p[0]==0){
        *size=fa_report(&feedback_audit,out);ret=OK;
    } else if(len==3 && p[0]==1){
        *size=fa_page(&feedback_audit,(uint16_t)getle(p+1,2),out);ret=*size?OK:LOCKED;
    }
    taskEXIT_CRITICAL();
    return ret;
}
#else
static bool audit_tx(const Frame *f)
{
    taskENTER_CRITICAL();
    bool ok=audit_healthy() && home_audit_allowed(&home_audit,f) &&
        hfdcan1.Instance->TXBRP==0 && tx_frame(f,false,0);
    taskEXIT_CRITICAL();
    return ok;
}
uint8_t port_home_audit(const uint8_t *p,uint8_t len,uint8_t *out,uint8_t *size)
{
    *size=0;
    uint8_t ret=INVALID;
    taskENTER_CRITICAL();
    if(len==4 && !memcmp(p,"T19!",4)){
        if(!audit_healthy() || hfdcan1.Instance->TXBRP || home_audit.state!=HA_DONE ||
           !home_audit.transport || home_audit.aborts) ret=INTERLOCK;
        else ret=hsh_queue(ms)?OK:BUSY;
    } else if(len==1 && p[0]==2){
        if(!audit_healthy() || home_audit.state!=HA_DONE || hfdcan1.Instance->TXBRP)
            ret=INTERLOCK;
        else {*size=hsh_report(ms,out);ret=OK;}
    } else if(len==4 && (!memcmp(p,"T14!",4) || !memcmp(p,"T15!",4) || !memcmp(p,"T15A",4) || !memcmp(p,"T16!",4) || !memcmp(p,"T18!",4))){
        if(!audit_healthy() || hfdcan1.Instance->TXBRP) ret=INTERLOCK;
        else {
            bool started;
            if(p[2]=='8') started=home_transport_audit_start(&home_audit,ms);
            else if(p[2]=='6') started=home_preflight_start(&home_audit,ms);
            else if(p[3]=='A') started=home_direction_start(&home_audit,ms);
            else if(p[2]=='5') started=home_audit_start_repeat(&home_audit,ms);
            else started=home_audit_start(&home_audit,ms);
            ret=started?OK:BUSY;
        }
    } else if(len==1 && p[0]==0){
        *size=home_audit_report(&home_audit,out);ret=OK;
    } else if(len==3 && p[0]==1){
        *size=home_audit_page(&home_audit,p[1],p[2],out);ret=*size?OK:LOCKED;
    }
    taskEXIT_CRITICAL();
    return ret;
}
#endif /* CO_FEEDBACK_AUDIT */
#endif /* CO_HOME_AUDIT */
static void phase_cancel(void)
{
    TIM2->DIER &= ~TIM_DIER_CC1IE;
    TIM2->SR=0;
    slot_cancel(&sync_slot);
}
static void phase_fault(uint8_t cause,uint8_t origin)
{
    if(!phase_error) {
        phase_error=cause;
        trace(CT_FAULT,0,0,cause,origin);
        /* HAL services TX events before RX FIFO. Let the owner freeze
         * after IRQ drainage so an already-received competing frame is
         * still captured. Recovery traffic starts after trace_terminal. */
    }
    slot_misses++;
    hfdcan1.Instance->TXBCR=hfdcan1.Instance->TXBRP;
    phase_cancel();
}
bool port_send(const Frame *f,unsigned n)
{
    if(hold.stage==H_IDLE) {
        if(n!=1 || !scan_read_frame(f)) return false;
    } else if(!CO_HOLD_NODE || hold.node!=CO_HOLD_NODE ||
              (hold.direction && !CO_MOTION_TEST) || !hold_tx_allowed(&hold,f,n)) return false;
    taskENTER_CRITICAL();
    bool ok=sync_slot.state==SLOT_IDLE && hfdcan1.Instance->TXBRP==0 && !bus_error;
    bool sync=(n==2 && f[1].id==0x80)||(n==1 && f[0].id==0x80);
    if(ok && sync) {
        /* The state machine increments cycles and sync_expected before
         * invoking the gate. Only one compare can be armed for that cycle. */
        if(phase_error || !slot_arm(&sync_slot,TIM2->CNT,tick_anchor_us,hold.cycles,n==2)) {
            phase_fault(LATE,CTO_ARM);ok=false;
        } else {
            trace(CT_ARM,0x80,0,sync_slot.marker,sync_slot.due);
            if(n==2) ok=tx_frame(f,true,sync_slot.marker);
            if(ok) {
                TIM2->CCR1=sync_slot.due;
                TIM2->SR=0;
                /* Do not arm a compare already passed while preparing. */
                uint32_t lead=sync_slot.due-TIM2->CNT;
                if(!lead || lead>SYNC_PHASE_US) {phase_fault(LATE,CTO_COMPARE_ARM);ok=false;}
                else TIM2->DIER |= TIM_DIER_CC1IE;
            } else phase_cancel();
        }
    } else if(ok && n==1) ok=tx_frame(f,false,0);
    else if(!ok) tx_errors++;
    else ok=false;
    taskEXIT_CRITICAL();
    if(sync && phase_error) hold_fail(&hold,phase_error);
    return ok && !bus_error && (!sync || !phase_error);
}
void TIM2_IRQHandler(void)
{
    UBaseType_t mask=portSET_INTERRUPT_MASK_FROM_ISR();
    bool compare=(TIM2->SR & TIM_SR_CC1IF)!=0;
    if(!compare) {portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);return;}
    TIM2->SR=0;TIM2->DIER &= ~TIM_DIER_CC1IE;
#if CO_PDO_PROBE || CO_GROUP_BENCH
    if (probe_active()) {
#if CO_GROUP_BENCH
        drive_interlock();
#endif
        if (bus_error || sync_event_lost) probe_fault(&probe,BUS,0);
        probe_compare(&probe,TIM2->CNT,hfdcan1.Instance->TXBRP==0,tx_frame);
        portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
        return;
    }
#endif
    if(sync_slot.state==SLOT_ARMED) {
        uint32_t now=TIM2->CNT,late=now-sync_slot.due;
        if(bus_error || phase_error || !hold_active(&hold) || !hold.cycle_pending ||
           hold.cycles!=sync_slot.epoch || sync_stats.events+1u!=hold.sync_expected ||
           !permit || HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)!=GPIO_PIN_RESET ||
           ms-hold.last_keep>=HOLD_KEEP_MS || (hold.stop && (hold.direction || hold.stage<H_HOLD))) {
            phase_fault(INTERLOCK,CTO_PERMIT);
        } else {
            uint8_t result=slot_release(&sync_slot,now,hfdcan1.Instance->TXBRP==0);
            if(result!=SLOT_OK) phase_fault(result==SLOT_LATE?LATE:FEEDBACK,CTO_COMPARE);
            else {
                Frame f={.id=0x80,.len=0};
                if(late>slot_late_max_us) slot_late_max_us=late;
                if(tx_frame(&f,true,sync_slot.marker)) slot_count++;
                else phase_cancel();
            }
        }
    }
    portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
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
        phase_fault(FEEDBACK,CTO_EVENT_LOST);
    }
    while (h->Instance->TXEFS & FDCAN_TXEFS_EFFL)
    {
        FDCAN_TxEventFifoTypeDef event;
        if (HAL_FDCAN_GetTxEvent(h, &event) != HAL_OK)
        {
            sync_event_lost++;
            sync_stats.valid = false;
            phase_fault(FEEDBACK,CTO_EVENT_READ);
            return;
        }
#if CO_PDO_PROBE || CO_GROUP_BENCH
        if (probe_active()) {
#if CO_CSP_MODEL
            probe_trace_add(CT_TX_EVENT,(uint16_t)event.Identifier,(uint16_t)event.TxTimestamp,
                            (uint8_t)event.MessageMarker,event.EventType);
#endif
#if CO_GROUP_BENCH
            drive_interlock();
#endif
            if (lost || bus_error || event.EventType!=FDCAN_TX_EVENT)
                probe_fault(&probe,FEEDBACK,event.Identifier);
            else
                probe_event(&probe,event.Identifier,event.DataLength,event.MessageMarker,
                            event.TxTimestamp,TIM2->CNT,&sync_stats,tx_frame);
            continue;
        }
#endif
        if(lost || hold.stage==H_FAIL) continue;
        trace(CT_TX_EVENT,(uint16_t)event.Identifier,(uint16_t)event.TxTimestamp,
              (uint8_t)event.MessageMarker,event.EventType);
        if(event.EventType!=FDCAN_TX_EVENT) {phase_fault(FEEDBACK,CTO_EVENT_TYPE);continue;}
        if(event.Identifier==0x300u+hold.node && event.DataLength==6) {
            if(!slot_rpdo(&sync_slot,(uint8_t)event.MessageMarker,(uint16_t)event.TxTimestamp))
                phase_fault(FEEDBACK,CTO_RPDO);
            else rpdo_count++;
            continue;
        }
        if (event.Identifier == 0x80 && event.DataLength==0) {
            uint32_t gap;
            bool paired=sync_slot.rpdo_required;
            if(!slot_complete(&sync_slot,(uint8_t)event.MessageMarker,(uint16_t)event.TxTimestamp,&gap)) {
                phase_fault(FEEDBACK,CTO_SYNC);continue;
            }
            if(paired) {
                last_paired_rpdo_stamp=sync_slot.rpdo_stamp;
                last_paired_sync_stamp=(uint16_t)event.TxTimestamp;
                if(!rpdo_gap_count || gap<rpdo_gap_min_us) rpdo_gap_min_us=gap;
                if(gap>rpdo_gap_max_us) rpdo_gap_max_us=gap;
                rpdo_gap_count++;
            }
            uint32_t before=sync_stats.periods;
            uint32_t dt=(uint32_t)(uint16_t)((uint16_t)event.TxTimestamp-sync_stats.previous_stamp)*2u;
            sync_observe(&sync_stats,(uint16_t)event.TxTimestamp,TIM2->CNT);
            if(sync_stats.periods!=before) {
                peak_select(&peak_trace,hold.cycles,dt);
                if(hold.stage==H_POST_DISABLE && !passive_sync_seen) {
                    transition_sync_us=dt;passive_sync_seen=true;
                } else {
                    uint32_t *n=hold.stage==H_POST_DISABLE?&passive_sync_periods:&active_sync_periods;
                    uint32_t *lo=hold.stage==H_POST_DISABLE?&passive_sync_min:&active_sync_min;
                    uint32_t *hi=hold.stage==H_POST_DISABLE?&passive_sync_max:&active_sync_max;
                    if(!*n || dt<*lo) *lo=dt;
                    if(dt>*hi) *hi=dt;
                    (*n)++;
                }
                if(dt<SYNC_PERIOD_MIN_US || dt>SYNC_PERIOD_MAX_US) phase_fault(LATE,CTO_PERIOD);
            } else if(before || sync_stats.excluded) phase_fault(FEEDBACK,CTO_PERIOD_INVALID);
        } else phase_fault(FEEDBACK,CTO_UNEXPECTED_TX);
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
        trace(CT_RX,(uint16_t)f.id,(uint16_t)r.RxTimestamp,f.len,0);
        /* Inhibit a not-yet-fired compare if an immediate known interlock
         * arrives between the owner's check and the 700-us SYNC slot.
         * Owner still validates every queued frame and owns fault recovery. */
        if(sync_slot.state!=SLOT_IDLE && hold_active(&hold)) {
            bool foreign=f.id==0 || f.id==0x80 || (f.id>=0x601 && f.id<=0x606) ||
                (f.id>=0x201 && f.id<=0x206) || (f.id>=0x301 && f.id<=0x306) ||
                (f.id>=0x401 && f.id<=0x406);
            if(foreign) phase_fault(INTERLOCK,CTO_FOREIGN);
            else if(f.id==0x700u+hold.node && (f.len!=1 || f.d[0]!=5)) phase_fault(DRIVE,CTO_DRIVE);
            else {
                for(uint8_t node=1;node<=AXES;node++) {
                    if((f.id==0x80u+node && f.len==8 && getle(f.d,2)) ||
                       (node!=hold.node && (f.id==0x180u+node || f.id==0x280u+node ||
                         (f.id==0x700u+node && (f.len!=1 || f.d[0]!=127))))) {
                        phase_fault(DRIVE,CTO_DRIVE);break;
                    }
                }
            }
        }
#if CO_PDO_PROBE || CO_GROUP_BENCH
        if (probe_active()) {
#if CO_CSP_MODEL
            probe_trace_add(CT_RX,(uint16_t)f.id,(uint16_t)r.RxTimestamp,f.len,0);
#endif
#if CO_GROUP_BENCH
            if (f.id>=0x581 && f.id<=0x586) drive_sdo(&bench,&probe,&f,ms);
            else
#endif
                probe_rx(&probe,&f,(uint16_t)r.RxTimestamp);
        }
#endif
        RxItem item = {.frame=f, .stamp=(uint16_t)r.RxTimestamp};
        if (xQueueSendFromISR(rx, &item, NULL) != pdTRUE)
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
    tick_anchor_us+=1000u;
    vTaskNotifyGiveFromISR(owner, &wake);
    portYIELD_FROM_ISR(wake);
}
static void tick_start(void)
{
    configASSERT(HAL_RCC_GetPCLK1Freq() == 170000000);
    /* TIM2 1 MHz free-running timestamp + compare channel 1 for SYNC. */
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->CR1 = 0;
    TIM2->PSC = 169;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    TIM2->DIER=0;TIM2->CCMR1=0;TIM2->CCER=0;
    TIM2->CR1 = TIM_CR1_CEN;
    HAL_NVIC_SetPriority(TIM2_IRQn,6,0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->PSC = 169;
    TIM7->ARR = 999;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0;
    HAL_NVIC_SetPriority(TIM7_DAC_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);
    TIM7->DIER = TIM_DIER_UIE;
    tick_anchor_us=TIM2->CNT;
    TIM7->CR1 = TIM_CR1_CEN;
}
#if CO_PDO_PROBE || CO_GROUP_BENCH
/* CAN owner and both IRQs share the same FreeRTOS priority mask. */
static void probe_service(uint32_t now, bool healthy)
{
    taskENTER_CRITICAL();
    uint32_t before=probe.cycles;
#if CO_HOME_WIRE
    if(probe.state<P_RESTORE && (permit || PcLink_CrcErrors() ||
       HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)!=GPIO_PIN_SET))
        probe_fault(&probe,INTERLOCK,0);
#endif
#if CO_GROUP_BENCH
    drive_interlock();
    if (!bench.configured && preop_mask()!=ALL_AXES) probe_fault(&probe,INTERLOCK,0);
#endif
    /* Cancel a stalled automatic retransmission before switching to NMT
     * restoration. Never cancel the restoration messages on later ticks. */
    if (probe.state<P_RESTORE &&
#if CO_GROUP_BENCH
        !bench.recovery &&
#endif
        (probe.error || !healthy || bus_error ||
        sync_event_lost || (!CO_LOCAL_HOME && now-probe.keep>=500)))
        hfdcan1.Instance->TXBCR=hfdcan1.Instance->TXBRP;
#if CO_CSP_MODEL
    probe_trace_finish(); /* preserve the failing epoch before NMT recovery */
#endif
    probe_tick(&probe,now,tick_anchor_us,healthy && !bus_error && !sync_event_lost,
               hfdcan1.Instance->TXBRP==0,tx_frame);
    if (probe.cycles!=before && !probe.error) {
        TIM2->CCR1=probe.due;
        TIM2->SR=0;
        uint32_t lead=probe.due-TIM2->CNT;
#if CO_CSP_MODEL
        probe_trace_add(CT_ARM,0x80,0,(uint8_t)probe.cycles,probe.due);
#endif
        if (lead<GROUP_GUARD_US || lead>GROUP_LEAD_US) probe_fault(&probe,LATE,0);
        else TIM2->DIER|=TIM_DIER_CC1IE;
    }
#if CO_CSP_MODEL
    probe_trace_finish();
#endif
    if (probe.error) {
#if CO_TRAJ_SHADOW
        shadow_abort(&shadow,SH_TRANSPORT);
#endif
        phase_cancel();
        if (probe.state==P_FAIL ||
#if CO_GROUP_BENCH
            (!bench.recovery && probe.state<P_RESTORE)
#else
            probe.state<P_RESTORE
#endif
        )
            hfdcan1.Instance->TXBCR=hfdcan1.Instance->TXBRP;
    }
    taskEXIT_CRITICAL();
}

uint8_t port_probe_start(uint8_t mode)
{
#if CO_LOCAL_HOME
    (void)mode;
    return LOCKED;
#else
    uint8_t result=LOCKED;
    if (mode>2 || (mode && !CO_HOME_WIRE) || (mode==2 && !CO_FEEDBACK_WINDOW)) return LOCKED;
    taskENTER_CRITICAL();
    if (probe.state==P_IDLE && group.state==G_DONE && ms-group_done_ms<500 &&
#if CO_TRAJ_SHADOW
        shadow_ready(&shadow) && !permit &&
        HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)==GPIO_PIN_SET &&
#endif
        !bus_error && !rx_lost && !tx_errors && !missed_ticks && !sync_stats.events &&
        preop_mask()==ALL_AXES && !hfdcan1.Instance->TXBRP && master.phase==IDLE) {
#if CO_HOME_WIRE
        if(!robot_can_probe(&runtime,ms) || permit || PcLink_CrcErrors() ||
           HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)!=GPIO_PIN_SET){
            taskEXIT_CRITICAL();
            return INTERLOCK;
        }
        for(unsigned j=0;j<AXES;j++){
            if(group.drift[j]>4){taskEXIT_CRITICAL();return FOLLOW;}
        }
#endif
#if CO_HOME_WIRE
        probe.wire.characterize=mode;
#endif
        for (unsigned j=0;j<AXES;j++) probe.target[j]=group.position[j];
#if CO_GROUP_BENCH
        if (!permit || HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)!=GPIO_PIN_RESET) {
            taskEXIT_CRITICAL();
            return INTERLOCK;
        }
        if (PcLink_CrcErrors()!=crc_at_start) {
            taskEXIT_CRITICAL();
            return INTERLOCK;
        }
        for (unsigned j=0;j<AXES;j++) {
            if (group.drift[j]>MOTION_STANDSTILL_STEP_COUNTS) {
                taskEXIT_CRITICAL();
                return FOLLOW;
            }
        }
#if CO_GROUP_BENCH == 3
        if(!hr_valid()){taskEXIT_CRITICAL();return LOCKED;}
#endif
        drive_start(&bench,&probe,ms);
#else
        probe.keep=probe.since=ms;
        probe.state=P_START;
#endif
        result=OK;
    }
    taskEXIT_CRITICAL();
    return result;
#endif
}

#if CO_GROUP_BENCH
uint8_t port_drive_report(uint8_t *out, bool stop)
{
    taskENTER_CRITICAL();
    if (stop && probe_active()) {
#if CO_LOCAL_HOME
        bench.run.start_request=false;
        bench.run.park_request=bench.run.servo_request=false;
        bench.run.cancel_request=true;
        bench.run.stop_inhibit=true;
#elif CO_GROUP_BENCH == 3
        if (bench.stage==H_SESSION_HOLD && bench.run.phase==HR_HOLD) bench.stop=true;
        else if (probe.state<P_RESTORE) probe_fault(&probe,INTERLOCK,0);
#else
        if (bench.stage==H_HOLD || bench.stage==H_SESSION_HOLD) bench.stop=true;
        else if (probe.state<P_RESTORE) probe_fault(&probe,INTERLOCK,0);
#endif
    }
    uint8_t n=drive_report(&bench,&probe,out);
#if CO_LOCAL_HOME
    out[n++]=bench.run.enabled;
    out[n++]=(permit?1u:0u)|((servo_parking || bench.run.parking || bench.run.servo_request)?2u:0u)|(bench.run.parked?4u:0u);
    out[n++]=(Servo_TorqueReady(SERVO_ID_J7)?1u:0u)|
             (Servo_TorqueReady(SERVO_ID_GRIPPER)?2u:0u);
    out[n++]=group.state;
    out[n++]=group.error;
    out[n++]=servo_park_error;
    const HomeRun *h=&bench.run;
    out[n++]=h->config_bad;out[n++]=h->config_node;
    putle(out+n,h->config_index,2);n+=2;
    out[n++]=h->config_sub;putle(out+n,h->config_value,4);n+=4;
    out[n++]=h->home_error;out[n++]=h->fault_axis;out[n++]=h->fault_phase;
    putle(out+n,h->fault_sw,2);n+=2;putle(out+n,h->fault_age,2);n+=2;
    putle(out+n,(uint32_t)h->fault_actual,4);n+=4;
    putle(out+n,(uint32_t)h->fault_target,4);n+=4;
    putle(out+n,(uint32_t)h->fault_previous,4);n+=4;
    out[n++]=(Servo_IsOnline(SERVO_ID_J7)?1u:0u)|(Servo_IsOnline(SERVO_ID_GRIPPER)?2u:0u);
    putle(out+n,Servo_GetPwmLast(SERVO_ID_J7),2);n+=2;
    putle(out+n,Servo_GetPwmLast(SERVO_ID_GRIPPER),2);n+=2;
    out[n++]=(Servo_TorqueSent(SERVO_ID_J7)?1u:0u)|(Servo_TorqueSent(SERVO_ID_GRIPPER)?2u:0u);
#endif
    taskEXIT_CRITICAL();
    return n;
}
#endif
#if CO_TRAJ_SHADOW
/* PC task and CAN epoch consumer share the same critical-section owner.
 * Never route these bytes to Probe.target, the servo bus or a drive. */
uint8_t port_shadow_receive(uint8_t cmd, const uint8_t *p, uint8_t len,
                            uint8_t *out, uint8_t *size)
{
    taskENTER_CRITICAL();
    *size=0;
    uint8_t result=LOCKED;
    if (cmd==0x3c || (CO_CSP_MODEL && cmd==0x3d) || (probe.state<P_RESTORE && !probe.error &&
        (cmd!=0x34 || probe.state==P_IDLE))) {
        result=shadow_receive(&shadow,cmd,p,len,out,size);
        if (cmd==0x12 && result==OK && probe_active()) probe_fault(&probe,INTERLOCK,0);
    }
    taskEXIT_CRITICAL();
    return result;
}
#endif
#if CO_HOME_WIRE
uint8_t port_wire_page(uint8_t page,uint8_t *out)
{
    taskENTER_CRITICAL();
    uint8_t n=hw_page(&probe,page,out);
    taskEXIT_CRITICAL();
    return n;
}
#endif
uint8_t port_probe_report(uint8_t *out)
{
    taskENTER_CRITICAL();
#if !CO_LOCAL_HOME && (CO_GROUP_BENCH || CO_TRAJ_SHADOW || CO_HOME_WIRE)
    if (probe_active() && ms-probe.keep>=HOLD_KEEP_MS && probe.state<P_RESTORE)
        probe_fault(&probe,TIMEOUT,0);
#endif
    if (!CO_LOCAL_HOME && probe.state<P_RESTORE && !probe.error) probe.keep=ms;
    uint8_t n=probe_pack(&probe,&sync_stats,out);
    taskEXIT_CRITICAL();
    return n;
}
#endif

#if CO_LOCAL_HOME
/* HR_HOLD verifies the six zeros before the J7 park request. */
static void local_park_service(uint32_t now)
{
    const bool online=Servo_IsOnline(SERVO_ID_J7);
    const uint16_t pwm=Servo_GetPwmLast(SERVO_ID_J7);
    const unsigned delta=pwm>J7_CENTER_US?pwm-J7_CENTER_US:J7_CENTER_US-pwm;
    taskENTER_CRITICAL();
    HomeRun *home=&bench.run;
    if(servo_parking && (probe.error || home->start_request ||
                         home->stop_inhibit || !online)){
        if(Servo_Stop(SERVO_ID_J7)){
            servo_parking=false;
            if(!online) servo_park_error=FEEDBACK;
        }
    } else if(servo_parking && (int32_t)(now-park_check)>=0 && delta<=7){
        servo_parking=false;
        home->parked=true;
    } else if(servo_parking && (int32_t)(now-park_deadline)>=0){
        if(Servo_Stop(SERVO_ID_J7)){
            servo_parking=false;
            servo_park_error=TIMEOUT;
        }
    } else if(home->servo_request && !servo_parking && !probe.error){
        home->servo_request=false;
        servo_park_error=0;
        /* Online position feedback is the movement admission and the
         * measured arrival is the success criterion, as in the legacy
         * servo path. PULR ACK is reported separately, not fabricated. */
        if(!online || pwm<SERVO_US_MIN || pwm>SERVO_US_MAX){
            servo_park_error=INTERLOCK;
        } else if(delta<=7){
            home->parked=true;
        } else {
            uint16_t duration=(uint16_t)(delta*5u+200u);
            if(Servo_Move(SERVO_ID_J7,J7_CENTER_US,duration)){
                park_check=now+duration+200u;
                park_deadline=park_check+1500u;
                servo_parking=true;
            } else servo_park_error=BUS;
        }
    }
    taskEXIT_CRITICAL();
}
#endif

static void run(void *arg)
{
    (void)arg;
    configASSERT(HAL_FDCAN_Start(&hfdcan1) == HAL_OK);
    tick_start();
#if CO_LOCAL_HOME
    hr_switch_init(&start_switch,HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)==GPIO_PIN_RESET,ms);
#else
    unsigned held = 0;
#endif
    uint32_t last_telemetry = 0;
    for (;;)
    {
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY), now = ms;
        if (ticks > 1)
            missed_ticks += ticks - 1;
        App_Heartbeat(APP_HB_CAN);
#if CO_LOCAL_HOME
        const bool start_on=HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)==GPIO_PIN_RESET;
        taskENTER_CRITICAL();
        hr_switch_tick(&start_switch,&bench.run,start_on,now);
        permit=start_switch.stable;
#if CO_ROS2
        ros_service(start_on);
#endif
        taskEXIT_CRITICAL();
#else
        if (HAL_GPIO_ReadPin(START_BTN_GPIO_Port, START_BTN_Pin) == GPIO_PIN_RESET)
        {
            if (held < 1000)
                held++;
        }
        else
            held = 0;
        permit = held >= 1000;
#endif
        if (bus_error)
            co_fault(&master, BUS);
        bool testing = group.state==G_SCAN || group.state==G_RUN;
        RxItem item;
        for (unsigned i = 0; i < 64 && xQueueReceive(rx, &item, 0) == pdTRUE; i++)
        {
            Frame f=item.frame;
            if (f.id >= 0x701 && f.id <= 0x706 && f.len == 1)
            {
                unsigned j = f.id - 0x701;
                heartbeat[j] = now;
                heartbeat_state[j] = f.d[0];
                live |= 1u << j;
            }
#if CO_HOME_AUDIT
            taskENTER_CRITICAL();
#if CO_FEEDBACK_AUDIT
            fa_rx(&feedback_audit,&f,now);
#else
            home_audit_rx(&home_audit,&f,now);
#endif
            taskEXIT_CRITICAL();
#endif
            scan_rx(&scan, &f, now);
            if (testing) group_rx(&group,&f,now);
            if (hold.stage != H_IDLE) {
                /* Compare RX SOF against actual SYNC SOF in the same FDCAN clock.
                 * Reject stale PDOs (including those queued before a newer SYNC). */
                taskENTER_CRITICAL();
                uint32_t epoch=sync_stats.events;
                uint16_t delta=(uint16_t)(item.stamp-sync_stats.previous_stamp);
                bool correlated=sync_stats.valid && delta>0 && delta<5000u;
                taskEXIT_CRITICAL();
                hold_rx(&hold,&f,now,correlated?epoch:0);
            }
            else co_rx(&master, &f, now);
        }
        for (unsigned j = 0; j < 6; j++)
            if (now - heartbeat[j] > 2500)
                live &= ~(1u << j);
        uint8_t scan_before = scan.state;
        bool healthy = !bus_error && !rx_lost && !tx_errors && ticks==1 &&
                       preop_mask()==ALL_AXES && master.phase==IDLE;
#if CO_LOCAL_HOME
        if(healthy && group.state==G_IDLE && scan_start(&scan,now))
            group.state=G_SCAN;
#endif
        scan_tick(&scan, now, bus_error != 0 || (testing && (!healthy || group.state==G_FAIL)), port_send);
        if (scan_before == SCAN_RUNNING && scan.state != SCAN_RUNNING) {
            /* Stop a retained read request if CAN automatic retransmission stalls. */
            taskENTER_CRITICAL();
            phase_cancel();
            hfdcan1.Instance->TXBCR = hfdcan1.Instance->TXBRP;
            taskEXIT_CRITICAL();
        }
        if (testing) {
            group_tick(&group,&scan,now,healthy,port_send);
#if CO_PDO_PROBE || CO_GROUP_BENCH
            if (group.state==G_DONE) group_done_ms=now;
#endif
            if (group.state==G_FAIL)
                hfdcan1.Instance->TXBCR=hfdcan1.Instance->TXBRP;
        }
        if (hold.stage != H_IDLE) {
            taskENTER_CRITICAL();
            peak_capture(&peak_trace,&can_trace);
            taskEXIT_CRITICAL();
            if(phase_error) hold_fail(&hold,phase_error);
            if (ticks != 1 || sync_event_lost) {
                if (ticks != 1) hold_fail(&hold,LATE);
                else hold_fail(&hold,FEEDBACK);
            }
            trace_terminal();
            /* Cancel queued traffic before emergency disable voltage. */
            if (hold.stage == H_FAIL && !hold_abort_done) {
                taskENTER_CRITICAL();
                phase_cancel();
                hfdcan1.Instance->TXBCR = hfdcan1.Instance->TXBRP;
                taskEXIT_CRITICAL();
                hold_abort_done = true;
            }
            const uint8_t oldstage=hold.stage;
            hold_tick(&hold,now,permit,live,preop_mask(),heartbeat_state[hold.node-1],
                bus_error!=0,sync_slot.state==SLOT_IDLE && hfdcan1.Instance->TXBRP==0,sync_stats.events,port_send);
            trace_terminal();
            if(hold.stage==H_FAIL && hold.recovery==R_UNCONFIRMED && !recovery_cancelled) {
                taskENTER_CRITICAL();
                phase_cancel();
                hfdcan1.Instance->TXBCR=hfdcan1.Instance->TXBRP;
                taskEXIT_CRITICAL();
                recovery_cancelled=true;
            }
            if (oldstage!=H_FAIL && hold.stage==H_FAIL && hold.error==LATE)
                control_deadline_misses++;
            if (hold.stage==H_FAIL && hold.error==LATE && !control_deadline_misses)
                control_deadline_misses++;
        }
#if CO_LOCAL_HOME
        if(probe.state==P_IDLE && group.state==G_DONE && healthy && hr_valid()){
            taskENTER_CRITICAL();
            if(!hfdcan1.Instance->TXBRP){
                for(unsigned j=0;j<AXES;j++) probe.target[j]=group.position[j];
                drive_start(&bench,&probe,now);
            }
            taskEXIT_CRITICAL();
        }
        local_park_service(now);
#endif
#if CO_PDO_PROBE || CO_GROUP_BENCH
        if (probe_active())
            probe_service(now,ticks==1 && live==ALL_AXES && !rx_lost && !tx_errors);
#endif
#if CO_HOME_AUDIT
        taskENTER_CRITICAL();
#if CO_FEEDBACK_AUDIT
        fa_tick(&feedback_audit,now,feedback_healthy() && ticks==1,
                hfdcan1.Instance->TXBRP==0,feedback_tx);
        if(feedback_audit.state==FA_FAIL && hfdcan1.Instance->TXBRP)
            hfdcan1.Instance->TXBCR=hfdcan1.Instance->TXBRP;
        taskEXIT_CRITICAL();
#else
        if(home_audit.state==HA_RUN || (home_audit.state==HA_DONE && (home_audit.repeatable || home_audit.preflight)))
            home_audit_tick(&home_audit,now,audit_healthy() && ticks==1,hfdcan1.Instance->TXBRP==0,audit_tx);
        if(home_audit.state==HA_FAIL && hfdcan1.Instance->TXBRP)
            hfdcan1.Instance->TXBCR=hfdcan1.Instance->TXBRP;
        taskEXIT_CRITICAL();
        /* CAN owner outranks PcRx. Do not mask IRQs during simulation. */
        hsh_tick(&home_audit,now,ticks==1 && audit_healthy() &&
                 !hfdcan1.Instance->TXBRP,shadow_clock_us);
#endif
#endif
#if LOCKED_RUNTIME
        uint8_t fault=(bus_error || rx_lost || tx_errors) ? BUS : master.error;
        bool diagnostic=false;
#if CO_HOME_WIRE
        taskENTER_CRITICAL();
        diagnostic=probe_active();
        if (probe.error) fault=probe.error;
        taskEXIT_CRITICAL();
#endif
        robot_update(&runtime,&group,now,live,preop_mask(),fault,diagnostic);
#endif
#if CO_ROS2
        const uint16_t period=ros_period;
        uint32_t slots=period?telemetry_due(now,&last_telemetry,period):0;
        if(!period)last_telemetry=now;
#else
        uint32_t slots = telemetry_due(now, &last_telemetry, PERIOD_MS);
#endif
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
static uint8_t admission(void)
{
    return hold_admission(&hold,&scan,ms,CO_HOLD_NODE!=0,permit,live,preop_mask(),
                          bus_error!=0 || phase_error!=0,sync_slot.state==SLOT_IDLE && hfdcan1.Instance->TXBRP==0,
                          master.phase==IDLE && master.error==OK);
}
uint8_t port_cmd(uint8_t job, uint8_t seq, const uint8_t *p, uint8_t len)
{
    uint8_t ret=LOCKED;
    vTaskSuspendAll();
    if (CO_HOLD_NODE && job==TRACK && p && len==5 && !memcmp(p,"HOLD",4) && p[4]==CO_HOLD_NODE) {
        last_start_reason=admission();
        ret=hold_admission_status(last_start_reason);
        if (ret==OK) ret=hold_start(&hold,p[4],seq,ms);
        last_start_status=ret;
    } else if (CO_MOTION_TEST && CO_HOLD_NODE && job==TRACK && p && len==6 &&
               (!memcmp(p,"SESS",4) || !memcmp(p,"CONT",4)) && p[4]==CO_HOLD_NODE && (p[5]==1 || p[5]==255)) {
        last_start_reason=admission();ret=hold_admission_status(last_start_reason);
        if(ret==OK) ret=session_start(&hold,p[4],seq,ms,p[5]==1?1:-1);
        if(ret==OK) hold.continuous=p[0]=='C';
        last_start_status=ret;
    } else if (CO_MOTION_TEST && CO_HOLD_NODE && hold.session && !bus_error && permit &&
               job==TRACK && p && len==5 && p[4]==CO_HOLD_NODE &&
               (!memcmp(p,"NEXT",4) || !memcmp(p,"BRAK",4))) {
        ret=session_action(&hold,p[0]=='B'?SESSION_BRAKE:SESSION_NEXT,seq,ms);
    } else if (CO_MOTION_TEST && CO_HOLD_NODE && job==TRACK && p && len==6 &&
               (!memcmp(p,"MOVE",4) || !memcmp(p,"QUIN",4)) && p[4]==CO_HOLD_NODE && (p[5]==1 || p[5]==255)) {
        last_start_reason=admission();
        ret=hold_admission_status(last_start_reason);
        if(ret==OK) ret=motion_start_profile(&hold,p[4],seq,ms,p[5]==1?1:-1,p[0]=='Q'?PROFILE_QUINTIC:PROFILE_LINEAR);
        last_start_status=ret;
    } else if (CO_HOLD_NODE && job==KEEP && !len)
        ret=hold_keep(&hold,seq,ms);
    else if (CO_MOTION_TEST && CO_HOLD_NODE && hold.session && !len && (job==STOP || job==OFF))
        ret=session_action(&hold,job==STOP?SESSION_STOP:SESSION_OFF,seq,ms);
    else if (CO_HOLD_NODE && job==STOP && !len && hold_active(&hold)) {
        hold.stop=true;
        ret=OK;
    }
    xTaskResumeAll();
    return ret;
}

uint8_t port_scan_start(void)
{
    vTaskSuspendAll();
    uint8_t ret = CO_HOME_AUDIT || hold.stage != H_IDLE ? LOCKED :
                  master.phase != IDLE || bus_error ? BUS :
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

uint8_t port_hold_report(uint8_t *out)
{
    uint8_t *p=out;
    vTaskSuspendAll();
    *p++=CO_HOLD_NODE; *p++=hold.stage; *p++=hold.error; *p++=hold.node;
    putle(p,(uint32_t)hold.ref,4); p+=4;
    putle(p,hold.hold_cycles,4); p+=4;
    putle(p,hold.cycles,4); p+=4;
    *p++=hold.emergency_attempted; *p++=hold.emergency_queued;
    *p++=hold.node?heartbeat_state[hold.node-1]:0;
    *p++=hold.seen;
    *p++=hold.guard_mask; *p++=hold.guard_fault_node;
    putle(p,hold.guard_reads,4); p+=4;
    for(unsigned j=0;j<AXES;j++) *p++=heartbeat_state[j];
    for(unsigned j=0;j<AXES;j++) {putle(p,hold.guard_sw[j],2);p+=2;}
    for(unsigned j=0;j<AXES;j++) {
        putle(p,(hold.guard_mask&(1u<<j))?ms-hold.guard_at[j]:UINT32_MAX,4);p+=4;
    }
    /* Append 12 bytes to the v0.1.3a status; C0 layout unchanged. */
    *p++=scan.state; *p++=scan.pending;
    putle(p,scan_ok_count(&scan),2);p+=2;
    *p++=admission(); *p++=last_start_reason; *p++=last_start_status;
    *p++=permit; *p++=live; *p++=preop_mask();
    *p++=sync_slot.state==SLOT_IDLE && hfdcan1.Instance->TXBRP==0;
    *p++=bus_error!=0;
    *p++=CO_MOTION_TEST; *p++=(uint8_t)hold.direction;
    putle(p,hold.peak_tracking,4);p+=4;
    *p++=hold.recovery;*p++=hold.recovery_sw_valid;
    putle(p,hold.recovery_sw,2);p+=2;
    putle(p,hold.peak_delta,4);p+=4;
    *p++=hold.profile;
    xTaskResumeAll();
    return (uint8_t)(p-out);
}

/* Read-only terminal/diagnostic snapshot. 0x08 and C0 layouts unchanged. */
uint8_t port_post_report(uint8_t *out)
{
    uint8_t *p=out;
    vTaskSuspendAll();
    *p++=hold.profile_complete; *p++=hold.disabled_observed; *p++=hold.release_warning;
    *p++=hold.post_samples; *p++=hold.post_stable;
    putle(p,(uint32_t)hold.pre_disable_q,4);p+=4;
    putle(p,(uint32_t)hold.released_q,4);p+=4;
    putle(p,hold.post_peak_drift,4);p+=4;
    putle(p,hold.post_peak_step,4);p+=4;
    putle(p,hold.post_travel,4);p+=4;
    putle(p,hold.post_peak_velocity,4);p+=4;
    xTaskResumeAll();
    return (uint8_t)(p-out);
}
uint8_t port_session_report(uint8_t *out)
{
    uint8_t *p=out;
    taskENTER_CRITICAL();
    *p++=hold.session;*p++=hold.session_completed;*p++=hold.session_holds;
    *p++=hold.session_stopped;*p++=hold.session_off;
    putle(p,hold.session_hold_cycles,2);p+=2;
    const uint32_t vals[]={hold.session_total_hold,hold.session_peak_hold_error,
        active_sync_min,active_sync_max,active_sync_periods,
        transition_sync_us,passive_sync_min,passive_sync_max,passive_sync_periods};
    for(unsigned i=0;i<sizeof vals/sizeof vals[0];i++,p+=4) putle(p,vals[i],4);
    taskEXIT_CRITICAL();
    return (uint8_t)(p-out);
}
uint8_t port_phase_report(uint8_t *out)
{
    uint8_t *p=out;
    taskENTER_CRITICAL();
    *p++=phase_error;
    const uint32_t vals[]={SYNC_PHASE_US,slot_count,slot_misses,slot_late_max_us,
        rpdo_count,rpdo_gap_count,rpdo_gap_min_us,rpdo_gap_max_us,
        last_paired_rpdo_stamp,last_paired_sync_stamp};
    for(unsigned i=0;i<sizeof vals/sizeof vals[0];i++,p+=4) putle(p,vals[i],4);
    taskEXIT_CRITICAL();
    return (uint8_t)(p-out);
}
/* Only frozen terminal history; no extra UART traffic during motion.
 * Four records (84 bytes max) fit pc_link's 96-byte reply buffer. */
static uint8_t trace_page(const CanTrace *source,uint8_t page,uint8_t *out)
{
    if(!source->frozen) return 0;
    unsigned first=(unsigned)page*CAN_TRACE_PAGE;
    if(first>=source->count) return 0;
    uint8_t *p=out;
    unsigned n=source->count-first;
    if(n>CAN_TRACE_PAGE) n=CAN_TRACE_PAGE;
    *p++=1;*p++=source->count;*p++=page;*p++=(uint8_t)n;
    for(unsigned i=0;i<n;i++) {
        const CanTraceRecord *r=can_trace_at(source,first+i);
        putle(p,r->tim2_us,4);p+=4;putle(p,r->cycle,4);p+=4;
        putle(p,r->aux,4);p+=4;putle(p,r->id,2);p+=2;
        putle(p,r->stamp,2);p+=2;putle(p,r->can_now,2);p+=2;
        *p++=r->kind;*p++=r->detail;
    }
    return (uint8_t)(p-out);
}
uint8_t port_trace_page(uint8_t page,uint8_t *out)
{
    if(!can_trace.frozen || (hold.stage!=H_DONE && hold.stage!=H_FAIL)) return 0;
    const CanTrace *source=(page&0x80u)?&peak_trace.history:&can_trace;
    return trace_page(source,page&0x7fu,out);
}
#if CO_CSP_MODEL
uint8_t port_probe_trace_page(uint8_t page,uint8_t *out)
{
    taskENTER_CRITICAL();
    uint8_t n=0;
    if (probe.state==P_DONE || probe.state==P_FAIL)
        n=trace_page(&probe_trace,page,out);
    taskEXIT_CRITICAL();
    return n;
}
#endif
_Static_assert(CAN_TRACE_HEADER_BYTES+CAN_TRACE_PAGE*CAN_TRACE_RECORD_BYTES<=96,
               "trace page reply size");

uint8_t port_report(uint8_t *p)
{
    uint8_t *start = p;
    taskENTER_CRITICAL();
    /* Hold has separate ownership; expose its state in the legacy C0 layout. */
    if (hold.stage != H_IDLE) {
        master.phase = hold.stage==H_FAIL?FAULT:hold.stage==H_DONE?IDLE:
            hold.stage==H_SESSION_HOLD?HOLD:hold.stage==H_HOLD?(hold.direction?RUN:HOLD):hold.stage>=H_DISABLE?DISARM:SETUP;
        master.error=hold.error;master.mode=8;master.mask=1u<<(hold.node-1);
        master.node=hold.node;master.step=hold.stage;master.cycles=hold.cycles;
        master.abort_code=hold.abort_code;master.index=hold.index;master.sub=hold.sub;master.seq=hold.seq;
        master.a[hold.node-1]=(Axis){.actual=hold.position,.velocity=hold.velocity,.ref=hold_target(&hold),
            .sw=hold.sw,.emcy=hold.emcy,.mode=hold.mode};
        for(unsigned j=0;j<AXES;j++) if(j!=hold.node-1u)
            master.a[j]=(Axis){.sw=hold.guard_sw[j]};
        master.seen1=(hold.seen&1)?master.mask:0;
        master.seen2=(hold.seen&2)?master.mask:0;
    }
#if CO_LOCAL_HOME
    if(probe.state!=P_IDLE || group.state==G_FAIL){
        *p++=(probe.error || group.error || bench.run.home_error)?FAULT:bench.stage!=H_SESSION_HOLD?SETUP:
             bench.run.phase==HR_IDLE || bench.run.phase==HR_HOLD?HOLD:RUN;
        *p++=probe.error?probe.error:group.error?group.error:bench.run.home_error;
        *p++=CSP;
        *p++=bench.run.enabled;
        *p++=bench.run.axis+1;
        *p++=bench.run.phase;
        *p++=0;
        *p++=permit;
        putle(p,probe.cycles,4);p+=4;
        putle(p,0,4);p+=4;
        for(unsigned j=0;j<AXES;j++){
            putle(p,(uint32_t)probe.actual[j],4);p+=4;
            putle(p,(uint32_t)probe.velocity[j],4);p+=4;
            putle(p,probe.sw[j],2);p+=2;
            putle(p,0,2);p+=2;
        }
        putle(p,probe.fault_id,2);p+=2;
        *p++=bench.run.homed;
        *p++=0;
        *p++=probe.rx1;
        *p++=probe.rx2;
        *p++=live;
        taskEXIT_CRITICAL();
        return (uint8_t)(p-start);
    }
#endif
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
    *p++ = (CO_HOLD_NODE ? 0x80 : 0) | live;
    taskEXIT_CRITICAL();
    return (uint8_t)(p - start);
}
void port_init(void)
{
    rx = xQueueCreate(64, sizeof(RxItem));
    configASSERT(rx);
    FDCAN_FilterTypeDef filter = {.IdType = FDCAN_STANDARD_ID,
                                  .FilterType = FDCAN_FILTER_RANGE,
                                  .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
                                  .FilterID1 = (CO_HOLD_NODE || CO_PDO_PROBE || CO_GROUP_BENCH || CO_HOME_AUDIT) ? 0 : 0x81,
                                  .FilterID2 = CO_HOME_AUDIT ? 0x7ff : 0x706};
    configASSERT(HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) == HAL_OK);
    configASSERT(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                              FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK);
    configASSERT(HAL_FDCAN_ConfigTimestampCounter(&hfdcan1, FDCAN_TIMESTAMP_PRESC_1) == HAL_OK);
    configASSERT(HAL_FDCAN_EnableTimestampCounter(&hfdcan1, FDCAN_TIMESTAMP_INTERNAL) == HAL_OK);
    configASSERT(HAL_FDCAN_ActivateNotification(&hfdcan1,
                                                FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                                    FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                                    FDCAN_IT_BUS_OFF |
                                                    FDCAN_IT_TX_EVT_FIFO_NEW_DATA |
                                                    FDCAN_IT_TX_EVT_FIFO_ELT_LOST,
                                                0) == HAL_OK);
    configASSERT(xTaskCreate(run, "canopen", 768, NULL, 40, &owner) == pdPASS);
    App_TrackTask(owner);
}


uint8_t port_group_start(void)
{
#if CO_LOCAL_HOME
    return LOCKED;
#else
    vTaskSuspendAll();
    uint8_t result = LOCKED;
#if CO_GROUP_BENCH || CO_HOME_WIRE
    if (HAL_GPIO_ReadPin(START_BTN_GPIO_Port,START_BTN_Pin)!=GPIO_PIN_SET) {
        xTaskResumeAll();
        return INTERLOCK;
    }
#endif
    if (!CO_HOME_AUDIT && !CO_HOLD_NODE && !CO_MOTION_TEST && hold.stage==H_IDLE &&
        master.phase==IDLE && !bus_error && !rx_lost && !tx_errors &&
        preop_mask()==ALL_AXES && group.state==G_IDLE && scan_start(&scan,ms)) {
#if CO_GROUP_BENCH
        crc_at_start=PcLink_CrcErrors();
#endif
        group.state=G_SCAN;
        result=OK;
    }
    xTaskResumeAll();
    return result;
#endif
}

uint8_t port_robot_page(uint8_t page, uint8_t *out)
{
#if LOCKED_RUNTIME
    vTaskSuspendAll();
    uint8_t n;
#if CO_FEEDBACK_WINDOW
    /* Terminal trace is immutable. No new periodic work or CAN traffic.
     * Only expose a completed successful disabled observation. */
    if(page>=7 && probe.state==P_DONE && !probe.error && probe.restored &&
       probe.wire.characterize==2 && probe.paired==FQ_EPOCHS &&
       probe.cycles==FQ_EPOCHS)
        n=robot_readiness_page(&runtime,ms,page,&probe.wire.qualification,out);
    else
#endif
        n=robot_page(&runtime,ms,page,out);
    xTaskResumeAll();
    return n;
#else
    (void)page;
    (void)out;
    return 0;
#endif
}

uint8_t port_group_report(uint8_t *out)
{
    vTaskSuspendAll();
    uint8_t n=group_report(&group,out);
    xTaskResumeAll();
    return n;
}
