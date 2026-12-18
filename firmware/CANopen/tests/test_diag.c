#include "telemetry_diag.h"
#include "sync_slot.h"
#include "can_trace.h"
#include <assert.h>
#include <stdio.h>

static void test_fixed_phase(void)
{
    SyncSlot slot={0};SyncStats stats={0};uint32_t gap;
    /* Same TX-event phase for active and passive cycles. Include TIM2 and
     * FDCAN timestamp rollover and message marker wrap. */
    uint32_t anchor=UINT32_MAX-5000u;
    uint16_t stamp=65000;
    for(uint32_t n=254;n<260;n++) {
        bool rpdo=n<257;
        assert(slot_arm(&slot,anchor+44,anchor,n,rpdo));
        assert(slot.due==anchor+700 && slot.marker==(uint8_t)n);
        assert(!slot_arm(&slot,anchor+45,anchor,n+1,rpdo));
        if(rpdo) {
            assert(!slot_rpdo(&slot,(uint8_t)(n+1),stamp-320));
            assert(slot_rpdo(&slot,(uint8_t)n,(uint16_t)(stamp-320)));
            assert(!slot_rpdo(&slot,(uint8_t)n,stamp));
        } else assert(!slot_rpdo(&slot,(uint8_t)n,stamp));
        assert(slot_release(&slot,anchor+700,true)==SLOT_OK);
        assert(!slot_complete(&slot,(uint8_t)(n+1),stamp,&gap));
        assert(slot_complete(&slot,(uint8_t)n,stamp,&gap));
        assert(gap==(rpdo?640:0));
        sync_observe(&stats,stamp,anchor+800);
        anchor+=10000;stamp=(uint16_t)(stamp+5000);
    }
    assert(stats.periods==5 && stats.min_us==10000 && stats.max_us==10000);
    assert(!slot_arm(&slot,anchor+351,anchor,260,true));
    assert(!slot_arm(&slot,anchor+651,anchor,260,false));
    assert(!slot_arm(&slot,anchor+701,anchor,260,false));
    assert(slot_arm(&slot,anchor+50,anchor,260,true));
    assert(slot_release(&slot,anchor+700,true)==SLOT_MISSING);
    assert(slot_rpdo(&slot,4,100));
    assert(slot_release(&slot,anchor+700,false)==SLOT_MISSING);
    assert(slot_release(&slot,anchor+699,true)==SLOT_LATE);
    assert(slot_release(&slot,anchor+751,true)==SLOT_LATE);
    slot_cancel(&slot);assert(slot_release(&slot,anchor+700,true)==SLOT_BAD_EVENT);
    assert(!slot_complete(&slot,4,500,&gap));
    assert(slot_arm(&slot,anchor+650,anchor,260,false));
    assert(slot_release(&slot,anchor+750,true)==SLOT_OK);
    slot_cancel(&slot);assert(!slot_complete(&slot,4,500,&gap));
    assert(slot_arm(&slot,UINT32_MAX-290,UINT32_MAX-300,261,true));
    assert(slot.due==399);
    assert(slot_rpdo(&slot,5,65500));
    assert(slot_release(&slot,399,true)==SLOT_OK);
    assert(slot_complete(&slot,5,284,&gap) && gap==640);
    puts("PASS fixed-phase slot: active/passive timing, actual RPDO gap, wraps, stale/duplicate markers, missing TX, late/busy/cancel");
}
static void test_trace(void)
{
    CanTrace t={0};
    assert(!can_trace_at(&t,0));
    for(unsigned i=0;i<2*CAN_TRACE_CAP+3;i++) {
        CanTraceRecord r={.cycle=i,.stamp=(uint16_t)(65530u+i),
                          .tim2_us=UINT32_MAX-10u+i,.id=0x701,.kind=CT_RX};
        can_trace_add(&t,r);
    }
    assert(t.count==CAN_TRACE_CAP);
    assert(can_trace_at(&t,0)->cycle==CAN_TRACE_CAP+3);
    assert(can_trace_at(&t,CAN_TRACE_CAP-1)->cycle==2*CAN_TRACE_CAP+2);
    assert(!can_trace_at(&t,CAN_TRACE_CAP));
    /* Fault followed by RX FIFO service then owner terminal freeze. */
    can_trace_add(&t,(CanTraceRecord){.kind=CT_FAULT,.detail=12,.aux=CTO_PERIOD});
    can_trace_add(&t,(CanTraceRecord){.kind=CT_RX,.id=0x705,.stamp=65500});
    can_trace_add(&t,(CanTraceRecord){.kind=CT_TERMINAL,.detail=12,.aux=25});
    can_trace_freeze(&t);
    can_trace_add(&t,(CanTraceRecord){.kind=CT_REQUEST,.id=0x601});
    assert(can_trace_at(&t,CAN_TRACE_CAP-3)->kind==CT_FAULT);
    assert(can_trace_at(&t,CAN_TRACE_CAP-2)->id==0x705);
    assert(can_trace_at(&t,CAN_TRACE_CAP-1)->kind==CT_TERMINAL);
    puts("PASS CAN trace: history wrap, fault, pending RX, immutable terminal pages");
}
int main(void)
{
    uint32_t last = 0;
    assert(telemetry_due(9, &last, 10) == 0);
    assert(telemetry_due(11, &last, 10) == 1 && last == 10);
    assert(telemetry_due(43, &last, 10) == 3 && last == 40);
    assert(telemetry_due(43, &last, 10) == 0);
    last = UINT32_MAX - 4;
    assert(telemetry_due(5, &last, 10) == 1 && last == 5);
    SyncStats s = {0};
    sync_observe(&s, 65000, UINT32_MAX - 4999);
    sync_observe(&s, (uint16_t)(65000 + 5000), 5000);
    assert(s.events == 2 && s.periods == 1 && s.min_us == 10000 && s.max_us == 10000);
    sync_observe(&s, (uint16_t)(65000 + 10010), 15020);
    assert(s.periods == 2 && s.max_us == 10020 && s.sum_us == 20020);
    sync_observe(&s, 500, 200000);
    assert(s.excluded == 1 && s.periods == 2);
    s.valid = false;
    sync_observe(&s, 5500, 210000);
    assert(s.periods == 2);
    test_fixed_phase();
    test_trace();
    PeakTrace p={0};
    CanTrace live={0};
    peak_select(&p,2,10000);
    peak_capture(&p,&live);
    assert(p.cycle==2 && p.history.frozen);
    can_trace_add(&live,(CanTraceRecord){.cycle=100,.kind=CT_TX_EVENT,.id=128});
    peak_select(&p,100,10072);
    can_trace_add(&live,(CanTraceRecord){.kind=CT_RX,.id=0x704});
    peak_capture(&p,&live);
    for(unsigned i=0;i<200;i++) can_trace_add(&live,(CanTraceRecord){.kind=CT_RX});
    peak_select(&p,101,9930);
    peak_select(&p,102,9928);
    peak_capture(&p,&live);
    assert(p.cycle==100 && p.period==10072 && p.history.count==3);
    assert(can_trace_at(&p.history,1)->id==0x704);
    assert(can_trace_at(&p.history,2)->kind==CT_PEAK);
    peak_select(&p,800,10114);
    peak_capture(&p,&live);
    assert(p.period==10114 && can_trace_at(&p.history,47)->cycle==800);
    puts("PASS peak jitter history: 10072/9930, tie, overwrite protection and LATE");
    puts("PASS diagnostic scheduler, rollover, SYNC period and long-gap exclusion");
}
