/* Called after all twelve TPDOs in the full 1000-cycle probe exercise. */
static void test_window(Probe *p,uint32_t tick,uint16_t stamp,SyncStats *stats)
{
    unsigned before=writes;
    probe_tick(p,tick+6,0,true,true,send_frame);
    if(p->cycles>941 || (p->cycles-1)%20){assert(writes==before);return;}
    unsigned k=(p->cycles-1)/20;
    const unsigned index[]={0x6040,0x6060,0x6061,0x6098,0x6081,0x6083,0x6084,0x603f};
    const unsigned width[]={2,1,1,1,4,4,4,2};
    const unsigned value[]={0,8,8,252,1000,1000,1000,0};
    unsigned slot=k/6;
    assert(writes==before+1 && last.id==0x601+k%6 && last.d[0]==0x40 &&
           getle(last.d+1,2)==index[slot] && !last.d[3] && !getle(last.d+4,4));
    /* Simulate the hardware gate at queue time (before queued increments). */
    Probe gate=*p;
    gate.wire.queued--;
    Frame write=last;
    write.d[0]=0x2f;
    assert(!hw_allow_tx(&gate,&write,true,marker,stamp+1850));
    assert(!hw_allow_tx(&gate,&last,true,marker,stamp+1300));
    assert(hw_allow_tx(&gate,&last,true,marker,stamp+1850));
    p->wire.queue_age=gate.wire.queue_age;
    Frame f=last;
    f.id-=0x80;
    f.d[0]=0x43+4*(4-width[slot]);
    putle(f.d+4,value[slot],width[slot]);
    uint16_t tx=stamp+1900,rx=stamp+2200;
    Probe bad=*p;
    probe_rx(&bad,&f,rx);
    assert(bad.error==SEQUENCE);
    bad=*p;
    probe_event(&bad,last.id,8,marker,stamp+1800,0,stats,send_frame);
    assert(bad.error==LATE);
    probe_event(p,last.id,8,marker,tx,0,stats,send_frame);
    assert(!p->error);
    bad=*p;
    probe_event(&bad,last.id,8,marker,tx,0,stats,send_frame);
    assert(bad.error==SEQUENCE);
    bad=*p;
    probe_tick(&bad,tick+10,0,true,true,send_frame);
    assert(bad.error==TIMEOUT && bad.cycles==p->cycles);
    bad=*p;
    probe_rx(&bad,&f,tx);
    assert(bad.error==LATE);
    bad=*p;
    probe_rx(&bad,&f,stamp+3900);
    assert(bad.error==LATE);
    for(unsigned i=0;i<7;i++){
        bad=*p;
        Frame corrupt=f;
        switch(i){
        case 0: corrupt.id=0x581+(k+1)%6;break;
        case 1: corrupt.d[1]++;break;
        case 2: corrupt.d[3]++;break;
        case 3: corrupt.len--;break;
        case 4: corrupt.d[0]^=4;break;
        case 5: corrupt.d[0]=0x80;putle(corrupt.d+4,0x06020000,4);break;
        case 6: putle(corrupt.d+4,value[slot]?0:1,4);break;
        }
        probe_rx(&bad,&corrupt,rx);
        assert(bad.error);
        if(i==5) assert(bad.error==SDO_ABORT && bad.wire.abort_code==0x06020000);
    }
    probe_rx(p,&f,rx);
    assert(!p->error && p->wire.replies==k+1);
    bad=*p;
    probe_rx(&bad,&f,rx+50);
    assert(bad.error==SEQUENCE);
    if(!k){
        Frame saved=last;
        uint8_t tag=marker;
        for(unsigned i=0;i<7;i++) probe_tick(&bad,tick+7+i,0,true,true,send_frame);
        assert(bad.state==P_PREOP && last.d[0]==0x80);
        heartbeats(&bad,127);
        probe_tick(&bad,tick+14,0,true,true,send_frame);
        assert(bad.state==P_FAIL && bad.restored && bad.error==SEQUENCE);
        last=saved;
        marker=tag;
    }
}
