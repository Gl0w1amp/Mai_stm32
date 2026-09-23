#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static const char *timer_name = "";
static uint32_t tick;
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d [%s tick=0x%08lX]: %s\n",__LINE__,timer_name,(unsigned long)tick,#x); return 1; } } while(0)

/* Same contract as critical_section.h: exit unmasks only if enter found IRQs
 * unmasked, so nesting inside an outer critical section must stay masked. */
static int irq_masked,cs_enters,cs_exits,unmasked_tick_reads,preempt_count;
static void (*preempt_hook)(void);
static uint32_t critical_section_enter(void) { uint32_t primask=(uint32_t)irq_masked; irq_masked=1; cs_enters++; return primask; }
static void critical_section_exit(uint32_t primask) { cs_exits++; if(primask==0u) irq_masked=0; }
/* Another task can only run while IRQs are unmasked: a tick read outside the
 * critical section is where the one-shot preempt_hook gets to interleave. */
static uint32_t HAL_GetTick(void) {
    uint32_t now=tick;
    if(!irq_masked) {
        unmasked_tick_reads++;
        if(preempt_hook) { void (*hook)(void)=preempt_hook; preempt_hook=NULL; preempt_count++; hook(); }
    }
    return now;
}
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
enum { SERIAL_CMD_BENCHMARK=0x22, SERIAL_CMD_BENCHMARK_EVENT=0x23, SERIAL_CMD_BENCHMARK_HID_EVENT=0x24 };
static int replies; static uint8_t reply_cmd,reply_len;
static void serial_send_benchmark_reply(uint8_t cmd,const uint8_t *payload,uint8_t payload_len,uint64_t dispatch_cycles) {
    (void)payload; (void)dispatch_cycles; replies++; reply_cmd=cmd; reply_len=payload_len;
}
/* FIRMWARE_MODULE */
typedef struct { const char *name; void (*arm)(void); uint8_t (*active)(void); uint32_t hold; } deadline_timer_t;
static void quiet_arm(void) { benchmark_quiet_arm(BENCHMARK_QUIET_PERIOD_MS); }
static const deadline_timer_t timers[] = {
    {"benchmark_quiet",quiet_arm,benchmark_quiet_active,BENCHMARK_QUIET_PERIOD_MS},
    {"heart_beat",heart_beat_refresh,heart_beat_active,HEART_BEAT_HOLD_MS},
#ifdef HAVE_HEART_BEAT_CDC
    /* cases 30..36: the hold refreshed only by a heartbeat on the COM port */
    {"heart_beat_cdc",heart_beat_cdc_refresh,heart_beat_cdc_active,HEART_BEAT_HOLD_MS},
#endif
};
static const deadline_timer_t *polled;
static uint8_t polled_result;
static void poll_from_other_task(void) { polled_result=polled->active(); }

static int timer_case(const deadline_timer_t *t,int test) {
    uint32_t hold=t->hold,deadline;
    timer_name=t->name;
    if(test==0) {
        /* Never armed: 0x80000001.. is where (int32_t)(0 - now) turns positive;
         * the second half of the list is the next 49.7-day tick epoch. */
        static const uint32_t probes[]={0u,1u,0x7FFFFF00u,0x7FFFFFFFu,0x80000000u,0x80000001u,0x80000600u,
            0xFFFFFFF0u,0xFFFFFFFFu,0u,0x10u,0x7FFFFF00u,0x80000600u,0xFFFFFFFFu};
        for(size_t i=0;i<sizeof(probes)/sizeof(probes[0]);i++) { tick=probes[i]; CHECK(t->active()==0u); }
    } else if(test==1) {
        tick=1000u; t->arm(); CHECK(t->active()==1u);
        tick=1000u+hold-1u; CHECK(t->active()==1u);
        tick=1000u+hold; CHECK(t->active()==0u);
        tick=1001u+hold; CHECK(t->active()==0u);
        /* expiry first observed late */
        tick=5000u; t->arm(); tick=5000u+hold+7u; CHECK(t->active()==0u);
    } else if(test==2) {
        tick=0xFFFFFFF0u; t->arm(); deadline=tick+hold; CHECK(deadline<tick);
        CHECK(t->active()==1u);
        tick=0xFFFFFFFFu; CHECK(t->active()==1u);
        tick=0u; CHECK(t->active()==1u);
        tick=deadline-1u; CHECK(t->active()==1u);
        tick=deadline; CHECK(t->active()==0u);
        tick=deadline+1u; CHECK(t->active()==0u);
    } else if(test==3) {
        /* The last offsets run past 2^32: a whole further tick epoch. */
        static const uint32_t later[]={1u,0x7FFFFFFFu,0x80000000u,0x80000001u,0x80000600u,0xC0000000u,
            0xFFFFFFFFu,0u,0x80000001u,0xFFFFFFFFu};
        for(int wrap=0;wrap<2;wrap++) {
            tick=wrap?0xFFFFFFF0u:1000u; t->arm(); deadline=tick+hold;
            tick=deadline; CHECK(t->active()==0u);
            for(size_t i=0;i<sizeof(later)/sizeof(later[0]);i++) { tick=deadline+later[i]; CHECK(t->active()==0u); }
        }
    } else if(test==4) {
        tick=1000u; t->arm(); tick=1000u+hold; CHECK(t->active()==0u);
        tick=0x90000000u; CHECK(t->active()==0u);
        t->arm(); CHECK(t->active()==1u);
        tick+=hold-1u; CHECK(t->active()==1u);
        tick+=1u; CHECK(t->active()==0u);
        /* refresh while active extends the hold */
        tick=0x90001000u; t->arm(); tick+=hold-1u; CHECK(t->active()==1u);
        t->arm(); tick+=hold-1u; CHECK(t->active()==1u);
        tick+=1u; CHECK(t->active()==0u);
        /* re-arm in the same tick the expiry was observed */
        t->arm(); CHECK(t->active()==1u);
    } else if(test==5) {
        tick=1000u; CHECK(t->active()==0u); CHECK(cs_enters==cs_exits && !irq_masked);
        cs_enters=cs_exits=0; t->arm(); CHECK(cs_enters>0 && cs_enters==cs_exits && !irq_masked);
        cs_enters=cs_exits=0; CHECK(t->active()==1u); CHECK(cs_enters>0 && cs_enters==cs_exits && !irq_masked);
        tick+=hold; cs_enters=cs_exits=0; CHECK(t->active()==0u); CHECK(cs_enters>0 && cs_enters==cs_exits && !irq_masked);
        CHECK(unmasked_tick_reads==0);
        /* nested in a caller's critical section: must not unmask it */
        irq_masked=1; t->arm(); CHECK(irq_masked==1);
        CHECK(t->active()==1u); CHECK(irq_masked==1);
        tick+=hold; CHECK(t->active()==0u); CHECK(irq_masked==1);
        CHECK(cs_enters==cs_exits);
    } else if(test==6) {
        /* Armed, expired, not yet observed. A refresh that interleaves with
         * the expiry decision must survive it... */
        tick=1000u; t->arm(); tick=1000u+hold+5u;
        preempt_hook=t->arm;
        polled_result=t->active();
        CHECK(preempt_count!=0 || polled_result==0u);
        if(preempt_count==0) t->arm();
        preempt_hook=NULL;
        CHECK(t->active()==1u);
        tick+=hold-1u; CHECK(t->active()==1u);
        tick+=1u; CHECK(t->active()==0u);
        /* ...and so must a refresh that the polling task preempts half-way. */
        tick=9000u; t->arm(); tick=9000u+hold+5u;
        polled=t; preempt_hook=poll_from_other_task; preempt_count=0;
        t->arm(); preempt_hook=NULL;
        CHECK(t->active()==1u);
        tick+=hold; CHECK(t->active()==0u);
    } else {
        return 2;
    }
    return 0;
}

static void put_le32(uint8_t *dst,uint32_t v) { for(int i=0;i<4;i++) dst[i]=(uint8_t)(v>>(8*i)); }

static int handler_case(int test) {
    uint8_t frame[64]={0xFF};
    serial_command_context_t ctx={frame,0,0};
    timer_name="handlers";
    if(test==0) {
        frame[1]=SERIAL_CMD_BENCHMARK; frame[2]=4; ctx.len=8;
        tick=5000u; handle_serial_cmd_benchmark(&ctx);
        CHECK(replies==1 && reply_cmd==SERIAL_CMD_BENCHMARK && reply_len==4);
        tick=5000u+BENCHMARK_QUIET_PERIOD_MS-1u; CHECK(benchmark_quiet_active()==1u);
        tick=5000u+BENCHMARK_QUIET_PERIOD_MS; CHECK(benchmark_quiet_active()==0u);
        /* rejected frames (oversize payload, truncated) do not arm */
        frame[2]=BENCHMARK_MAX_PAYLOAD+1; ctx.len=63; tick=9000u; handle_serial_cmd_benchmark(&ctx);
        frame[2]=4; ctx.len=7; handle_serial_cmd_benchmark(&ctx);
        CHECK(replies==1 && benchmark_quiet_active()==0u);
    } else if(test==1 || test==2) {
        void (*handler)(const serial_command_context_t *)=(test==1)?handle_serial_cmd_benchmark_event:handle_serial_cmd_benchmark_hid_event;
        uint8_t transport=(test==1)?1u:2u;
        int expect_replies=(test==1)?0:1;
        frame[1]=(test==1)?SERIAL_CMD_BENCHMARK_EVENT:SERIAL_CMD_BENCHMARK_HID_EVENT;
        frame[2]=BENCHMARK_EVENT_PAYLOAD; ctx.len=12;
        put_le32(frame+3,0x11223344u); put_le32(frame+7,50u);
        tick=5000u; handler(&ctx);
        CHECK(benchmark_event_pending==1u && benchmark_event_transport==transport);
        CHECK(benchmark_event_sequence==0x11223344u && benchmark_event_due_ms==5050u);
        CHECK(replies==expect_replies);
        tick=5050u+BENCHMARK_QUIET_PERIOD_MS-1u; CHECK(benchmark_quiet_active()==1u);
        tick=5050u+BENCHMARK_QUIET_PERIOD_MS; CHECK(benchmark_quiet_active()==0u);
        /* delay 0 selects the default delay */
        put_le32(frame+7,0u); tick=7000u; handler(&ctx);
        CHECK(benchmark_event_due_ms==7000u+BENCHMARK_EVENT_DELAY_MS_DEFAULT);
        tick=7000u+BENCHMARK_EVENT_DELAY_MS_DEFAULT+BENCHMARK_QUIET_PERIOD_MS-1u; CHECK(benchmark_quiet_active()==1u);
        tick+=1u; CHECK(benchmark_quiet_active()==0u);
        /* quiet period spanning the tick wrap */
        put_le32(frame+7,50u); tick=0xFFFFFFE0u; handler(&ctx);
        CHECK(benchmark_event_due_ms==0x12u);
        tick=0x12u+BENCHMARK_QUIET_PERIOD_MS-1u; CHECK(benchmark_quiet_active()==1u);
        tick+=1u; CHECK(benchmark_quiet_active()==0u);
        /* wrong payload length is ignored */
        benchmark_event_pending=0u; frame[2]=BENCHMARK_EVENT_PAYLOAD-1u; tick=20000u; handler(&ctx);
        CHECK(benchmark_event_pending==0u && benchmark_quiet_active()==0u);
    } else {
        return 2;
    }
    return 0;
}

int main(int argc,char **argv) {
    int test=(argc>1)?atoi(argv[1]):-1,result;
    if(test>=0 && test<20) result=timer_case(&timers[test/10],test%10);
#ifdef HAVE_HEART_BEAT_CDC
    else if(test>=30 && test<40) result=timer_case(&timers[2],test%10);
#endif
    else if(test>=20) result=handler_case(test-20);
    else result=2;
    if(result==2) fprintf(stderr,"unknown case %d\n",test);
    return result;
}
