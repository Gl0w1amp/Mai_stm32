#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); return 1; } } while(0)
#define CAPSENSE_CHANNEL_COUNT 34
#define CAPSENSE_UART_FRAME_SIZE 70
#define CAPSENSE_UART_STREAM_BUFFER_SIZE 512
/* The runner passes the real value from capsense_internal.h as a -D define; the
 * fallback only serves a revision (FW_TEST_REV) that predates the constant. */
#ifndef CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES
#define CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES 8
#endif
#define LOCK CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES
typedef int DMA_HandleTypeDef;
static uint8_t capsense_protocol_version, capsense_protocol1_confirm_count;
static uint8_t capsense_protocol2_confirm_count, capsense_checksum_last;
static uint8_t capsense_legacy_payload_offset, capsense_data_ready;
static uint8_t capsense_ambiguous_streak, capsense_ambiguous_last_sum, capsense_ambiguous_forms;
static uint8_t capsense_ambiguous_prev_sum, capsense_ambiguous_prev_byte69;
static uint32_t capsense_last_real_frame_tick, capsense_last_good_frame_tick, capsense_frame_counter;
typedef union { uint8_t data[68]; uint16_t channel_raw[34]; } packet_capsense_t;
static packet_capsense_t capsense_rx_touch, Touch; /* ISR side, task side */
typedef struct { uint32_t rolling_checksum_accept_count, checksum_accept_count, legacy_accept_count,
    ambiguous_frame_count; } capsense_uart_stats_t;
static capsense_uart_stats_t capsense_uart_stats;
/* capsense_take_latest_snapshot(): simulator hook, config and PRIMASK lock. */
typedef struct { packet_capsense_t *rx_touch; volatile uint8_t *data_ready;
    volatile uint32_t *last_good_frame_tick, *frame_counter; uint32_t last_real_frame_tick;
    volatile uint8_t *protocol_version; capsense_uart_stats_t *uart_stats;
    const uint8_t *logical_to_channel; } capsense_sim_context_t;
static struct { uint8_t touch_sheet[34]; } Flash;
static int sim_fire, lock_depth;
static uint8_t *isr_frame;
static void feed(uint8_t *p);
/* Same contract as capsense_sim.c: never overwrite a pending frame, and claim
 * protocol 1 for a simulated frame while the link is still undecided. */
static void capsense_sim_maybe_generate(const capsense_sim_context_t *ctx,uint32_t now) {
    (void)now;
    if(!sim_fire || *ctx->data_ready) return;
    ctx->rx_touch->channel_raw[0]=0x5151; *ctx->data_ready=1;
    if(*ctx->protocol_version==0) *ctx->protocol_version=1;
}
/* isr_frame: the UART ISR delivers one more frame right before the task masks
 * interrupts, i.e. after everything the task read outside its lock. */
static uint32_t critical_section_enter(void) {
    if(isr_frame) { uint8_t *f=isr_frame; isr_frame=0; feed(f); }
    lock_depth++; return 0;
}
static void critical_section_exit(uint32_t primask) { (void)primask; lock_depth--; }
static uint32_t HAL_GetTick(void) { return 100; }
static void capsense_uart_stats_note_parse_fail(void) {}
static void capsense_uart_stats_note_empty_packet(void) {}
static uint8_t serial_checksum_sum(const uint8_t *p,uint8_t n) {
    uint8_t s=0; for(int i=0;i<n;i++) s+=p[i]; return s;
}
/* FIRMWARE_MODULE */
static void legacy(uint8_t *p) {
    memset(p,0,70); for(int i=0;i<34;i++) p[3+2*i]=0xB0;
}
static void checksum(uint8_t *p,uint8_t first_low,uint8_t previous) {
    memset(p,0,70); for(int i=0;i<34;i++) p[2+2*i]=0xB0;
    p[1]=first_low; p[69]=(uint8_t)(serial_checksum_sum(p,69)+previous);
}
/* Checksum-layout frame that is also a plausible legacy frame: channel 0's low
 * byte (p[1]) is stuck at 0. `seed` is channel 1's low byte, so each seed gives
 * a different 69-byte sum; a non-zero `previous` selects the rolling form. */
static void ambiguous(uint8_t *p,uint8_t seed,uint8_t previous) {
    memset(p,0,70); for(int i=0;i<34;i++) p[2+2*i]=0xB0;
    p[3]=seed; p[69]=(uint8_t)(serial_checksum_sum(p,69)+previous);
}
/* Framed (leading 0) but valid in neither layout; every other byte is non-zero
 * so the parser resynchronises without seeing a second candidate frame. */
static void garbage(uint8_t *p) {
    memset(p,0x11,70); p[0]=0; p[69]=(uint8_t)(serial_checksum_sum(p,69)+1);
    if((uint8_t)(capsense_checksum_last+serial_checksum_sum(p,69))==p[69]) p[69]++;
}
static uint16_t accepted,rejected;
static void feed(uint8_t *p) {
    capsense_uart_stream_feed(p,70,&accepted,&rejected);
}
static void reset_state(void) {
    capsense_protocol_version=capsense_protocol1_confirm_count=capsense_protocol2_confirm_count=0;
    capsense_checksum_last=capsense_legacy_payload_offset=capsense_data_ready=0;
    capsense_ambiguous_streak=capsense_ambiguous_last_sum=capsense_ambiguous_forms=0;
    capsense_ambiguous_prev_sum=capsense_ambiguous_prev_byte69=0;
    capsense_frame_counter=0; sim_fire=0; isr_frame=0;
    memset(&capsense_rx_touch,0,sizeof(capsense_rx_touch));
    memset(&Touch,0,sizeof(Touch));
    memset(&capsense_uart_stats,0,sizeof(capsense_uart_stats));
    capsense_uart_stream_reset();
}
static int offline(void) {
    return capsense_protocol_version==0 && capsense_frame_counter==0 && capsense_data_ready==0;
}
/* Touch_Task's poll. 1: a frame reached the task side (Touch). */
static int take(void) {
    int ready=capsense_take_latest_snapshot();
    return lock_depth==0 ? ready : -1;
}
/* Nothing has reached the task side since reset: capsense_check() never saw a frame. */
static int unpublished(void) {
    static const packet_capsense_t zero;
    return take()==0 && capsense_data_ready==0 && memcmp(&Touch,&zero,sizeof(Touch))==0;
}
int main(int argc,char **argv) {
    int test=atoi(argv[1]); uint8_t p[70];
    if(test==0) {
        legacy(p);
        for(int i=0;i<8;i++) feed(p);
        CHECK(capsense_protocol_version==0 && capsense_frame_counter==0 && capsense_data_ready==0);
        p[2]=0x10; feed(p); feed(p);
        CHECK(capsense_protocol_version==2 && capsense_rx_touch.channel_raw[0]==0xB010);
        legacy(p); feed(p);
        CHECK(capsense_rx_touch.channel_raw[0]==0xB000);
    } else if(test==1) {
        checksum(p,0,0); feed(p); feed(p);
        CHECK(capsense_protocol_version==0 && capsense_frame_counter==0);
        checksum(p,0x10,0); feed(p); feed(p);
        CHECK(capsense_protocol_version==1 && capsense_rx_touch.channel_raw[0]==0xB010);
        checksum(p,0,0); feed(p);
        CHECK(capsense_rx_touch.channel_raw[0]==0xB000);
    } else if(test==2) {
        uint16_t a,r;
        checksum(p,0x10,0); uint8_t last=p[69];
        capsense_uart_stream_feed(p,13,&a,&r); CHECK(a==0);
        capsense_uart_stream_feed(p+13,57,&a,&r); CHECK(a==1);
        checksum(p,0x20,last); feed(p);
        CHECK(capsense_protocol_version==1 && capsense_rx_touch.channel_raw[0]==0xB020);
        CHECK(capsense_uart_stats.rolling_checksum_accept_count==1);
    } else if(test==3) {
        checksum(p,0x10,0); feed(p); feed(p);
        uint32_t count=capsense_frame_counter;
        checksum(p,0,0); p[69]++; feed(p);
        CHECK(capsense_frame_counter==count && capsense_protocol_version==1);
    } else if(test==4) {
        checksum(p,0,0); feed(p); feed(p);
        CHECK(capsense_protocol_version==1 && capsense_rx_touch.channel_raw[0]==0xB000);
    } else if(test==5) {
        legacy(p); feed(p); feed(p);
        CHECK(capsense_protocol_version==2 && capsense_rx_touch.channel_raw[0]==0xB000);
    } else if(test==6) {
        /* Plain checksum sensor whose channel-0 low byte is stuck at 0: every frame
         * is ambiguous. Each distinct frame is sent twice; the repeat must neither
         * count nor end the run, so the lock lands exactly on distinct frame LOCK. */
        for(int n=1;n<LOCK;n++) {
            ambiguous(p,(uint8_t)n,0); feed(p); feed(p);
            CHECK(offline() && accepted==0 && rejected==0);
        }
        ambiguous(p,LOCK,0); feed(p);
        CHECK(capsense_protocol_version==1 && accepted==1 && rejected==0);
        CHECK(capsense_frame_counter==1 && capsense_data_ready==1);
        CHECK(capsense_rx_touch.channel_raw[0]==0xB000);
        CHECK(capsense_rx_touch.channel_raw[1]==(0xB000|LOCK));
        CHECK(capsense_rx_touch.channel_raw[33]==0xB000);
        CHECK(capsense_uart_stats.checksum_accept_count==1);
        CHECK(capsense_uart_stats.rolling_checksum_accept_count==0);
        CHECK(capsense_uart_stats.legacy_accept_count==0);
        /* The same kind of frame is now accepted normally, repeats included. */
        feed(p); CHECK(accepted==1 && capsense_frame_counter==2);
        ambiguous(p,0x77,0); feed(p);
        CHECK(accepted==1 && capsense_frame_counter==3);
        CHECK(capsense_rx_touch.channel_raw[1]==0xB077 && capsense_protocol_version==1);
        /* Locked checksum still rejects corruption instead of trying legacy. */
        p[69]++; feed(p);
        CHECK(accepted==0 && rejected>0 && capsense_frame_counter==3);
        CHECK(capsense_uart_stats.legacy_accept_count==0);

        /* Rolling-checksum sensor: byte 69 accumulates across frames. */
        reset_state();
        uint8_t last=0;
        for(int n=1;n<LOCK;n++) {
            ambiguous(p,(uint8_t)n,last); last=p[69]; feed(p);
            CHECK(offline() && accepted==0 && rejected==0);
        }
        ambiguous(p,LOCK,last);
        CHECK(last!=0 && p[69]!=serial_checksum_sum(p,69)); /* rolling form only */
        last=p[69]; feed(p);
        CHECK(capsense_protocol_version==1 && accepted==1 && capsense_frame_counter==1);
        CHECK(capsense_rx_touch.channel_raw[0]==0xB000);
        CHECK(capsense_rx_touch.channel_raw[1]==(0xB000|LOCK));
        CHECK(capsense_uart_stats.rolling_checksum_accept_count==1);
        CHECK(capsense_uart_stats.checksum_accept_count==0);
        ambiguous(p,0x33,last); last=p[69]; feed(p);
        CHECK(accepted==1 && capsense_frame_counter==2);
        CHECK(capsense_rx_touch.channel_raw[1]==0xB033);
        CHECK(capsense_uart_stats.rolling_checksum_accept_count==2);

        /* A parse failure ends the run: LOCK-1 frames on either side of it are
         * not enough, the count restarts from the first frame after it. */
        reset_state();
        for(int n=1;n<LOCK;n++) { ambiguous(p,(uint8_t)n,0); feed(p); }
        garbage(p); feed(p); CHECK(accepted==0 && rejected==1);
        for(int n=1;n<LOCK;n++) {
            ambiguous(p,(uint8_t)(0x40+n),0); feed(p);
            CHECK(offline() && accepted==0 && rejected==0);
        }
        ambiguous(p,0x60,0); feed(p);
        CHECK(capsense_protocol_version==1 && capsense_rx_touch.channel_raw[1]==0xB060);

        /* So does an unambiguous accept (published, but one is not a lock). */
        reset_state();
        for(int n=1;n<LOCK;n++) { ambiguous(p,(uint8_t)n,0); feed(p); }
        checksum(p,0x10,0); feed(p);
        CHECK(accepted==1 && capsense_protocol_version==0 && capsense_frame_counter==1);
        for(int n=1;n<LOCK;n++) {
            ambiguous(p,(uint8_t)(0x40+n),0); feed(p);
            CHECK(capsense_protocol_version==0 && capsense_frame_counter==1 && accepted==0);
        }
        ambiguous(p,0x60,0); feed(p);
        CHECK(capsense_protocol_version==1 && capsense_frame_counter==2);
        CHECK(capsense_rx_touch.channel_raw[1]==0xB060);
    } else if(test==7) {
        /* Static legacy idle frame whose byte 69 happens to equal the sum. */
        legacy(p);
        CHECK(p[1]==0 && p[69]==serial_checksum_sum(p,69));
        for(int i=0;i<1000;i++) { feed(p); CHECK(offline() && accepted==0 && rejected==0); }
        /* Adversarial two-state legacy stream: byte 69 (payload) holds still while
         * channel 0 toggles. A collides in the plain form, B only in the rolling
         * form (sum 0), so every frame brings a new sum - yet no checksum sensor
         * alternates forms, and this must never lock. */
        uint8_t a[70],b[70];
        legacy(a); legacy(b); b[2]=0x50;
        CHECK(serial_checksum_sum(b,69)==0 && b[69]==a[69]);
        for(int i=0;i<1000;i++) {
            feed(a); CHECK(offline() && accepted==0 && rejected==0);
            feed(b); CHECK(offline() && accepted==0 && rejected==0);
        }
        CHECK(capsense_uart_stats.checksum_accept_count==0);
        CHECK(capsense_uart_stats.rolling_checksum_accept_count==0);
        CHECK(capsense_uart_stats.legacy_accept_count==0);
        /* A later unambiguous legacy pair still locks legacy, correctly aligned. */
        legacy(p); p[2]=0x10; feed(p);
        CHECK(capsense_protocol_version==0 && accepted==1);
        feed(p);
        CHECK(capsense_protocol_version==2 && capsense_rx_touch.channel_raw[0]==0xB010);
        CHECK(capsense_uart_stats.legacy_accept_count==2);
        legacy(p); feed(p);
        CHECK(capsense_rx_touch.channel_raw[0]==0xB000 && capsense_protocol_version==2);
    } else if(test==8) {
        /* Every consumed-unpublished frame is counted, repeats included. */
        uint32_t fed=0;
        ambiguous(p,1,0);
        for(int i=0;i<5;i++) { feed(p); fed++; }
        for(int n=2;n<=4;n++) { ambiguous(p,(uint8_t)n,0); feed(p); fed++; }
        CHECK(fed==8 && capsense_uart_stats.ambiguous_frame_count==fed && offline());
        /* Unambiguous accepts, a parse failure and an empty frame do not bump it. */
        checksum(p,0x10,0); feed(p); CHECK(accepted==1);
        legacy(p); p[2]=0x10; feed(p); CHECK(accepted==1);
        garbage(p); feed(p); CHECK(rejected==1);
        memset(p,0,70); feed(p); CHECK(accepted==0 && rejected==0);
        CHECK(capsense_uart_stats.ambiguous_frame_count==fed && capsense_protocol_version==0);
        /* The frame that resolves the tie is published, so it is an accept and
         * not an ambiguous frame; once locked nothing is ambiguous any more. */
        for(int n=1;n<LOCK;n++) { ambiguous(p,(uint8_t)(0x40+n),0); feed(p); fed++; }
        CHECK(capsense_uart_stats.ambiguous_frame_count==fed && capsense_protocol_version==0);
        ambiguous(p,0x60,0); feed(p);
        CHECK(capsense_protocol_version==1 && accepted==1);
        ambiguous(p,0x61,0); feed(p); feed(p);
        CHECK(capsense_uart_stats.ambiguous_frame_count==fed);
        CHECK(capsense_uart_stats.checksum_accept_count==4);
    } else if(test==9) {
        /* Legacy sensor, every channel static except the last one dithering 1 LSB
         * across a byte boundary (0xB000 <-> 0xAFFF). Byte 69 is that channel's
         * high byte: it moves together with the sum, so BOTH states collide in the
         * plain form and every frame brings a "new" sum. Two alternating sums are
         * not evidence: this must never lock the checksum protocol. */
        uint8_t a[70],b[70]; uint32_t rng=12345u;
        legacy(a); legacy(b); b[68]=0xFF; b[69]=0xAF;
        CHECK(a[69]==serial_checksum_sum(a,69) && b[69]==serial_checksum_sum(b,69));
        CHECK(a[69]!=b[69]);
        for(int i=0;i<1000;i++) {
            feed(a); CHECK(offline() && accepted==0 && rejected==0);
            feed(b); CHECK(offline() && accepted==0 && rejected==0);
            CHECK(capsense_ambiguous_streak<=2);
        }
        /* The same two states in random order, repeats included. */
        for(int i=0;i<4000;i++) {
            rng=rng*1664525u+1013904223u;
            feed(((rng>>24)&1u) ? a : b);
            CHECK(offline() && accepted==0 && rejected==0 && capsense_ambiguous_streak<=2);
        }
        CHECK(unpublished());
        CHECK(capsense_uart_stats.checksum_accept_count==0);
        CHECK(capsense_uart_stats.rolling_checksum_accept_count==0);
        CHECK(capsense_uart_stats.legacy_accept_count==0);
        /* The first touch resolves it: two unambiguous legacy frames lock legacy,
         * and only the locking frame reaches the task side, correctly aligned. */
        legacy(p); p[2]=0x10; feed(p);
        CHECK(capsense_protocol_version==0 && accepted==1 && unpublished());
        p[2]=0x20; feed(p);
        CHECK(capsense_protocol_version==2 && accepted==1 && take()==1);
        CHECK(Touch.channel_raw[0]==0xB020 && Touch.channel_raw[33]==0xB000);
        feed(b);
        CHECK(capsense_protocol_version==2 && take()==1 && Touch.channel_raw[33]==0xAFFF);

        /* Rolling-form variant of the same carry. After the static collision `a`
         * (rolling history = its byte 69) channel 0 settles 0x50 higher, which
         * makes the 69-byte sum 0, and then follows the last channel's carry one
         * frame late. Rolling sums are byte 69 differences: 0, 0xFF, 1 in rotation,
         * so every frame brings a third distinct sum - but byte 69 only ever has
         * its two values. */
        uint8_t x0[70],x1[70],y0[70]; uint8_t *cycle[3]={x0,x1,y0};
        legacy(x0); x0[2]=0x50;                       /* sum 0,    byte 69 0xB0 */
        memcpy(x1,x0,70); x1[68]=0xFF; x1[69]=0xAF;   /* sum 0xFF, byte 69 0xAF */
        memcpy(y0,x0,70); y0[2]=0x51;                 /* sum 1,    byte 69 0xB0 */
        CHECK(serial_checksum_sum(x0,69)==0 && serial_checksum_sum(x1,69)==0xFF);
        CHECK(serial_checksum_sum(y0,69)==1);
        reset_state();
        feed(a); CHECK(offline() && capsense_ambiguous_streak<=1);
        for(int i=0;i<3000;i++) {
            feed(cycle[i%3]);
            CHECK(offline() && accepted==0 && rejected==0 && capsense_ambiguous_streak<=2);
        }
        CHECK(unpublished());
        legacy(p); p[2]=0x10; feed(p); p[2]=0x20; feed(p);
        CHECK(capsense_protocol_version==2 && take()==1 && Touch.channel_raw[0]==0xB020);
    } else if(test==10) {
        /* Checksum sensor with a dead channel 0, still undecided. One frame arrives
         * corrupted: it fails both checksum forms but keeps its 00 00 prefix, so
         * the legacy parser takes it once, provisionally and MISALIGNED. Handed to
         * capsense_check() it seeds the zero baselines from garbage and zones stay
         * touched after the lock; it must never reach the task side. */
        for(int n=1;n<=3;n++) { ambiguous(p,(uint8_t)n,0); feed(p); CHECK(unpublished()); }
        ambiguous(p,4,0); p[40]^=0x04; feed(p);
        CHECK(accepted==1 && capsense_protocol_version==0 && capsense_data_ready==1);
        CHECK(capsense_uart_stats.legacy_accept_count==1);
        CHECK(capsense_rx_touch.channel_raw[0]==0x04B0); /* offset-2 view of a checksum frame */
        CHECK(unpublished());
        /* The run restarted. The sensor still locks as checksum, and the locking
         * frame is the first thing the task side ever sees. */
        for(int n=1;n<LOCK;n++) {
            ambiguous(p,(uint8_t)(0x40+n),0); feed(p);
            CHECK(capsense_protocol_version==0 && unpublished());
        }
        ambiguous(p,0x60,0); feed(p);
        CHECK(capsense_protocol_version==1 && take()==1);
        CHECK(Touch.channel_raw[0]==0xB000 && Touch.channel_raw[1]==0xB060);
        CHECK(Touch.channel_raw[33]==0xB000 && take()==0);
        /* Same for the single provisional frame of an unambiguous sensor that is
         * followed by a parse failure instead of its confirmation. */
        reset_state();
        checksum(p,0x10,0); feed(p);
        CHECK(accepted==1 && capsense_protocol_version==0 && unpublished());
        garbage(p); feed(p);
        CHECK(rejected==1 && capsense_protocol_version==0 && unpublished());
    } else if(test==11) {
        /* Holding back undecided frames must not cost a normal sensor more than
         * its usual two-frame lock: the locking frame itself is delivered, once.
         * The task polls after every frame, as Touch_Task does. */
        uint8_t q[70];
        checksum(p,0x10,0); feed(p); (void)take();
        checksum(p,0x20,0); feed(p);
        CHECK(capsense_protocol_version==1 && take()==1 && Touch.channel_raw[0]==0xB020);
        CHECK(take()==0);
        checksum(p,0x30,0); feed(p);
        CHECK(take()==1 && Touch.channel_raw[0]==0xB030);
        reset_state();
        legacy(p); p[2]=0x10; feed(p); (void)take();
        p[2]=0x20; feed(p);
        CHECK(capsense_protocol_version==2 && take()==1 && Touch.channel_raw[0]==0xB020);
        CHECK(take()==0);
        /* The ISR locks the protocol after the task entered its poll but before it
         * masked interrupts: that very poll delivers the locking frame. */
        reset_state();
        checksum(p,0x10,0); feed(p); (void)take();
        checksum(q,0x20,0); isr_frame=q;
        CHECK(take()==1 && capsense_protocol_version==1 && Touch.channel_raw[0]==0xB020);
        /* Both frames between two polls. */
        reset_state();
        checksum(p,0x10,0); feed(p); checksum(p,0x20,0); feed(p);
        CHECK(take()==1 && Touch.channel_raw[0]==0xB020 && take()==0);
        /* A simulated frame claims protocol 1 itself and is delivered at once. */
        reset_state(); sim_fire=1;
        CHECK(take()==1 && capsense_protocol_version==1 && Touch.channel_raw[0]==0x5151);
    } else if(test==12) {
#if CAPSENSE_UART_PROTOCOL_HINT == 0
        fprintf(stderr,"case 12 needs a protocol hint build\n"); return 2;
#else
        /* A known-protocol build parses one layout only, so no frame can be
         * misaligned: it keeps publishing from the first good frame, before the
         * two-frame lock. */
#if CAPSENSE_UART_PROTOCOL_HINT == 2
        legacy(p); p[2]=0x10;
#else
        checksum(p,0x10,0);
#endif
        feed(p);
        CHECK(accepted==1 && capsense_protocol_version==0);
        CHECK(take()==1 && Touch.channel_raw[0]==0xB010 && take()==0);
#endif
    } else if(test==13) {
        /* Guard for a repair that was evaluated and REJECTED: adopting byte 69 as
         * the rolling accumulator when a frame is provisionally taken as legacy (so
         * that a rolling-checksum sensor joined mid-stream would not lock legacy).
         * Byte 69 of a legacy frame is payload. If the 69-byte sum is 0, the next
         * frame then "continues" a rolling sum that added nothing and the stream
         * enters the tie-break instead of locking legacy. With a carry on the last
         * channel (0xB000 <-> 0xAFFF) and channel 0 following one frame late, the
         * rolling sums rotate 0, 0xFF, 1: under the sum rule alone that locked the
         * checksum protocol at frame 9, under the byte 69 rule it never resolves.
         * Legacy streams must keep locking legacy within their two frames. */
        uint8_t x0[70],x1[70],y0[70]; uint8_t *cycle[3]={x0,x1,y0};
        legacy(x0); x0[2]=0x50;                       /* sum 0,    byte 69 0xB0 */
        memcpy(x1,x0,70); x1[68]=0xFF; x1[69]=0xAF;   /* sum 0xFF, byte 69 0xAF */
        memcpy(y0,x0,70); y0[2]=0x51;                 /* sum 1,    byte 69 0xB0 */
        CHECK(serial_checksum_sum(x0,69)==0 && serial_checksum_sum(x1,69)==0xFF);
        CHECK(serial_checksum_sum(y0,69)==1);
        CHECK((uint8_t)(x0[69]+0xFF)==x1[69] && (uint8_t)(x1[69]+1)==y0[69] && y0[69]==x0[69]);
        for(int i=0;i<30;i++) {
            feed(cycle[i%3]);
            CHECK(capsense_protocol_version==(i==0 ? 0 : 2) && accepted==1 && rejected==0);
        }
        CHECK(capsense_uart_stats.legacy_accept_count==30);
        CHECK(capsense_uart_stats.checksum_accept_count==0);
        CHECK(capsense_uart_stats.rolling_checksum_accept_count==0);
        CHECK(take()==1 && Touch.channel_raw[0]==0xB051 && Touch.channel_raw[33]==0xB000); /* y0 */
        /* So does the static zero-sum idle frame on its own. */
        reset_state();
        feed(x0); CHECK(capsense_protocol_version==0 && accepted==1);
        feed(x0); CHECK(capsense_protocol_version==2 && accepted==1 && take()==1);
        CHECK(Touch.channel_raw[0]==0xB050 && Touch.channel_raw[33]==0xB000);
    } else if(test==14) {
        /* Pins the SUM half of the two-value rule on its own. In the rolling
         * form byte 69 keeps walking (it accumulates), so only the sum history
         * can see that a stream has just two contents: alternating, then in
         * random order with repeats, it must never get past 2. */
        uint8_t last=0; uint32_t rnd=12345u;
        for(int i=0;i<2000;i++) {
            ambiguous(p,(uint8_t)(1+(i&1)),last); last=p[69]; feed(p);
            CHECK(offline() && capsense_ambiguous_streak<=2);
        }
        for(int i=0;i<2000;i++) {
            rnd=rnd*1103515245u+12345u;
            ambiguous(p,(uint8_t)(1+((rnd>>16)&1u)),last); last=p[69]; feed(p);
            CHECK(offline() && capsense_ambiguous_streak<=2);
        }
        /* Further distinct contents are what a live sensor offers: it locks. */
        for(int i=0;i<4*LOCK && capsense_protocol_version==0;i++) {
            ambiguous(p,(uint8_t)(3+i),last); last=p[69]; feed(p);
        }
        CHECK(capsense_protocol_version==1 && take()==1);
    } else {
        fprintf(stderr,"unknown case %d\n",test); return 2;
    }
    return 0;
}
