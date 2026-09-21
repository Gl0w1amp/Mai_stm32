#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); return 1; } } while(0)
typedef int UART_HandleTypeDef;
typedef int DMA_HandleTypeDef;
typedef int HAL_StatusTypeDef;
#define HAL_OK 0
#define BUTTON_LED_COUNT 8u
#define DMA_IT_HT 0
#define __HAL_DMA_DISABLE_IT(a,b) ((void)0)
#define MAX_RESPONSES 16
UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx,hdma_usart1_tx;
static uint8_t responses[MAX_RESPONSES][64], colors[3], fade_speed, fet[3];
/* rendered: button LED writes; lit: which LEDs, bit 8 = one past the strip.
 * touched: any other output/state side effect. */
static int response_count,rendered,touched;
static unsigned lit;
static uint32_t critical_section_enter(void) {return 0;}
static void critical_section_exit(uint32_t x) {}
static uint32_t HAL_GetTick(void) {return 100;}
static int HAL_UARTEx_ReceiveToIdle_DMA(void *h,void *p,int n) {return HAL_OK;}
static int HAL_UART_Transmit_DMA(void *h,uint8_t *p,int n) {
    if(response_count<MAX_RESPONSES)memcpy(responses[response_count],p,n);
    response_count++;return HAL_OK;
}
static void led_ws2812_reset(void) {}
static void LED_NotifyHostControl(uint32_t t) {touched++;}
static void set_led_immediate(uint8_t i,uint8_t r,uint8_t g,uint8_t b) {
    rendered++;lit|=i<BUTTON_LED_COUNT?1u<<i:0x100u;colors[0]=r;colors[1]=g;colors[2]=b;
}
static void schedule_led_fade(uint8_t i,uint8_t r,uint8_t g,uint8_t b,uint8_t s) {
    set_led_immediate(i,r,g,b);fade_speed=s;
}
/* Same clamping as led_state.c: the "end" field is a count, 0x20 means all. */
static uint8_t resolve_multi_len(uint8_t s,uint8_t n) {
    if(n==0x20)n=BUTTON_LED_COUNT;
    if(s>=BUTTON_LED_COUNT)return 0;
    return s+n>BUTTON_LED_COUNT?(uint8_t)(BUTTON_LED_COUNT-s):n;
}
static void FET_LED_Update(uint8_t a,uint8_t b,uint8_t c) {touched++;fet[0]=a;fet[1]=b;fet[2]=c;}
static void start_pending_fades(void) {touched++;}
static void LED_refresh(void) {touched++;}
/* FIRMWARE_MODULE */
static int encode(uint8_t *out,uint8_t cmd,const uint8_t *payload,int len) {
    uint8_t raw[64]={0x11,1,(uint8_t)(len+1),cmd}; uint8_t sum=0; int pos=1;
    if(len)memcpy(raw+4,payload,len);
    for(int i=0;i<len+4;i++)sum+=raw[i];raw[len+4]=sum;
    out[0]=0xE0;
    for(int i=0;i<len+5;i++) {
        if(raw[i]==0xE0 || raw[i]==0xD0) {out[pos++]=0xD0;out[pos++]=raw[i]-1;}
        else out[pos++]=raw[i];
    }
    return pos;
}
static void finish(void) {LED_UART_NotifyTxComplete();LED_Task_ProcessPending();}
static void drain(void) {for(int i=0;i<12;i++)finish();}
static void restart(void) {
    response_count=0;rendered=0;touched=0;lit=0;fade_speed=0;memset(responses,0,sizeof(responses));
    memset(colors,0,sizeof(colors));memset(fet,0,sizeof(fet));LED_UART_Init();
}
/* The receive path hands the parser at most one 64-byte DMA buffer per call. */
static void feed(const uint8_t *s,int n,int chunk) {
    for(int i=0;i<n;i+=chunk)LED_Task_Process(s+i,(uint16_t)(n-i<chunk?n-i:chunk));
}
static const uint8_t b_rgb[]={1,0x10,0x20,0x30};
/* B (renders b_rgb) then C (board info): each answered once, in order, and the
 * only thing rendered is B. */
static int expect_b_then_c(void) {
    drain();
    CHECK(response_count==2);
    CHECK(responses[0][5]==0x31 && responses[0][6]==1);
    CHECK(responses[1][5]==0xF0 && responses[1][6]==1 && responses[1][3]==13);
    CHECK(rendered==1 && colors[0]==0x10 && colors[1]==0x20 && colors[2]==0x30);
    return 0;
}
/* Frame A lost its tail after `cut` raw bytes (UART error / dropped DMA chunk);
 * B and C then arrive intact. mode 0: everything in one call, 1: byte by byte,
 * 2: one call per frame. */
static int resync_case(const uint8_t *a,int cut,int mode) {
    uint8_t s[128]; int n=cut,b_at,c_at;
    restart();
    memcpy(s,a,cut);
    b_at=n;n+=encode(s+n,0x31,b_rgb,4);
    c_at=n;n+=encode(s+n,0xF0,NULL,0);
    if(mode==0)LED_Task_Process(s,(uint16_t)n);
    else if(mode==1)feed(s,n,1);
    else {
        LED_Task_Process(s,(uint16_t)b_at);
        LED_Task_Process(s+b_at,(uint16_t)(c_at-b_at));
        LED_Task_Process(s+c_at,(uint16_t)(n-c_at));
    }
    return expect_b_then_c();
}
/* One command, one reply: report code, echoed opcode, no reply payload and no
 * LED/FET/host-control side effect. */
static int expect_reply(const uint8_t *frame,int n,uint8_t cmd,uint8_t report) {
    restart();
    LED_Task_Process(frame,(uint16_t)n);drain();
    CHECK(response_count==1);
    CHECK(responses[0][0]==0xE0 && responses[0][3]==3 && responses[0][4]==1);
    CHECK(responses[0][5]==cmd && responses[0][6]==report);
    CHECK(rendered==0 && touched==0);
    return 0;
}
/* One host frame, whole and byte by byte: exactly one reply carrying `report`
 * and `leds` button LEDs written with `rgb` - LEDs 0..leds-1, none past the
 * strip - or, with leds 0, no side effect at all. */
static int expect_render(const uint8_t *frame,int n,uint8_t cmd,uint8_t report,int leds,const uint8_t *rgb) {
    for(int chunk=64;chunk>=1;chunk-=63) {
        restart();
        feed(frame,n,chunk);drain();
        CHECK(response_count==1);
        CHECK(responses[0][0]==0xE0 && responses[0][3]==3 && responses[0][4]==1);
        CHECK(responses[0][5]==cmd && responses[0][6]==report);
        CHECK(rendered==leds && lit==(1u<<leds)-1u && touched==(leds!=0));
        CHECK(leds==0 || memcmp(colors,rgb,3)==0);
    }
    return 0;
}
int main(int argc,char **argv) {
    int test=atoi(argv[1]); uint8_t p[128]; LED_UART_Init();
    if(test==0) {
        uint8_t cmds[]={0x10,0x7D,0x7E,0x3B,0x3C};
        for(int i=0;i<5;i++) {
            int n=encode(p,cmds[i],NULL,0);LED_Task_Process(p,n);finish();
            CHECK(response_count==i+1 && responses[i][6]==1);
        }
    } else if(test==1) {
        uint8_t extra=0;
        int n=encode(p,0x55,NULL,0);LED_Task_Process(p,n);finish();
        CHECK(responses[0][6]==3);
        n=encode(p,0x10,&extra,1);LED_Task_Process(p,n);finish();
        CHECK(responses[1][6]==4 && rendered==0);
    } else if(test==2) {
        uint8_t rgb[]={0,0xE0,0xD0,0x15};
        int n=encode(p,0x31,rgb,4);
        for(int i=0;i<n;i++)LED_Task_Process(p+i,1);
        CHECK(rendered==1 && colors[0]==0xE0 && colors[1]==0xD0 && colors[2]==0x15);
        finish();
        n=encode(p,0xF0,NULL,0);n+=encode(p+n,0xF1,NULL,0);LED_Task_Process(p,n);
        finish();finish();
        CHECK(response_count==3 && responses[1][5]==0xF0 && responses[2][5]==0xF1);
    } else if(test==3) {
        /* Truncated render commands: plain, with escaped 0xE0/0xD0 payload (so a
         * cut can land right after the escape Marker), and with a checksum of
         * 0xE0 (so a cut can land inside the escaped checksum). */
        static const uint8_t a_rgb[3][4]={{0,0xAA,0xBB,0xCC},{0,0xE0,0xD0,0x15},{0,0x48,0x50,0x00}};
        uint8_t a[32]; int n;
        for(int f=0;f<3;f++) {
            n=encode(a,0x31,a_rgb[f],4);
            if(f==2)CHECK(a[n-2]==0xD0 && a[n-1]==0xDF);
            for(int cut=1;cut<n;cut++) for(int mode=0;mode<3;mode++) {
                if(resync_case(a,cut,mode)) {
                    fprintf(stderr,"truncated frame %d cut %d/%d mode %d\n",f,cut,n,mode);
                    return 1;
                }
            }
        }
        /* A burst of truncated frames never accumulates in the stream buffer
         * and costs no later command. */
        n=encode(a,0x31,a_rgb[0],4);
        for(int chunk=64;chunk>=1;chunk-=63) {
            uint8_t s[31*7+32]; int m=0;
            restart();
            for(int i=0;i<31;i++) {memcpy(s+m,a,7);m+=7;}
            m+=encode(s+m,0x31,b_rgb,4);m+=encode(s+m,0xF0,NULL,0);
            feed(s,m,chunk);
            if(expect_b_then_c()) {fprintf(stderr,"burst chunk %d\n",chunk);return 1;}
        }
        /* Longest possible partial frame (every payload byte escaped) plus a
         * full DMA buffer overflows the 128-byte stream: the oldest bytes are
         * discarded and the commands at the end still parse. */
        {
            uint8_t s[160]={0xE0,0x11,0x01,0x23,0x31}; int m=5;
            restart();
            for(int i=0;i<33;i++) {s[m++]=0xD0;s[m++]=0xDF;}
            CHECK(m==71);
            memset(s+m,0,48);m+=48;
            m+=encode(s+m,0x31,b_rgb,4);m+=encode(s+m,0xF0,NULL,0);
            CHECK(m==71+64);
            LED_Task_Process(s,64);LED_Task_Process(s+64,7);LED_Task_Process(s+71,64);
            if(expect_b_then_c()) {fprintf(stderr,"overflow\n");return 1;}
        }
    } else if(test==4) {
        /* Board-protocol commands this controller does not implement are
         * acknowledged no-ops, as they were up to v1.6.0. Length is strict only
         * where a capture of the real game pins it (0x3F: 7, see case 5). 0x11,
         * 0x82 and 0xFD never appear in one, and the PacketReq layout is a
         * guess - the same kind that broke 0x32 in v1.6.1 - so any Length from
         * 1 (opcode only) to 35 (the longest the parser lets through) is
         * acknowledged. */
        static const struct {uint8_t cmd,len,report;} table[]={
            {0x3F,6,1},
            {0x11,0,1},{0x11,1,1},{0x11,2,1},{0x82,0,1},{0x82,32,1},{0x82,33,1},{0x82,34,1},
            {0xFD,0,1},{0xFD,1,1},{0xFD,5,1},{0xFD,34,1},
            /* wrong length for the captured layout */
            {0x3F,5,4},{0x3F,7,4},
            /* opcodes outside the mai2led.h command enum stay rejected */
            {0x55,0,3},{0x12,0,3},{0x3E,0,3},{0x81,0,3},{0xFE,0,3},
        };
        /* Length counts the opcode, so Length 0 carries no command at all: the
         * checksum byte (here each any-length opcode) must not be acknowledged
         * as one. */
        static const uint8_t no_cmd[3][5]={{0xE0,0x11,0xEC,0x00,0xFD},
            {0xE0,0x10,0x01,0x00,0x11},{0xE0,0x11,0x71,0x00,0x82}};
        /* Plausible start-up order, all in one DMA buffer (not a capture). */
        static const uint8_t init[]={0x10,0xF0,0xF3,0x11,0x3F,0x3B,0x7D};
        uint8_t payload[34]; int n=0;
        for(int i=0;i<34;i++)payload[i]=(uint8_t)(0xC0+i); /* includes 0xD0, 0xE0 */
        for(unsigned i=0;i<sizeof(table)/sizeof(table[0]);i++) {
            n=encode(p,table[i].cmd,payload,table[i].len);
            if(expect_reply(p,n,table[i].cmd,table[i].report)) {
                fprintf(stderr,"opcode 0x%02X payload %d\n",table[i].cmd,table[i].len);
                return 1;
            }
        }
        for(int i=0;i<3;i++) if(expect_reply(no_cmd[i],5,no_cmd[i][4],4)) {
            fprintf(stderr,"length 0, checksum 0x%02X\n",no_cmd[i][4]);
            return 1;
        }
        restart();n=0;
        for(int i=0;i<7;i++) {
            int len=init[i]==0x11?1:init[i]==0x3F?6:0;
            n+=encode(p+n,init[i],payload,len);
        }
        CHECK(n<=64);
        LED_Task_Process(p,(uint16_t)n);drain();
        CHECK(response_count==7 && rendered==0 && touched==0);
        for(int i=0;i<7;i++)CHECK(responses[i][5]==init[i] && responses[i][6]==1);
    } else if(test==5) {
        /* Host frames of the real game, byte for byte, from a public bus capture
         * (Sucareto/Mai2Touch, Mai2LED/Mai2LED-Data.txt). v1.6.1 started to
         * validate Length and demanded 7 for 0x32: the game sends 8 (the speed
         * byte of the Fade variant is there, unused), so every multi-button
         * colour command got a ParamError and lit nothing. */
        static const struct {uint8_t raw[13],raw_len,leds,rgb[3];} cap[]={
            {{0xE0,0x11,0x01,0x08,0x32,0x00,0x08,0x00,0xFA,0x96,0x00,0x00,0xE4},13,8,{0xFA,0x96,0x00}},
            /* count 10 on an 8-LED strip, then the 0x20 "all" shortcut: black */
            {{0xE0,0x11,0x01,0x08,0x32,0x00,0x0A,0x00,0x00,0x00,0x00,0x00,0x56},13,8,{0,0,0}},
            {{0xE0,0x11,0x01,0x08,0x32,0x00,0x20,0x00,0x00,0x00,0x00,0x00,0x6C},13,8,{0,0,0}},
            {{0xE0,0x11,0x01,0x08,0x33,0x00,0x08,0x00,0x00,0xFA,0x78,0x08,0xCF},13,8,{0x00,0xFA,0x78}},
            /* SetDc really is Length 7 (no speed byte); acknowledged no-op */
            {{0xE0,0x11,0x01,0x07,0x3F,0x00,0x0A,0x01,0x3F,0x3F,0x3F,0x20},12,0,{0,0,0}},
        };
        /* The other host opcodes of that capture at their captured Length; the
         * 0x39 frame carries escaped 0xD0 bytes. */
        static const struct {uint8_t raw[11],raw_len,cmd,payload[3];} other[]={
            {{0xE0,0x11,0x01,0x01,0x10,0x23},6,0x10,{0}},
            {{0xE0,0x11,0x01,0x04,0x39,0xD0,0xCF,0xD0,0xCF,0xFF,0xEE},11,0x39,{0xD0,0xD0,0xFF}},
            {{0xE0,0x11,0x01,0x01,0x3B,0x4E},6,0x3B,{0}},
            {{0xE0,0x11,0x01,0x01,0x3C,0x4F},6,0x3C,{0}},
            {{0xE0,0x11,0x01,0x02,0x7C,0x01,0x91},7,0x7C,{0x01}},
            {{0xE0,0x11,0x01,0x01,0xF0,0x03},6,0xF0,{0}},
            {{0xE0,0x11,0x01,0x01,0xF1,0x04},6,0xF1,{0}},
            {{0xE0,0x11,0x01,0x01,0xF3,0x06},6,0xF3,{0}},
        };
        /* One colour command with 7, 6, 5 and 8 payload bytes = Length 8, 7, 6, 9. */
        static const uint8_t multi[8]={0x00,0x08,0x00,0xFA,0x96,0x00,0x00,0x00};
        static const struct {uint8_t len,report,leds;} lengths[]={{7,1,8},{6,1,8},{5,4,0},{8,4,0}};
        int n;
        for(unsigned i=0;i<sizeof(cap)/sizeof(cap[0]);i++) {
            const uint8_t *raw=cap[i].raw;
            /* The fixture's encoder reproduces the capture bit for bit, checksum
             * included: the frames it builds elsewhere are what the game sends. */
            n=encode(p,raw[4],raw+5,raw[3]-1);
            CHECK(n==cap[i].raw_len && memcmp(p,raw,n)==0);
            if(expect_render(raw,n,raw[4],1,cap[i].leds,cap[i].rgb) ||
                    (raw[4]==0x33 && fade_speed!=raw[11])) {
                fprintf(stderr,"captured frame %u: 0x%02X Length %u\n",i,raw[4],raw[3]);
                return 1;
            }
        }
        /* The five back to back are exactly one 64-byte DMA buffer. */
        for(int chunk=64;chunk>=1;chunk-=63) {
            restart();n=0;
            for(int i=0;i<5;i++) {memcpy(p+n,cap[i].raw,cap[i].raw_len);n+=cap[i].raw_len;}
            CHECK(n==64);
            feed(p,n,chunk);drain();
            CHECK(response_count==5 && rendered==32 && lit==0xFF);
            for(int i=0;i<5;i++)CHECK(responses[i][5]==cap[i].raw[4] && responses[i][6]==1);
        }
        for(unsigned i=0;i<sizeof(other)/sizeof(other[0]);i++) {
            n=encode(p,other[i].cmd,other[i].payload,other[i].raw[3]-1);
            CHECK(n==other[i].raw_len && memcmp(p,other[i].raw,n)==0);
            restart();
            LED_Task_Process(p,(uint16_t)n);drain();
            if(response_count!=1 || responses[0][5]!=other[i].cmd || responses[0][6]!=1 || rendered ||
                    (other[i].cmd==0x39 && memcmp(fet,other[i].payload,3))) {
                fprintf(stderr,"captured opcode 0x%02X\n",other[i].cmd);
                return 1;
            }
        }
        /* A host that leaves the unused speed byte out (Length 7) renders the
         * same; anything shorter or longer is a ParamError and lights nothing. */
        for(unsigned i=0;i<sizeof(lengths)/sizeof(lengths[0]);i++) {
            n=encode(p,0x32,multi,lengths[i].len);
            if(expect_render(p,n,0x32,lengths[i].report,lengths[i].leds,multi+3)) {
                fprintf(stderr,"0x32 Length %d\n",lengths[i].len+1);
                return 1;
            }
        }
        /* The Fade variant READS the speed byte, so it must not inherit the
         * Length 7 leniency: with 7 the frame checksum would land in req.speed. */
        n=encode(p,0x33,multi,6);
        if(expect_render(p,n,0x33,4,0,multi+3)) {fprintf(stderr,"0x33 Length 7\n");return 1;}
        /* Single-LED colour of the same capture: Length 5, LED 0, white. */
        {
            static const uint8_t single[10]={0xE0,0x11,0x01,0x05,0x31,0x00,0xFF,0xFF,0xFF,0x45};
            n=encode(p,0x31,single+5,4);
            CHECK(n==10 && memcmp(p,single,10)==0);
            if(expect_render(single,10,0x31,1,1,single+6)) {fprintf(stderr,"captured 0x31\n");return 1;}
        }
    } else {
        fprintf(stderr,"unknown case %d\n",test); return 2;
    }
    return 0;
}
