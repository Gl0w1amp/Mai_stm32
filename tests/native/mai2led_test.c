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
UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx,hdma_usart1_tx;
static uint8_t responses[16][64], colors[3];
static int response_count,rendered;
static uint32_t critical_section_enter(void) {return 0;}
static void critical_section_exit(uint32_t x) {}
static uint32_t HAL_GetTick(void) {return 100;}
static int HAL_UARTEx_ReceiveToIdle_DMA(void *h,void *p,int n) {return HAL_OK;}
static int HAL_UART_Transmit_DMA(void *h,uint8_t *p,int n) {
    memcpy(responses[response_count++],p,n);return HAL_OK;
}
static void led_ws2812_reset(void) {}
static void LED_NotifyHostControl(uint32_t t) {}
static void set_led_immediate(uint8_t i,uint8_t r,uint8_t g,uint8_t b) {
    rendered++;colors[0]=r;colors[1]=g;colors[2]=b;
}
static void schedule_led_fade(uint8_t i,uint8_t r,uint8_t g,uint8_t b,uint8_t s) {rendered++;}
static uint8_t resolve_multi_len(uint8_t s,uint8_t n) {return s<8?(n==32?8:n):0;}
static void FET_LED_Update(uint8_t a,uint8_t b,uint8_t c) {}
static void start_pending_fades(void) {}
static void LED_refresh(void) {}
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
    } else {
        fprintf(stderr,"unknown case %d\n",test); return 2;
    }
    return 0;
}
