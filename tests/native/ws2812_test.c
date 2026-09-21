#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); return 1; } } while(0)
typedef int HAL_StatusTypeDef;
typedef struct { int unused; } DMA_HandleTypeDef;
typedef struct { int Instance,Channel; DMA_HandleTypeDef *hdma[1]; } TIM_HandleTypeDef;
#define NUM_LED 16
#define PRE_BUTTON_LED 2
#define BUTTON_LED_COUNT 8
#define HAL_OK 0
#define HAL_BUSY 1
#define HAL_ERROR 2
#define TIM3 3
#define TIM_CHANNEL_2 2
#define HAL_TIM_ACTIVE_CHANNEL_2 2
#define TIM_DMA_ID_CC2 0
#define TIM_DMA_CC2 1
#define DMA_IT_TC 1
#define DMA_IT_HT 2
#define DMA_IT_TE 4
#define DMA1_Channel1_IRQn 1
static DMA_HandleTypeDef dma;
static TIM_HandleTypeDef htim3={TIM3,HAL_TIM_ACTIVE_CHANNEL_2,{&dma}};
static uint32_t tick;
static int starts,stops,hw_running,start_result,stop_result,fast_complete,cleared;
static uint32_t critical_section_enter(void) { return 0; }
static void critical_section_exit(uint32_t p) {}
static uint32_t HAL_GetTick(void) { return tick; }
#define __HAL_TIM_DISABLE_DMA(h,m) ((void)0)
#define __HAL_DMA_DISABLE_IT(h,m) ((void)0)
#define __HAL_DMA_DISABLE(h) (hw_running=0)
#define __HAL_DMA_CLEAR_FLAG(h,m) (cleared++)
#define __HAL_DMA_GET_GI_FLAG_INDEX(h) 1
#define __HAL_TIM_SET_COMPARE(h,c,v) ((void)0)
static void HAL_NVIC_ClearPendingIRQ(int n) { cleared++; }
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *h);
static int HAL_TIM_PWM_Stop_DMA(TIM_HandleTypeDef *h,int c) {
    stops++; if(!stop_result) hw_running=0; return stop_result;
}
static int HAL_TIM_PWM_Start_DMA(TIM_HandleTypeDef *h,int c,uint32_t *p,int n) {
    starts++;
    if(!start_result) {
        hw_running=1;
        if(fast_complete) {hw_running=0;HAL_TIM_PWM_PulseFinishedCallback(h);}
    }
    return start_result;
}
/* FIRMWARE_MODULE */
int main(int argc,char **argv) {
    int test=atoi(argv[1]); uint16_t old[512];
    led_ws2812_reset(); LED_set(0,255,0,0); LED_refresh();
    if(test==3) start_result=HAL_BUSY;
    if(test==4) {tick=UINT32_MAX-4;fast_complete=1;}
    LED_ServiceRefresh(); CHECK(starts==1);
    memcpy(old,WS2812_data_DMA_buffer,sizeof(old));
    if(test==0) {
        LED_set(0,0,255,0); LED_refresh(); tick=9; LED_ServiceRefresh();
        CHECK(starts==1 && memcmp(old,WS2812_data_DMA_buffer,sizeof(old))==0);
        tick=10; LED_ServiceRefresh();
        CHECK(starts==2 && stops==1 && cleared==2);
        CHECK(memcmp(old,WS2812_data_DMA_buffer,sizeof(old))!=0);
    } else if(test==1 || test==2) {
        TIM_HandleTypeDef other={4,2,{&dma}};
        HAL_TIM_ErrorCallback(&other); LED_ServiceRefresh(); CHECK(stops==0);
        HAL_TIM_ErrorCallback(&htim3); CHECK(stops==0);
        if(test==2) {
            stop_result=HAL_ERROR; LED_set(0,0,255,0); LED_refresh(); LED_ServiceRefresh();
            CHECK(starts==1 && memcmp(old,WS2812_data_DMA_buffer,sizeof(old))==0);
            stop_result=HAL_OK;
        }
        LED_ServiceRefresh(); CHECK(starts==2 && stops>=1);
    } else if(test==3) {
        start_result=HAL_OK; tick=10; LED_ServiceRefresh(); CHECK(starts==2 && stops==1);
        hw_running=0;HAL_TIM_PWM_PulseFinishedCallback(&htim3);
        start_result=HAL_ERROR; LED_refresh(); LED_ServiceRefresh(); CHECK(starts==3);
        start_result=HAL_OK; LED_ServiceRefresh(); CHECK(starts==4 && stops==2);
    } else if(test==4) {
        LED_refresh(); LED_ServiceRefresh(); CHECK(starts==2 && stops==0);
        fast_complete=0; LED_refresh(); LED_ServiceRefresh(); CHECK(starts==3);
        tick=5; LED_ServiceRefresh(); CHECK(starts==4 && stops==1);
    } else {
        fprintf(stderr,"unknown case %d\n",test); return 2;
    }
    return 0;
}
