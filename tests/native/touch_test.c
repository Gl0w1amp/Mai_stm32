#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); return 1; } } while(0)
#define CAPSENSE_CHANNEL_COUNT 34
#define CAPSENSE_UART_FRAME_SIZE 70
#define CAPSENSE_UART_STREAM_BUFFER_SIZE 512
typedef int DMA_HandleTypeDef;
static uint8_t capsense_protocol_version, capsense_protocol1_confirm_count;
static uint8_t capsense_protocol2_confirm_count, capsense_checksum_last;
static uint8_t capsense_legacy_payload_offset, capsense_data_ready;
static uint32_t capsense_last_real_frame_tick, capsense_last_good_frame_tick, capsense_frame_counter;
static union { uint8_t data[68]; uint16_t channel_raw[34]; } capsense_rx_touch;
static struct { uint32_t rolling_checksum_accept_count, checksum_accept_count, legacy_accept_count; } capsense_uart_stats;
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
static void feed(uint8_t *p) {
    uint16_t accepted,rejected;
    capsense_uart_stream_feed(p,70,&accepted,&rejected);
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
    } else {
        fprintf(stderr,"unknown case %d\n",test); return 2;
    }
    return 0;
}
