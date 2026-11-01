#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); return 1; } } while(0)

/* The module is the real headers (types + prototypes), the real frame builder
 * from serial_reports.c and the real stats handlers from serial_commands.c.
 * Everything those call is faked below, with the real prototypes in force. */
/* FIRMWARE_MODULE */

#ifndef VENDOR_REPORT_SIZE
#error "pass -DVENDOR_REPORT_SIZE=<USB_REPORTER_VENDOR_REPORT_SIZE>"
#endif

static reset_guard_info_t fake_guard;
static capsense_uart_stats_t fake_capsense;
static capsense_debug_stats_t fake_capsense_debug;
static led_ws2812_recovery_stats_t fake_led;
static usb_reporter_watchdog_stats_t fake_usb;
static usb_cdc_tx_stats_t fake_cdc;
static usb_touch_hid_stats_t fake_touch;
static button_reclosure_stats_t fake_reclosure;
static int guard_gets,capsense_gets,led_gets,usb_gets,resets;
static int sent; static uint8_t frame[128]; static uint16_t frame_len;

void reset_guard_get_info(reset_guard_info_t *out) { guard_gets++; *out=fake_guard; }
void capsense_uart_stats_get(capsense_uart_stats_t *stats_out) { capsense_gets++; *stats_out=fake_capsense; }
void capsense_uart_stats_reset(void) { resets++; }
void capsense_debug_stats_get(capsense_debug_stats_t *stats_out) { *stats_out=fake_capsense_debug; }
void capsense_debug_stats_reset(void) { resets++; }
void led_ws2812_recovery_stats_get(led_ws2812_recovery_stats_t *out) { led_gets++; *out=fake_led; }
void usb_reporter_watchdog_stats_get(usb_reporter_watchdog_stats_t *out) { usb_gets++; *out=fake_usb; }
void button_reclosure_stats_get(button_reclosure_stats_t *out) { *out=fake_reclosure; }
void usb_reporter_touch_hid_stats_reset(void) { resets++; }
void usb_reporter_touch_hid_stats_snapshot(usb_touch_hid_stats_t *stats_out) { *stats_out=fake_touch; }
void usb_cdc_tx_stats_reset(void) { resets++; }
void usb_cdc_tx_stats_snapshot(usb_cdc_tx_stats_t *stats_out,uint32_t *high_depth_out,uint32_t *low_depth_out) {
    *stats_out=fake_cdc; *high_depth_out=0x0D0D0D0Du; *low_depth_out=0x0E0E0E0Eu;
}
/* Same limit as the real reply path: one Vendor HID report per reply. */
uint8_t serial_cdc_tx_enqueue_high(const uint8_t *buf,uint16_t len) {
    if(len==0u||len>VENDOR_REPORT_SIZE) return 0u;
    sent++; frame_len=len; memcpy(frame,buf,len); return 1u;
}

static void restart(void) {
    memset(&fake_guard,0,sizeof(fake_guard)); memset(&fake_capsense,0,sizeof(fake_capsense));
    memset(&fake_capsense_debug,0,sizeof(fake_capsense_debug)); memset(&fake_led,0,sizeof(fake_led));
    memset(&fake_usb,0,sizeof(fake_usb)); memset(&fake_cdc,0,sizeof(fake_cdc)); memset(&fake_touch,0,sizeof(fake_touch));
    memset(&fake_reclosure,0,sizeof(fake_reclosure));
    guard_gets=capsense_gets=led_gets=usb_gets=resets=sent=0; frame_len=0u; memset(frame,0xCC,sizeof(frame));
}
static void request(void (*handler)(const serial_command_context_t *),uint8_t cmd,const uint8_t *payload,uint8_t n) {
    uint8_t rx[64]={0}; serial_command_context_t ctx={0};
    rx[0]=0xFFu; rx[1]=cmd; rx[2]=n; if(n) memcpy(&rx[3],payload,n);
    for(uint8_t i=0u;i<(uint8_t)(3u+n);i++) rx[3u+n]=(uint8_t)(rx[3u+n]+rx[i]);
    ctx.data=rx; ctx.len=(uint8_t)(4u+n); handler(&ctx);
}
static int frame_is(uint8_t cmd,const uint8_t *payload,uint8_t n) {
    uint8_t sum=0u;
    CHECK(sent==1); CHECK(frame_len==(uint16_t)(n+4u));
    CHECK(frame[0]==0xFFu); CHECK(frame[1]==cmd); CHECK(frame[2]==n);
    for(uint8_t i=0u;i<n;i++) {
        if(frame[3u+i]!=payload[i]) { fprintf(stderr,"cmd 0x%02X payload[%u]=0x%02X, expected 0x%02X\n",cmd,i,frame[3u+i],payload[i]); return 1; }
    }
    for(uint16_t i=0u;i<(uint16_t)(n+3u);i++) sum=(uint8_t)(sum+frame[i]);
    CHECK(frame[3u+n]==sum); CHECK(frame[4u+n]==0xCCu);
    return 0;
}

int main(int argc,char **argv) {
    int test=(argc>1)?atoi(argv[1]):-1;
    restart();
    if(test==0) {
        /* Layout version 1, byte for byte. Neighbouring fields of every source
         * carry their own pattern, so a swapped or leaked field shows up. */
        static const uint8_t expected[57]={
            0x01,0x04,0x08,0x02,0x01,
            0xF5,0xC2,0x00,0x08, 0xED,0xFF,0xFF,0xFF,
            0x44,0x33,0x22,0x11,
            0xA4,0xA3,0xA2,0xA1, 0xB4,0xB3,0xB2,0xB1, 0xC4,0xC3,0xC2,0xC1,
            0xD4,0xD3,0xD2,0xD1, 0xE4,0xE3,0xE2,0xE1, 0xF4,0xF3,0xF2,0xF1,
            0x94,0x93,0x92,0x91, 0x84,0x83,0x82,0x81,
            0x74,0x73,0x72,0x71, 0x64,0x63,0x62,0x61};
        memset(&fake_capsense,0x5A,sizeof(fake_capsense));
        fake_guard.last_reset_cause=RESET_GUARD_CAUSE_WATCHDOG; fake_guard.last_fault_reason=RESET_GUARD_FAULT_STACK_OVERFLOW;
        fake_guard.consecutive_unhealthy=2u; fake_guard.watchdog_running=1u; fake_guard.safe_mode=0u;
        fake_guard.last_fault_pc=0x0800C2F5u; fake_guard.last_fault_lr=0xFFFFFFEDu;
        fake_capsense.ambiguous_frame_count=0x11223344u;
        fake_led.dma_error_count=0xA1A2A3A4u; fake_led.recovery_count=0xB1B2B3B4u; fake_led.timeout_recovery_count=0xC1C2C3C4u;
        fake_usb.cdc_abort_count=0xD1D2D3D4u; fake_usb.custom_abort_count=0xE1E2E3E4u; fake_usb.vendor_abort_count=0xF1F2F3F4u;
        fake_usb.keyboard_abort_count=0x91929394u; fake_usb.touch_abort_count=0x81828384u;
        fake_reclosure.swallowed_count=0x71727374u; fake_reclosure.delayed_count=0x61626364u;
        request(handle_serial_cmd_get_recovery_stats,SERIAL_CMD_GET_RECOVERY_STATS,NULL,0u);
        CHECK(SERIAL_CMD_GET_RECOVERY_STATS==0x2C);
        if(frame_is(0x2Cu,expected,sizeof(expected))) return 1;
        CHECK(guard_gets==1); CHECK(capsense_gets==1); CHECK(led_gets==1); CHECK(usb_gets==1); CHECK(resets==0);
        /* One reply = one Vendor HID report; the builder cap alone is not enough. */
        CHECK(frame_len<=VENDOR_REPORT_SIZE); CHECK(frame_len<=SERIAL_FRAME_BUILDER_CAP);
    } else if(test==1) {
        static const uint8_t running[][3]={{0u,0u,0x00u},{1u,0u,0x01u},{0u,1u,0x02u},{1u,1u,0x03u},{0x80u,0x40u,0x03u}};
        uint8_t zeros[57]={0}; zeros[0]=1u;
        /* A board that never recovered from anything: only the version is set. */
        request(handle_serial_cmd_get_recovery_stats,SERIAL_CMD_GET_RECOVERY_STATS,NULL,0u);
        if(frame_is(0x2Cu,zeros,sizeof(zeros))) return 1;
        for(size_t i=0;i<sizeof(running)/sizeof(running[0]);i++) {
            restart(); fake_guard.watchdog_running=running[i][0]; fake_guard.safe_mode=running[i][1];
            request(handle_serial_cmd_get_recovery_stats,SERIAL_CMD_GET_RECOVERY_STATS,NULL,0u);
            zeros[4]=running[i][2];
            if(frame_is(0x2Cu,zeros,sizeof(zeros))) return 1;
        }
    } else if(test==2) {
        /* The request has no payload. In particular the "01 = reset" form of the
         * other stats commands must not exist here: nothing the host sends may
         * clear the fault record or the recovery counters. */
        static const uint8_t payloads[][4]={{1u},{0u},{1u,0u,0u,0u}};
        static const uint8_t lengths[]={1u,1u,4u};
        for(size_t i=0;i<sizeof(lengths);i++) {
            restart(); fake_guard.last_fault_pc=0x08001234u;
            request(handle_serial_cmd_get_recovery_stats,SERIAL_CMD_GET_RECOVERY_STATS,payloads[i],lengths[i]);
            CHECK(sent==0); CHECK(resets==0);
        }
    } else if(test==3) {
        /* Frozen frames. capsense_uart_stats_t gained ambiguous_frame_count this
         * round; FF 18 must still be the 35 bytes the host tools parse. */
        static const uint8_t uart[35]={1,0,0,0, 2,0,0,0, 3,0,0,0, 4,0,0,0, 5,0,0,0, 6,0,0,0, 7,0,0,0, 8,0,0,0, 9,10,11};
        static const uint8_t reset=1u;
        fake_capsense.checksum_accept_count=1u; fake_capsense.rolling_checksum_accept_count=2u; fake_capsense.legacy_accept_count=3u;
        fake_capsense.short_packet_count=4u; fake_capsense.empty_packet_count=5u; fake_capsense.parse_fail_count=6u;
        fake_capsense.uart_error_count=7u; fake_capsense.auto_reset_count=8u; fake_capsense.protocol_version=9u;
        fake_capsense.legacy_payload_offset=10u; fake_capsense.rx_failure_streak=11u; fake_capsense.ambiguous_frame_count=0xDEADBEEFu;
        request(handle_serial_cmd_get_capsense_uart_stats,SERIAL_CMD_GET_CAPSENSE_UART_STATS,NULL,0u);
        if(frame_is(0x18u,uart,sizeof(uart))) return 1;
        CHECK(resets==0);
        restart(); request(handle_serial_cmd_get_usb_cdc_stats,SERIAL_CMD_GET_USB_CDC_STATS,NULL,0u);
        CHECK(sent==1); CHECK(frame[1]==0x19u); CHECK(frame[2]==0x38u); CHECK(frame_len==0x38u+4u);
        restart(); request(handle_serial_cmd_get_touch_hid_stats,SERIAL_CMD_GET_TOUCH_HID_STATS,NULL,0u);
        CHECK(sent==1); CHECK(frame[1]==0x29u); CHECK(frame[2]==0x30u); CHECK(frame_len==0x30u+4u);
        restart(); request(handle_serial_cmd_get_capsense_debug_stats,SERIAL_CMD_GET_CAPSENSE_DEBUG_STATS,NULL,0u);
        CHECK(sent==1); CHECK(frame[1]==0x26u); CHECK(frame[2]==0x14u); CHECK(frame_len==0x14u+4u);
        /* ...and their reset form still resets exactly their own counters. */
        restart(); request(handle_serial_cmd_get_capsense_uart_stats,SERIAL_CMD_GET_CAPSENSE_UART_STATS,&reset,1u);
        CHECK(sent==1); CHECK(resets==1); CHECK(frame[2]==0x23u);
    } else return 2;
    return 0;
}
