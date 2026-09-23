/* Host-native fixture for the complete AL94 USB device stack as the firmware
 * builds it: usb_device.c, usbd_desc.c, the core, the composite class, all five
 * classes, the custom/vendor HID interfaces and the real Target/usbd_conf.c are
 * compiled as separate translation units next to this file. Only the STM32
 * PCD HAL below them is fake (tests/native/usb_stack/main.h): every HAL_PCD_*
 * call is recorded, EP0 IN data is captured, and setup packets enter through
 * the real HAL_PCD_SetupStageCallback() exactly like the USB interrupt does.
 * No target hardware is involved.
 *
 * Case 0/1 boot as 1P/2P, enumerate like a host and print what the host would
 * read (descriptors, strings, report descriptors, container ID) plus the PMA
 * layout and endpoint opens; the Python side checks those against goldens and
 * layout rules. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_composite.h"
#include "usb_device.h"
#include "serial_protocol.h"

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); dump_events(); return 1; } } while (0)

extern USBD_HandleTypeDef hUsbDevice;
extern uint8_t USBD_Track_String_Index;
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *hpcd);
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *hpcd);

PCD_HandleTypeDef hpcd_USB_FS;
uint32_t usb_stack_fake_uid[3] = {0x00350041u, 0x33385104u, 0x20363850u};

/* ---- HAL_PCD recorder --------------------------------------------------- */
enum {
	EV_PMA, EV_OPEN, EV_CLOSE, EV_STALL, EV_CLRSTALL, EV_TX, EV_RX, EV_FLUSH,
	EV_ADDR, EV_START, EV_STOP
};
static const char *const event_names[] = {
	"PMA", "OPEN", "CLOSE", "STALL", "CLRSTALL", "TX", "RX", "FLUSH", "ADDR",
	"START", "STOP"
};

typedef struct {
	uint8_t kind;
	uint8_t ep;
	uint32_t a; /* PMA address, max packet size or length */
	uint32_t b; /* PMA kind or endpoint type */
} event_t;

static event_t events[512];
static unsigned event_count;
static uint8_t ep0_in[1024];
static uint32_t ep0_in_len;
static unsigned error_handler_calls;

static void record(uint8_t kind, uint8_t ep, uint32_t a, uint32_t b)
{
	if (event_count < (sizeof(events) / sizeof(events[0]))) {
		events[event_count].kind = kind;
		events[event_count].ep = ep;
		events[event_count].a = a;
		events[event_count].b = b;
		event_count++;
	}
}

static void dump_events(void)
{
	for (unsigned i = 0u; i < event_count; i++) {
		fprintf(stderr, "  %s ep=0x%02X a=%lu b=%lu\n", event_names[events[i].kind],
				events[i].ep, (unsigned long)events[i].a, (unsigned long)events[i].b);
	}
}

static PCD_EPTypeDef *pcd_ep(PCD_HandleTypeDef *hpcd, uint8_t ep_addr)
{
	return ((ep_addr & 0x80u) != 0u) ? &hpcd->IN_ep[ep_addr & 0x7u] : &hpcd->OUT_ep[ep_addr & 0x7u];
}

HAL_StatusTypeDef HAL_PCD_DeInit(PCD_HandleTypeDef *hpcd) { (void)hpcd; return HAL_OK; }
HAL_StatusTypeDef HAL_PCD_Start(PCD_HandleTypeDef *hpcd) { (void)hpcd; record(EV_START, 0u, 0u, 0u); return HAL_OK; }
HAL_StatusTypeDef HAL_PCD_Stop(PCD_HandleTypeDef *hpcd) { (void)hpcd; record(EV_STOP, 0u, 0u, 0u); return HAL_OK; }

HAL_StatusTypeDef HAL_PCD_SetAddress(PCD_HandleTypeDef *hpcd, uint8_t address)
{
	(void)hpcd;
	record(EV_ADDR, address, 0u, 0u);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_PCD_EP_Open(PCD_HandleTypeDef *hpcd, uint8_t ep_addr, uint16_t ep_mps, uint8_t ep_type)
{
	PCD_EPTypeDef *ep = pcd_ep(hpcd, ep_addr);

	ep->maxpacket = ep_mps;
	ep->type = ep_type;
	ep->is_stall = 0u;
	record(EV_OPEN, ep_addr, ep_mps, ep_type);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_PCD_EP_Close(PCD_HandleTypeDef *hpcd, uint8_t ep_addr)
{
	(void)hpcd;
	record(EV_CLOSE, ep_addr, 0u, 0u);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_PCD_EP_Flush(PCD_HandleTypeDef *hpcd, uint8_t ep_addr)
{
	(void)hpcd;
	record(EV_FLUSH, ep_addr, 0u, 0u);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_PCD_EP_SetStall(PCD_HandleTypeDef *hpcd, uint8_t ep_addr)
{
	pcd_ep(hpcd, ep_addr)->is_stall = 1u;
	record(EV_STALL, ep_addr, 0u, 0u);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_PCD_EP_ClrStall(PCD_HandleTypeDef *hpcd, uint8_t ep_addr)
{
	pcd_ep(hpcd, ep_addr)->is_stall = 0u;
	record(EV_CLRSTALL, ep_addr, 0u, 0u);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_PCD_EP_Transmit(PCD_HandleTypeDef *hpcd, uint8_t ep_addr, uint8_t *pBuf, uint32_t len)
{
	(void)hpcd;
	/* The core addresses EP0 IN as 0x00; the HAL treats both as EP0 IN. */
	if (((ep_addr & 0x7Fu) == 0u) && (len <= sizeof(ep0_in))) {
		if (len != 0u) {
			memcpy(ep0_in, pBuf, len);
		}
		ep0_in_len = len;
	}
	record(EV_TX, ep_addr, len, 0u);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_PCD_EP_Receive(PCD_HandleTypeDef *hpcd, uint8_t ep_addr, uint8_t *pBuf, uint32_t len)
{
	(void)hpcd;
	(void)pBuf;
	record(EV_RX, ep_addr, len, 0u);
	return HAL_OK;
}

uint32_t HAL_PCD_EP_GetRxCount(PCD_HandleTypeDef *hpcd, uint8_t ep_addr)
{
	(void)hpcd;
	(void)ep_addr;
	return 0u;
}

HAL_StatusTypeDef HAL_PCDEx_PMAConfig(PCD_HandleTypeDef *hpcd, uint16_t ep_addr, uint16_t ep_kind, uint32_t pmaadress)
{
	pcd_ep(hpcd, (uint8_t)ep_addr)->pmaadress = (uint16_t)pmaadress;
	record(EV_PMA, (uint8_t)ep_addr, pmaadress, ep_kind);
	return HAL_OK;
}

void HAL_Delay(uint32_t delay) { (void)delay; }
void Error_Handler(void) { error_handler_calls++; }

/* ---- Firmware collaborators the interfaces link against ---------------- */
void usb_reporter_notify_cdc_in_complete(uint8_t cdc_ch) { (void)cdc_ch; }
void usb_reporter_notify_custom_hid_in_complete(void) {}
void usb_reporter_notify_vendor_hid_in_complete(void) {}
void usb_reporter_notify_keyboard_hid_in_complete(void) {}
void usb_reporter_notify_touch_hid_in_complete(void) {}
void usb_reporter_notify_bus_reset_from_isr(void) {}
uint8_t usb_reporter_custom_hid_enqueue(const uint8_t *report, uint16_t len) { (void)report; (void)len; return 0u; }
uint8_t UsbTxGuard_Take(uint32_t timeout_ms) { (void)timeout_ms; return 1u; }
void UsbTxGuard_Give(void) {}
void command_notify_ready_from_isr(void) {}

uint8_t serial_command_feed_isr_transport(const uint8_t *data, uint16_t len, serial_command_transport_t transport)
{
	(void)data;
	(void)len;
	(void)transport;
	return 0u;
}

/* The real CDC interface (usbd_cdc_acm_if.c) needs FreeRTOS and the command
 * parser; this one records what the class hands it. */
static unsigned cdc_control_calls;
static uint8_t cdc_last_cmd;
static uint8_t cdc_rx_buf[64];
static int8_t fake_cdc_init(uint8_t ch)
{
	(void)ch;
	USBD_CDC_SetRxBuffer(ch, &hUsbDevice, cdc_rx_buf);
	return 0;
}
static int8_t fake_cdc_deinit(uint8_t ch) { (void)ch; return 0; }
static int8_t fake_cdc_control(uint8_t ch, uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
	(void)ch;
	(void)pbuf;
	(void)length;
	cdc_control_calls++;
	cdc_last_cmd = cmd;
	return 0;
}
static int8_t fake_cdc_receive(uint8_t ch, uint8_t *buf, uint32_t *len) { (void)ch; (void)buf; (void)len; return 0; }
static int8_t fake_cdc_tx_cplt(uint8_t ch, uint8_t *buf, uint32_t *len, uint8_t epnum)
{
	(void)ch;
	(void)buf;
	(void)len;
	(void)epnum;
	return 0;
}
USBD_CDC_ACM_ItfTypeDef USBD_CDC_ACM_fops = {
	fake_cdc_init, fake_cdc_deinit, fake_cdc_control, fake_cdc_receive, fake_cdc_tx_cplt
};

/* ---- Host side ----------------------------------------------------------- */
static void setup(uint8_t bm, uint8_t request, uint16_t value, uint16_t index, uint16_t length)
{
	uint8_t *packet = (uint8_t *)hpcd_USB_FS.Setup;

	packet[0] = bm;
	packet[1] = request;
	packet[2] = (uint8_t)value;
	packet[3] = (uint8_t)(value >> 8);
	packet[4] = (uint8_t)index;
	packet[5] = (uint8_t)(index >> 8);
	packet[6] = (uint8_t)length;
	packet[7] = (uint8_t)(length >> 8);
	HAL_PCD_SetupStageCallback(&hpcd_USB_FS);
}

static void clear_events(void)
{
	event_count = 0u;
	ep0_in_len = 0u;
}

static unsigned count_events(uint8_t kind, int ep)
{
	unsigned n = 0u;

	for (unsigned i = 0u; i < event_count; i++) {
		if ((events[i].kind == kind) && ((ep < 0) || (events[i].ep == (uint8_t)ep))) {
			n++;
		}
	}
	return n;
}

/* The firmware's boot order (main.c): MX_USB_PCD_Init() (Core/Src/usb.c; only
 * the fields the stack reads are set here), the role, then the device stack. */
static void boot(uint8_t role)
{
	hpcd_USB_FS.Init.dev_endpoints = 8u;
	hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
	USBD_SetControllerRole(role);
	MX_USB_DEVICE_Init();
}

static void enumerate(void)
{
	HAL_PCD_ResetCallback(&hpcd_USB_FS);
	setup(0x00u, USB_REQ_SET_ADDRESS, 5u, 0u, 0u);
	setup(0x00u, USB_REQ_SET_CONFIGURATION, 1u, 0u, 0u);
}

static void print_hex(const char *tag, int id, const uint8_t *data, uint32_t len)
{
	printf("%s %d ", tag, id);
	for (uint32_t i = 0u; i < len; i++) {
		printf("%02x", data[i]);
	}
	printf("\n");
}

/* One control read as a host issues it; the data stage lands in ep0_in.
 * Returns 0 if the device STALLed instead. */
static int control_read(uint8_t bm, uint8_t request, uint16_t value, uint16_t index)
{
	clear_events();
	setup(bm, request, value, index, 0xFFFFu);
	return count_events(EV_STALL, -1) == 0u;
}

static void print_read(const char *tag, int id, uint8_t bm, uint8_t request,
		uint16_t value, uint16_t index)
{
	if (control_read(bm, request, value, index)) {
		print_hex(tag, id, ep0_in, ep0_in_len);
	} else {
		printf("%s %d STALL\n", tag, id);
	}
}

static int case_dump(uint8_t role)
{
	uint8_t interfaces;

	clear_events();
	boot(role);
	for (unsigned i = 0u; i < event_count; i++) {
		if (events[i].kind == EV_PMA) {
			printf("PMA 0x%02x %lu %lu\n", events[i].ep, (unsigned long)events[i].b,
					(unsigned long)events[i].a);
		}
	}

	clear_events();
	enumerate();
	for (unsigned i = 0u; i < event_count; i++) {
		if (events[i].kind == EV_OPEN) {
			printf("OPEN 0x%02x %lu %lu\n", events[i].ep, (unsigned long)events[i].b,
					(unsigned long)events[i].a);
		}
	}
	CHECK(hUsbDevice.dev_state == USBD_STATE_CONFIGURED);

	print_read("DEV", 0, 0x80u, USB_REQ_GET_DESCRIPTOR, (uint16_t)(USB_DESC_TYPE_DEVICE << 8), 0u);
	print_read("CFG", 0, 0x80u, USB_REQ_GET_DESCRIPTOR, (uint16_t)(USB_DESC_TYPE_CONFIGURATION << 8), 0u);
	CHECK(ep0_in_len >= 9u);
	interfaces = ep0_in[4];

	/* Every string the device can name: the fixed ones, one per interface
	 * (USBD_Track_String_Index ends one past the last) and the MS OS string. */
	for (unsigned idx = 0u; idx < USBD_Track_String_Index; idx++) {
		print_read("STR", (int)idx, 0x80u, USB_REQ_GET_DESCRIPTOR,
				(uint16_t)((USB_DESC_TYPE_STRING << 8) | idx), 0x0409u);
	}
	print_read("STR", 0xEE, 0x80u, USB_REQ_GET_DESCRIPTOR,
			(uint16_t)((USB_DESC_TYPE_STRING << 8) | 0xEEu), 0u);

	for (unsigned itf = 0u; itf < interfaces; itf++) {
		print_read("RPT", (int)itf, 0x81u, USB_REQ_GET_DESCRIPTOR, 0x2200u, (uint16_t)itf);
	}
	print_read("CID", 0, 0xC0u, 0x21u, 0u, 6u);
	CHECK(error_handler_calls == 0u);
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	switch (test) {
	case 0: return case_dump(1u);
	case 1: return case_dump(2u);
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
