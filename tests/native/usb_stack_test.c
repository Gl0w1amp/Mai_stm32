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
 * layout rules. Cases 2+ check how endpoint-recipient requests are answered. */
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

/* The real HAL indexes IN_ep/OUT_ep[8] with the number the core hands it:
 * HAL_PCD_EP_SetStall does not mask an OUT address at all, the other calls
 * alias it onto another endpoint's register. A number of 8 or more is never
 * right, so it is counted here and lands in a scratch slot instead of being
 * masked into range. */
static unsigned hal_bad_endpoints;
static PCD_EPTypeDef scratch_ep;

static PCD_EPTypeDef *pcd_ep(PCD_HandleTypeDef *hpcd, uint8_t ep_addr)
{
	uint8_t num = (uint8_t)(ep_addr & 0x7Fu);

	if (num >= 8u) {
		hal_bad_endpoints++;
		return &scratch_ep;
	}
	return ((ep_addr & 0x80u) != 0u) ? &hpcd->IN_ep[num] : &hpcd->OUT_ep[num];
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
void usb_sof_sync_on_sof_isr(void) {}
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

/* Every endpoint address the device opened (in open order), then two it does
 * not have; returns the number of real ones. */
static unsigned endpoint_list(uint8_t *out, unsigned *total)
{
	unsigned n = 0u;

	for (unsigned i = 0u; i < event_count; i++) {
		if ((events[i].kind == EV_OPEN) && ((events[i].ep & 0x7Fu) != 0u)) {
			out[n++] = events[i].ep;
		}
	}
	out[n] = 0x03u;
	out[n + 1u] = 0x87u;
	*total = n + 2u;
	return n;
}

/* A host clears ENDPOINT_HALT (Windows resets a pipe this way; usbser does it
 * on the CDC bulk pipes around a COM port open). On a real endpoint the
 * request must complete: the halt is cleared, one zero-length status packet is
 * queued on EP0 and nothing STALLs afterwards. For an endpoint the device does
 * not have, the answer is the core's business, but a STALL after the status
 * was queued is never right. */
static int case_clear_halt_completes(void)
{
	uint8_t eps[16];
	unsigned real;
	unsigned total;

	boot(1u);
	clear_events();
	enumerate();
	real = endpoint_list(eps, &total);
	CHECK(real > 0u);
	for (unsigned i = 0u; i < total; i++) {
		int ok;

		clear_events();
		setup(0x02u, USB_REQ_CLEAR_FEATURE, USB_FEATURE_EP_HALT, eps[i], 0u);
		if (i < real) {
			ok = (count_events(EV_STALL, -1) == 0u) && (count_events(EV_TX, 0x00) == 1u) &&
					(ep0_in_len == 0u) && (count_events(EV_CLRSTALL, eps[i]) == 1u);
		} else {
			ok = (count_events(EV_STALL, -1) == 0u) || (count_events(EV_TX, 0x00) == 0u);
		}
		if (!ok) {
			fprintf(stderr, "CLEAR_FEATURE(ENDPOINT_HALT) on 0x%02X:\n", eps[i]);
			dump_events();
			return 1;
		}
	}
	CHECK(cdc_control_calls == 0u);
	return 0;
}

/* The halt a host set is really gone afterwards (GET_STATUS reads it back). */
static int case_halt_round_trip_on_cdc_out(void)
{
	boot(1u);
	enumerate();

	clear_events();
	setup(0x02u, USB_REQ_SET_FEATURE, USB_FEATURE_EP_HALT, 0x02u, 0u);
	CHECK(count_events(EV_STALL, 0x02) == 1);
	CHECK(control_read(0x82u, USB_REQ_GET_STATUS, 0u, 0x02u));
	CHECK((ep0_in_len == 2u) && (ep0_in[0] == 1u) && (ep0_in[1] == 0u));

	clear_events();
	setup(0x02u, USB_REQ_CLEAR_FEATURE, USB_FEATURE_EP_HALT, 0x02u, 0u);
	CHECK(count_events(EV_STALL, -1) == 0u);
	CHECK(count_events(EV_TX, 0x00) == 1u);
	CHECK(control_read(0x82u, USB_REQ_GET_STATUS, 0u, 0x02u));
	CHECK((ep0_in_len == 2u) && (ep0_in[0] == 0u) && (ep0_in[1] == 0u));
	return 0;
}

/* No class here defines a class or vendor request addressed to an endpoint;
 * such a request is a Request Error (STALL), never a request some interface
 * happens to own because its number equals the endpoint address. */
static int case_class_request_to_endpoint_stalls(void)
{
	uint8_t eps[16];
	unsigned total;

	boot(1u);
	clear_events();
	enumerate();
	(void)endpoint_list(eps, &total);
	for (unsigned i = 0u; i < total; i++) {
		static const uint8_t types[] = {0x22u, 0x42u}; /* class, vendor; host-to-device */

		for (unsigned t = 0u; t < 2u; t++) {
			clear_events();
			/* 0x22 = CDC SET_CONTROL_LINE_STATE; the old routing handed it to
			 * the CDC for "interface" 3/4 and answered nothing for 0x8x. */
			setup(types[t], 0x22u, 0x0003u, eps[i], 0u);
			if ((count_events(EV_STALL, 0x80) != 1u) || (count_events(EV_TX, -1) != 0u)) {
				fprintf(stderr, "bmRequest 0x%02X to endpoint 0x%02X:\n", types[t], eps[i]);
				dump_events();
				return 1;
			}
		}
	}
	CHECK(cdc_control_calls == 0u);
	return 0;
}

/* Interface-recipient requests keep their routing: the CDC gets its line
 * state, every HID interface answers SET_IDLE, the container ID still works. */
static int case_interface_requests_still_route(void)
{
	boot(1u);
	enumerate();

	clear_events();
	setup(0x21u, 0x22u, 0x0003u, 3u, 0u);
	CHECK((cdc_control_calls == 1u) && (cdc_last_cmd == 0x22u));
	CHECK((count_events(EV_STALL, -1) == 0u) && (count_events(EV_TX, 0x00) == 1u));

	for (uint16_t itf = 0u; itf < 6u; itf++) {
		if (itf == 3u || itf == 4u) {
			continue;
		}
		clear_events();
		setup(0x21u, 0x0Au, 0u, itf, 0u);
		CHECK((count_events(EV_STALL, -1) == 0u) && (count_events(EV_TX, 0x00) == 1u));
	}

	CHECK(control_read(0xC0u, 0x21u, 0u, 6u));
	CHECK(ep0_in_len == 24u);
	return 0;
}

/* Endpoint addresses the device never opens: directions of an endpoint that
 * only has the other one, numbers past the eight registers, reserved bits 4-6
 * set. The core used to hand them on unchecked: SET_FEATURE(HALT) on 0x0A
 * wrote OUT_ep[10] in the HAL and halted the CDC bulk OUT, GET_STATUS on 0x12
 * wrote and returned ep_out[18], CLEAR_FEATURE(HALT) on 0x08 re-armed EP0 OUT. */
static const uint8_t missing_eps[] = {
	0x03u, 0x06u, 0x87u, 0x08u, 0x0Au, 0x0Fu, 0x12u, 0x7Fu, 0x88u, 0x8Au, 0x92u, 0xFFu
};

/* A Request Error and nothing else: EP0 STALLed both ways, no data or status
 * stage, no halt set or cleared anywhere, no endpoint number the HAL cannot
 * hold. */
static int request_error_only(uint8_t bm, uint8_t request, uint16_t value, uint8_t ep,
		uint16_t length)
{
	clear_events();
	hal_bad_endpoints = 0u;
	setup(bm, request, value, ep, length);
	if ((count_events(EV_STALL, 0x80) != 1u) || (count_events(EV_STALL, 0x00) != 1u) ||
			(count_events(EV_STALL, -1) != 2u) || (count_events(EV_CLRSTALL, -1) != 0u) ||
			(count_events(EV_TX, -1) != 0u) || (hal_bad_endpoints != 0u)) {
		fprintf(stderr, "request 0x%02X (bmRequest 0x%02X) to endpoint 0x%02X, %u bad HAL endpoint(s):\n",
				request, bm, ep, hal_bad_endpoints);
		dump_events();
		return 1;
	}
	return 0;
}

static int endpoint_requests_are_request_errors(const uint8_t *eps, unsigned count)
{
	for (unsigned i = 0u; i < count; i++) {
		if ((request_error_only(0x02u, USB_REQ_SET_FEATURE, USB_FEATURE_EP_HALT, eps[i], 0u) != 0) ||
				(request_error_only(0x02u, USB_REQ_CLEAR_FEATURE, USB_FEATURE_EP_HALT, eps[i], 0u) != 0) ||
				(request_error_only(0x82u, USB_REQ_GET_STATUS, 0u, eps[i], 2u) != 0)) {
			return 1;
		}
	}
	return 0;
}

/* Configured: every standard request for a missing endpoint is a Request Error
 * (USB 2.0 9.4), and afterwards every real endpoint is still un-halted and the
 * device still answers. */
static int case_missing_endpoint_requests_when_configured(void)
{
	uint8_t eps[16];
	unsigned real;
	unsigned total;

	boot(1u);
	clear_events();
	enumerate();
	real = endpoint_list(eps, &total);
	CHECK(real > 0u);
	CHECK(endpoint_requests_are_request_errors(missing_eps, sizeof(missing_eps)) == 0);
	CHECK(hUsbDevice.dev_state == USBD_STATE_CONFIGURED);
	for (unsigned i = 0u; i < real; i++) {
		CHECK(control_read(0x82u, USB_REQ_GET_STATUS, 0u, eps[i]));
		CHECK((ep0_in_len == 2u) && (ep0_in[0] == 0u) && (ep0_in[1] == 0u));
	}
	for (unsigned n = 0u; n < 8u; n++) {
		CHECK((hpcd_USB_FS.IN_ep[n].is_stall == 0u) || (n == 0u));
		CHECK((hpcd_USB_FS.OUT_ep[n].is_stall == 0u) || (n == 0u));
	}
	CHECK(control_read(0x80u, USB_REQ_GET_DESCRIPTOR, (uint16_t)(USB_DESC_TYPE_DEVICE << 8), 0u));
	CHECK(ep0_in_len == 18u);
	return 0;
}

/* Addressed (before SET_CONFIGURATION): no endpoint but EP0 exists yet, so the
 * CDC bulk OUT 0x02 is a Request Error too, as are the missing ones. */
static int case_missing_endpoint_requests_when_addressed(void)
{
	static const uint8_t cdc_out = 0x02u;

	boot(1u);
	HAL_PCD_ResetCallback(&hpcd_USB_FS);
	setup(0x00u, USB_REQ_SET_ADDRESS, 5u, 0u, 0u);
	CHECK(hUsbDevice.dev_state == USBD_STATE_ADDRESSED);
	CHECK(endpoint_requests_are_request_errors(missing_eps, sizeof(missing_eps)) == 0);
	CHECK(endpoint_requests_are_request_errors(&cdc_out, 1u) == 0);
	CHECK(hUsbDevice.dev_state == USBD_STATE_ADDRESSED);
	return 0;
}

/* A class OUT request to the CDC interface arms EP0 to receive its data stage
 * into hcdc->data[] (512 bytes). SET_LINE_CODING (7 bytes) still is; a request
 * with a longer data stage must be a Request Error, not received past it. */
static int case_cdc_class_out_length_is_bounded(void)
{
	static const uint16_t too_long[] = {8u, 64u, 512u, 576u, 0xFFFFu};

	boot(1u);
	enumerate();
	clear_events();
	cdc_control_calls = 0u;
	setup(0x21u, 0x20u, 0u, 3u, 7u); /* SET_LINE_CODING, CDC interface 3 */
	CHECK(count_events(EV_RX, 0x00) == 1u);
	CHECK(events[event_count - 1u].kind == EV_RX && events[event_count - 1u].a == 7u);
	CHECK(count_events(EV_STALL, -1) == 0u);
	for (unsigned i = 0u; i < sizeof(too_long) / sizeof(too_long[0]); i++) {
		clear_events();
		setup(0x21u, 0x20u, 0u, 3u, too_long[i]);
		if ((count_events(EV_RX, 0x00) != 0u) || (count_events(EV_STALL, 0x80) != 1u) ||
				(count_events(EV_TX, -1) != 0u)) {
			fprintf(stderr, "wLength %u:\n", too_long[i]);
			dump_events();
			return 1;
		}
	}
	CHECK(cdc_control_calls == 0u);
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	switch (test) {
	case 0: return case_dump(1u);
	case 1: return case_dump(2u);
	case 2: return case_clear_halt_completes();
	case 3: return case_halt_round_trip_on_cdc_out();
	case 4: return case_class_request_to_endpoint_stalls();
	case 5: return case_interface_requests_still_route();
	case 6: return case_missing_endpoint_requests_when_configured();
	case 7: return case_missing_endpoint_requests_when_addressed();
	case 8: return case_cdc_class_out_length_is_bounded();
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
