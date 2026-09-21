#include "mai2led.h"
#include "led_ws2812.h"
#include "led_state.h"
#include "led_fet.h"
#include "usart.h"
#include "critical_section.h"
#include <string.h>
#include <stdbool.h>

#define LED_RX_QUEUE_LENGTH 4u
#define LED_TX_QUEUE_LENGTH 8u
#define LED_STREAM_BUFFER_SIZE 128u
/* led_command_length() max: payload layout unknown, do not validate.
 * Never a real Length: the parser rejects anything above sizeof(req.bytes) - 4. */
#define LED_CMD_LENGTH_ANY 0xFFu

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
uint8_t dummyEEPRom[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
PacketReq req;
PacketRes res;

uint8_t led_uart_buffer_rx[64];

typedef struct {
    uint8_t len;
    uint8_t data[64];
} LedRxFrame;

typedef struct {
    uint8_t len;
    uint8_t data[64];
} LedTxFrame;

static LedRxFrame led_rx_queue[LED_RX_QUEUE_LENGTH];
static volatile uint8_t led_rx_head = 0;
static volatile uint8_t led_rx_tail = 0;
static volatile uint8_t led_rx_count = 0;
static volatile uint8_t led_uart_rx_restart_pending = 0u;
static LedTxFrame led_tx_queue[LED_TX_QUEUE_LENGTH];
static volatile uint8_t led_tx_head = 0u;
static volatile uint8_t led_tx_tail = 0u;
static volatile uint8_t led_tx_count = 0u;
static volatile uint8_t led_uart_tx_active = 0u;
static uint8_t led_stream_buffer[LED_STREAM_BUFFER_SIZE];
static uint16_t led_stream_len = 0u;

static uint8_t led_uart_start_receive_to_idle(void)
{
	HAL_StatusTypeDef status;

	status = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, led_uart_buffer_rx, 64);
	if (status != HAL_OK) {
		return 0u;
	}

	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
	return 1u;
}

static uint8_t led_rx_frame_pop(LedRxFrame *frame)
{
    uint32_t primask;

    if (frame == NULL) {
        return 0;
    }

    primask = critical_section_enter();
    if (led_rx_count == 0u) {
        critical_section_exit(primask);
        return 0;
    }

    *frame = led_rx_queue[led_rx_tail];
    led_rx_tail = (uint8_t) ((led_rx_tail + 1u) % LED_RX_QUEUE_LENGTH);
    led_rx_count--;
    critical_section_exit(primask);

    return 1;
}

void LED_UART_Init(){
	led_ws2812_reset();
	led_rx_head = 0;
	led_rx_tail = 0;
	led_rx_count = 0;
	led_uart_rx_restart_pending = 0u;
	led_tx_head = 0u;
	led_tx_tail = 0u;
	led_tx_count = 0u;
	led_uart_tx_active = 0u;
	led_stream_len = 0u;
	if (led_uart_start_receive_to_idle() == 0u) {
		led_uart_rx_restart_pending = 1u;
	}
}

static uint8_t led_tx_enqueue(const uint8_t *data, uint8_t len)
{
	uint32_t primask;
	LedTxFrame *frame;

	if ((data == NULL) || (len == 0u) || (len > sizeof(led_tx_queue[0].data))) {
		return 0u;
	}

	primask = critical_section_enter();
	if (led_tx_count >= LED_TX_QUEUE_LENGTH) {
		critical_section_exit(primask);
		return 0u;
	}
	frame = &led_tx_queue[led_tx_head];
	frame->len = len;
	memcpy(frame->data, data, len);
	led_tx_head = (uint8_t)((led_tx_head + 1u) % LED_TX_QUEUE_LENGTH);
	led_tx_count++;
	critical_section_exit(primask);
	return 1u;
}

static void led_uart_service_tx(void)
{
	HAL_StatusTypeDef status;
	LedTxFrame *frame;
	uint32_t primask;

	primask = critical_section_enter();
	if ((led_uart_tx_active != 0u) || (led_tx_count == 0u)) {
		critical_section_exit(primask);
		return;
	}
	frame = &led_tx_queue[led_tx_tail];
	led_uart_tx_active = 1u;
	critical_section_exit(primask);

	/* The queue tail remains owned until TxCplt, so DMA never observes a buffer
	 * being rebuilt for a later response. */
	status = HAL_UART_Transmit_DMA(&huart1, frame->data, frame->len);
	if (status != HAL_OK) {
		primask = critical_section_enter();
		led_uart_tx_active = 0u;
		critical_section_exit(primask);
	}
}

void LED_UART_NotifyTxComplete(void)
{
	uint32_t primask = critical_section_enter();

	if ((led_uart_tx_active != 0u) && (led_tx_count != 0u)) {
		led_tx_tail = (uint8_t)((led_tx_tail + 1u) % LED_TX_QUEUE_LENGTH);
		led_tx_count--;
	}
	led_uart_tx_active = 0u;
	critical_section_exit(primask);
}

void LED_UART_NotifyTxAbort(void)
{
	uint32_t primask = critical_section_enter();

	/* Keep the queue tail for a task-context retry after HAL_UART_DMAStop(). */
	led_uart_tx_active = 0u;
	critical_section_exit(primask);
}

void LED_UART_RequestRxRestart(void)
{
	led_uart_rx_restart_pending = 1u;
}

uint8_t led_packet_check(uint8_t* data, uint8_t len, uint8_t* consumed) {
	bool escape = false;
	uint8_t raw_pos = 0;
	uint8_t sync_pos;
	uint8_t req_pos = 0;
	uint8_t checksum = 0;
	uint8_t expected_len = 0xFF;
	*consumed = 0;

	/* find sync */
	while(raw_pos < len && data[raw_pos] != Sync){
		raw_pos++;
	}
	if(raw_pos >= len){
		*consumed = len;
		return 0;
	}
	sync_pos = raw_pos;
	raw_pos++; // skip Sync
	memset(&req, 0, sizeof(req));

	/* decode payload */
	while(raw_pos < len){
		if(data[raw_pos] == Sync){
			/* Sync is always escaped inside a frame, so a raw one can only open a
			 * new frame: the frame being decoded lost its tail (UART error,
			 * dropped DMA chunk). Decoding through it would eat the head of the
			 * next valid command to satisfy the stale Length and lose that one
			 * too. Drop the partial frame (also on the malformed Marker+Sync) and
			 * restart at this Sync; raw_pos > sync_pos, so the caller advances. */
			*consumed = raw_pos;
			return 0;
		}
		if((escape == false) && (data[raw_pos] == Marker)){
			escape = true;
			raw_pos++;
			continue;
		}
		if (req_pos >= sizeof(req.bytes)) {
			*consumed = raw_pos;
			return 0;
		}
		uint8_t byte = data[raw_pos];
		if(escape){
			byte += 1;
			escape = false;
		}
		req.bytes[req_pos] = byte;
		checksum += req.bytes[req_pos];
		raw_pos++;
		req_pos++;

		if(req_pos == 3){
			expected_len = req.length;
			/* sanity: avoid buffer overflow */
			if(expected_len > sizeof(req.bytes) - 4){
				*consumed = raw_pos;
				return 0;
			}
		}

		if(expected_len != 0xFF && req_pos == expected_len + 3){
			break; // next byte is checksum
		}
	}

	if(raw_pos >= len || expected_len == 0xFF){
		/* Preserve a frame split across ReceiveToIdle callbacks. Bytes before
		 * Sync are disposable; bytes from Sync onward remain in the stream. */
		*consumed = sync_pos;
		return 0;
	}

	/* read checksum (supports escaped checksum) */
	if(data[raw_pos] == Marker){
		raw_pos++;
		if(raw_pos >= len){
			*consumed = sync_pos;
			return 0;
		}
		escape = true;
	}
	if(data[raw_pos] == Sync){
		/* The checksum is escaped like any other byte: a raw Sync here is the
		 * next frame, not a checksum to compare and consume. */
		*consumed = raw_pos;
		return 0;
	}
	req.bytes[req_pos] = escape ? (uint8_t)(data[raw_pos] + 1u) : data[raw_pos];
	raw_pos++;
	*consumed = raw_pos;

	return (checksum == req.bytes[expected_len + 3]) ? req.cmd : 0;
}

uint8_t led_packet_write(void) {
  uint8_t checksum = 0, len = 0;
  uint8_t write_buffer[64] = {0};
  uint8_t current_pos = 1u;
  uint8_t queued = 0u;
  if (res.cmd == 0) {
    return 0u;
  }
  write_buffer[0] = Sync;
  while (len <= res.length + 3) {
    uint8_t w;
    if (len == res.length + 3) {
      w = checksum;
    } else {
      w = res.bytes[len];
      checksum += w;
    }
    if (w == 0xE0 || w == 0xD0) {
		if ((uint16_t)current_pos + 2u > sizeof(write_buffer)) {
			goto done;
		}
		write_buffer[current_pos++] = Marker;
		write_buffer[current_pos++] = (uint8_t)(w - 1u);
    } else {
		if (current_pos >= sizeof(write_buffer)) {
			goto done;
		}
		write_buffer[current_pos++] = w;
    }
    len++;
  }
  queued = led_tx_enqueue(write_buffer, current_pos);
done:
  res.cmd = 0;
  memset(res.bytes,0,sizeof(res.bytes));
  return queued;
}

void res_init(uint8_t length, uint8_t status, uint8_t report) {
  res.dstNodeID = req.srcNodeID;
  res.srcNodeID = req.dstNodeID;
  res.length = 3 + length;
  res.status = status;
  res.cmd = req.cmd;
  res.report = report;
}

uint8_t LED_RxFramePush(const uint8_t *data, uint16_t len)
{
    uint32_t primask;
    LedRxFrame *frame;

    if ((data == NULL) || (len == 0u) || (len > sizeof(led_uart_buffer_rx))) {
        return 0;
    }

    primask = critical_section_enter();
    if (led_rx_count >= LED_RX_QUEUE_LENGTH) {
        critical_section_exit(primask);
        return 0;
    }

    frame = &led_rx_queue[led_rx_head];
    frame->len = (uint8_t) len;
    memcpy(frame->data, data, len);
    led_rx_head = (uint8_t) ((led_rx_head + 1u) % LED_RX_QUEUE_LENGTH);
    led_rx_count++;
    critical_section_exit(primask);

    return 1;
}

/* Accepted Length range of a command. Length counts the opcode, so min is at
 * least 1 for every command; min 0 marks an opcode outside the command set. */
typedef struct {
	uint8_t min;
	uint8_t max;
} LedCmdLength;

/* Length policy: strict only on evidence. v1.6.1 introduced this check with a
 * guessed Length 7 for SetLedGs8BitMulti and so answered ParamError to every
 * multi-button colour command of the real game, which sends 8. A bus capture
 * of the game (Sucareto/Mai2Touch, Mai2LED-Data.txt; the native mai2led test
 * replays it) pins 0x10, 0x31, 0x32, 0x33, 0x39, 0x3B, 0x3C, 0x3F, 0x7C, 0xF0,
 * 0xF1 and 0xF3. The other strict rows are what their handler reads, or 1 for
 * a command that carries nothing. */
static LedCmdLength led_command_length(uint8_t cmd)
{
	switch (cmd) {
	case ResetCommand:
	case SetEnableResponse:
	case SetDisableResponse:
	case SetDcUpdate:
		return (LedCmdLength){1u, 1u};
	case SetDc:
		/* Captured with 7: start, end, skip and three values, no speed byte.
		 * Acknowledged no-op. */
		return (LedCmdLength){7u, 7u};
	case SetTimeout:
	case SetLedDirect:
	case SetBootMode:
		/* Acknowledged no-ops the capture never shows; the payload PacketReq
		 * declares for them (1, 33 and 0 bytes) is as much a guess as that 7
		 * was. A wrong strict Length would turn a start-up sequence that v1.6.0
		 * acknowledged into a ParamError, the checksum already guards the
		 * frame, and nothing here reads the payload. */
		return (LedCmdLength){1u, LED_CMD_LENGTH_ANY};
	case SetLedGs8Bit: return (LedCmdLength){5u, 5u};
	case SetLedGs8BitMulti:
		/* Captured with 8: start, end, skip, R, G, B and a speed byte that only
		 * the Fade variant uses. 7 is a host that leaves the unused byte out. */
		return (LedCmdLength){7u, 8u};
	case SetLedGs8BitMultiFade: return (LedCmdLength){8u, 8u};
	case SetLedFet: return (LedCmdLength){4u, 4u};
	case SetLedGsUpdate: return (LedCmdLength){1u, 1u};
	case SetEEPRom: return (LedCmdLength){3u, 3u};
	case GetEEPRom: return (LedCmdLength){2u, 2u};
	case GetBoardInfo:
	case GetBoardStatus:
	case GetFirmSum:
	case GetProtocolVersion:
		return (LedCmdLength){1u, 1u};
	default:
		return (LedCmdLength){0u, 0u};
	}
}

void LED_Task_Process(const uint8_t *data, uint16_t len){
	uint16_t offset = 0u;

	if ((data == NULL) || (len == 0u)) {
		return;
	}
	if (len > LED_STREAM_BUFFER_SIZE) {
		data += len - LED_STREAM_BUFFER_SIZE;
		len = LED_STREAM_BUFFER_SIZE;
	}
	if ((led_stream_len + len) > LED_STREAM_BUFFER_SIZE) {
		uint16_t drop = (uint16_t)(led_stream_len + len - LED_STREAM_BUFFER_SIZE);
		memmove(led_stream_buffer, led_stream_buffer + drop, led_stream_len - drop);
		led_stream_len = (uint16_t)(led_stream_len - drop);
	}
	memcpy(led_stream_buffer + led_stream_len, data, len);
	led_stream_len = (uint16_t)(led_stream_len + len);

	while(offset < led_stream_len){
		uint8_t consumed = 0;
		uint8_t cmd = led_packet_check(led_stream_buffer + offset,
				(uint8_t)(led_stream_len - offset), &consumed);
		offset += consumed;
		if(consumed == 0){
			break;
		}
		if(cmd == 0){
			continue;
		}
		{
			LedCmdLength length = led_command_length(cmd);
			if (length.min == 0u) {
				res_init(0u, AckStatus_Ok, AckReport_CommandUnknown);
				(void)led_packet_write();
				continue;
			}
			/* min >= 1 also rejects Length 0 for an unvalidated payload: there
			 * "cmd" is really the checksum byte, not an opcode. */
			if ((req.length < length.min) || (req.length > length.max)) {
				res_init(0u, AckStatus_Ok, AckReport_ParamError);
				(void)led_packet_write();
				continue;
			}
		}
		switch(cmd){
		case ResetCommand:
		case SetTimeout:
		case SetDcUpdate:
		case SetDc:
		case SetEnableResponse:
		case SetDisableResponse:
		case SetLedDirect:
		case SetBootMode:
			/* Preserve pre-1.6.1 initialization compatibility. These commands
			 * have historically been acknowledged no-ops on this controller;
			 * they do not reset the MCU or change response/Dot Correction state,
			 * arm a host timeout, write LEDs or - above all - enter a bootloader.
			 * The reply carries no payload, which is what v1.6.0 sent for them. */
			res_init(0u, AckStatus_Ok, AckReport_Ok);
			break;
		case SetLedGs8Bit:
			if (req.index < BUTTON_LED_COUNT) {
				LED_NotifyHostControl(HAL_GetTick());
				set_led_immediate(req.index, req.color[0], req.color[1], req.color[2]);
				res_init(0,AckStatus_Ok,AckReport_Ok);
			} else {
				res_init(0,AckStatus_Ok,AckReport_ParamError);
			}
			break;
		case SetLedGs8BitMulti:
		{
			/* Never read req.speed here: with Length 7 it holds the checksum. */
			uint8_t count = resolve_multi_len(req.start, req.end);
			if ((req.start >= BUTTON_LED_COUNT) && (count == 0u)) {
				res_init(0,AckStatus_Ok,AckReport_ParamError);
			} else {
				LED_NotifyHostControl(HAL_GetTick());
				for(uint8_t i = 0; i < count; i++){
					set_led_immediate(req.start + i, req.Multi_color[0], req.Multi_color[1], req.Multi_color[2]);
				}
				res_init(0,AckStatus_Ok,AckReport_Ok);
			}
			break;
		}
		case SetLedGs8BitMultiFade:
		{
			uint8_t count = resolve_multi_len(req.start, req.end);
			if ((req.start >= BUTTON_LED_COUNT) && (count == 0u)) {
				res_init(0,AckStatus_Ok,AckReport_ParamError);
			} else {
				LED_NotifyHostControl(HAL_GetTick());
				for(uint8_t i = 0; i < count; i++){
					schedule_led_fade(req.start + i, req.Multi_color[0], req.Multi_color[1], req.Multi_color[2], req.speed);
				}
				res_init(0,AckStatus_Ok,AckReport_Ok);
			}
			break;
		}
		case SetLedFet:
			FET_LED_Update(req.BodyLed, req.ExtLed, req.SideLed);
			res_init(0,AckStatus_Ok,AckReport_Ok);
			break;
		case SetLedGsUpdate:
			LED_NotifyHostControl(HAL_GetTick());
			start_pending_fades();
			LED_refresh();
			res_init(0,AckStatus_Ok,AckReport_Ok);
			break;
		case SetEEPRom:
			if (req.Set_adress < sizeof(dummyEEPRom)) {
				dummyEEPRom[req.Set_adress] = req.writeData;
				res_init(0,AckStatus_Ok,AckReport_Ok);
			} else {
				res_init(0,AckStatus_Ok,AckReport_ParamError);
			}
			break;
		case GetEEPRom:
			//GetEEPRom
			if (req.Get_adress < sizeof(dummyEEPRom)) {
				res.eepData = dummyEEPRom[req.Get_adress];
				res_init(1,AckStatus_Ok,AckReport_Ok);
			} else {
				res_init(0,AckStatus_Ok,AckReport_ParamError);
			}
			break;
		case GetBoardInfo:
			  memcpy(res.boardNo, "15070-04", 8);
			  res.boardNo[8] = 0xFF;
			  res.firmRevision = 144;
			  res_init(10,AckStatus_Ok,AckReport_Ok);
			break;
		case GetBoardStatus:
			res.timeoutStat = 0;
			res.timeoutSec = 1;
			res.pwmIo = 0;
			res.fetTimeout = 0;
			res_init(4,AckStatus_Ok,AckReport_Ok);
			break;
		case GetFirmSum:
			res.sum_upper = 0;
			res.sum_lower = 0;
			res_init(2,AckStatus_Ok,AckReport_Ok);
			break;
		case GetProtocolVersion:
			res.appliMode = 1;         // IsNeedFirmUpdate = false
			res.major = 1;
			res.minor = 1;
			res_init(3,AckStatus_Ok,AckReport_Ok);
			break;
		default:
			res_init(0,AckStatus_Ok,AckReport_CommandUnknown);
		}
		(void)led_packet_write();
	}

	if (offset != 0u) {
		memmove(led_stream_buffer, led_stream_buffer + offset,
				led_stream_len - offset);
		led_stream_len = (uint16_t)(led_stream_len - offset);
	}
	led_uart_service_tx();
}

void LED_Task_ProcessPending(void)
{
    LedRxFrame frame;

	led_uart_service_tx();

    if (led_uart_rx_restart_pending != 0u) {
        if (led_uart_start_receive_to_idle() != 0u) {
            led_uart_rx_restart_pending = 0u;
        }
    }

    while (led_rx_frame_pop(&frame)) {
        LED_Task_Process(frame.data, frame.len);
    }
	led_uart_service_tx();
}
