/* Host stand-in for Core/Inc/main.h, used only by usb_stack_test.c.
 *
 * The AL94 USB stack reaches the STM32 HAL through main.h (usbd_conf.h and
 * usb.h include it). This header replaces the HAL with the few PCD types and
 * calls that the real usbd_conf.c, core and classes use, so the complete stack
 * compiles on the host. Only the fields the stack touches exist; the fixture
 * implements the HAL_PCD_* calls as recorders. */
#ifndef USB_STACK_HOST_MAIN_H
#define USB_STACK_HOST_MAIN_H

#include <stddef.h>
#include <stdint.h>

#define __IO volatile
#define __STATIC_INLINE static inline
#define __PACKED __attribute__((packed, aligned(1))) /* as in cmsis_gcc.h */
#define UNUSED(X) (void)(X)

typedef enum {
	HAL_OK = 0x00U,
	HAL_ERROR = 0x01U,
	HAL_BUSY = 0x02U,
	HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

/* Values as in stm32g4xx_hal_pcd.h / stm32g4xx_ll_usb.h. */
#define PCD_SPEED_FULL 2U
#define PCD_SNG_BUF 0U
#define PCD_DBL_BUF 1U

typedef struct {
	uint8_t num;
	uint8_t is_in;
	uint8_t is_stall;
	uint8_t type;
	uint16_t pmaadress;
	uint32_t maxpacket;
	uint8_t *xfer_buff;
	uint32_t xfer_len;
} PCD_EPTypeDef;

typedef struct {
	uint32_t dev_endpoints;
	uint32_t speed;
	uint32_t low_power_enable;
} PCD_InitTypeDef;

typedef struct {
	void *Instance;
	PCD_InitTypeDef Init;
	PCD_EPTypeDef IN_ep[8];
	PCD_EPTypeDef OUT_ep[8];
	uint32_t Setup[12];
	void *pData;
} PCD_HandleTypeDef;

HAL_StatusTypeDef HAL_PCD_DeInit(PCD_HandleTypeDef *hpcd);
HAL_StatusTypeDef HAL_PCD_Start(PCD_HandleTypeDef *hpcd);
HAL_StatusTypeDef HAL_PCD_Stop(PCD_HandleTypeDef *hpcd);
HAL_StatusTypeDef HAL_PCD_SetAddress(PCD_HandleTypeDef *hpcd, uint8_t address);
HAL_StatusTypeDef HAL_PCD_EP_Open(PCD_HandleTypeDef *hpcd, uint8_t ep_addr,
		uint16_t ep_mps, uint8_t ep_type);
HAL_StatusTypeDef HAL_PCD_EP_Close(PCD_HandleTypeDef *hpcd, uint8_t ep_addr);
HAL_StatusTypeDef HAL_PCD_EP_Flush(PCD_HandleTypeDef *hpcd, uint8_t ep_addr);
HAL_StatusTypeDef HAL_PCD_EP_SetStall(PCD_HandleTypeDef *hpcd, uint8_t ep_addr);
HAL_StatusTypeDef HAL_PCD_EP_ClrStall(PCD_HandleTypeDef *hpcd, uint8_t ep_addr);
HAL_StatusTypeDef HAL_PCD_EP_Transmit(PCD_HandleTypeDef *hpcd, uint8_t ep_addr,
		uint8_t *pBuf, uint32_t len);
HAL_StatusTypeDef HAL_PCD_EP_Receive(PCD_HandleTypeDef *hpcd, uint8_t ep_addr,
		uint8_t *pBuf, uint32_t len);
uint32_t HAL_PCD_EP_GetRxCount(PCD_HandleTypeDef *hpcd, uint8_t ep_addr);
HAL_StatusTypeDef HAL_PCDEx_PMAConfig(PCD_HandleTypeDef *hpcd, uint16_t ep_addr,
		uint16_t ep_kind, uint32_t pmaadress);
void HAL_Delay(uint32_t delay);
void Error_Handler(void);

/* The serial number and container ID read the 96-bit device UID. */
extern uint32_t usb_stack_fake_uid[3];
#define UID_BASE ((uintptr_t)usb_stack_fake_uid)

#endif
