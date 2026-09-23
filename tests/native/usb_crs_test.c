/* Host-native fixture for the USB clock setup in Core/Src/usb.c (CubeMX
 * MX_USB_PCD_Init / HAL_PCD_MspInit plus its USER CODE). The real file is
 * spliced in below and run against a fake RCC/PCD HAL that records the clock
 * calls in order; no target hardware is involved.
 *
 * The HAL constants the code selects between (CRS sync source, divider,
 * polarity, defaults, the reload formula) are passed in as -D defines taken
 * from the vendor headers by tests/test_usb_crs.py, so a different choice in
 * usb.c shows up as a different number here. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); return 1; } } while (0)

/* ---- HAL fakes ------------------------------------------------------------ */
typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
#define DISABLE 0u
#define PCD_SPEED_FULL 2u
#define PCD_PHY_EMBEDDED 2u
typedef enum { USB_HP_IRQn = 19, USB_LP_IRQn = 20 } IRQn_Type;

typedef struct {
	uint32_t dev_endpoints, speed, phy_itface, Sof_enable, low_power_enable,
			lpm_enable, battery_charging_enable;
} PCD_InitTypeDef;

typedef struct {
	void *Instance;
	PCD_InitTypeDef Init;
} PCD_HandleTypeDef;

typedef struct {
	uint32_t PeriphClockSelection;
	uint32_t UsbClockSelection;
	uint32_t Other[16];
} RCC_PeriphCLKInitTypeDef;

typedef struct {
	uint32_t Prescaler;
	uint32_t Source;
	uint32_t Polarity;
	uint32_t ReloadValue;
	uint32_t ErrorLimitValue;
	uint32_t HSI48CalibrationValue;
} RCC_CRSInitTypeDef;

static int usb_instance;
#define USB ((void *)&usb_instance)

enum { EV_PERIPHCLK_USB_HSI48, EV_USB_CLK_ENABLE, EV_CRS_CLK_ENABLE, EV_CRS_CONFIG, EV_OTHER };
static int events[32];
static unsigned event_count;
static unsigned error_handler_calls;
static unsigned crs_config_calls;
static RCC_CRSInitTypeDef crs_seen;

static void record(int ev)
{
	if (event_count < (sizeof(events) / sizeof(events[0]))) {
		events[event_count++] = ev;
	}
}

#define __HAL_RCC_USB_CLK_ENABLE() record(EV_USB_CLK_ENABLE)
#define __HAL_RCC_USB_CLK_DISABLE() record(EV_OTHER)
#define __HAL_RCC_CRS_CLK_ENABLE() record(EV_CRS_CLK_ENABLE)

static void HAL_NVIC_DisableIRQ(IRQn_Type irq) { (void)irq; }

static HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *init)
{
	record(((init->PeriphClockSelection == RCC_PERIPHCLK_USB) &&
			(init->UsbClockSelection == RCC_USBCLKSOURCE_HSI48)) ? EV_PERIPHCLK_USB_HSI48 : EV_OTHER);
	return HAL_OK;
}

static void HAL_RCCEx_CRSConfig(RCC_CRSInitTypeDef *init)
{
	crs_config_calls++;
	crs_seen = *init;
	record(EV_CRS_CONFIG);
}

void Error_Handler(void) { error_handler_calls++; }

void HAL_PCD_MspInit(PCD_HandleTypeDef *pcdHandle);

/* Like the G4 HAL with USE_HAL_PCD_REGISTER_CALLBACKS == 0: the first init of
 * a handle calls HAL_PCD_MspInit(). */
static HAL_StatusTypeDef HAL_PCD_Init(PCD_HandleTypeDef *hpcd)
{
	HAL_PCD_MspInit(hpcd);
	return HAL_OK;
}

/* FIRMWARE_MODULE */

static int index_of(int ev)
{
	for (unsigned i = 0u; i < event_count; i++) {
		if (events[i] == ev) {
			return (int)i;
		}
	}
	return -1;
}

/* Every boot runs MX_USB_PCD_Init() from main(); it must leave HSI48 locked
 * to the USB SOF through the CRS. */
static int case_usb_init_syncs_hsi48_to_sof(void)
{
	MX_USB_PCD_Init();
	CHECK(error_handler_calls == 0u);
	CHECK(crs_config_calls == 1u);
	CHECK(crs_seen.Source == RCC_CRS_SYNC_SOURCE_USB);
	CHECK(crs_seen.Prescaler == RCC_CRS_SYNC_DIV1);
	CHECK(crs_seen.Polarity == RCC_CRS_SYNC_POLARITY_RISING);
	/* 48 MHz counted per 1 ms SOF period; equals the HAL's documented reset
	 * value for exactly this case. */
	CHECK(crs_seen.ReloadValue == 47999u);
	CHECK(crs_seen.ReloadValue == RCC_CRS_RELOADVALUE_DEFAULT);
	CHECK(crs_seen.ErrorLimitValue == RCC_CRS_ERRORLIMIT_DEFAULT);
	CHECK(crs_seen.HSI48CalibrationValue == RCC_CRS_HSI48CALIBRATION_DEFAULT);
	/* The CRS registers only take writes with its bus clock on, and it trims
	 * the oscillator the USB kernel clock was just switched to. */
	CHECK(index_of(EV_CRS_CLK_ENABLE) >= 0);
	CHECK(index_of(EV_CRS_CLK_ENABLE) < index_of(EV_CRS_CONFIG));
	CHECK(index_of(EV_PERIPHCLK_USB_HSI48) >= 0);
	CHECK(index_of(EV_PERIPHCLK_USB_HSI48) < index_of(EV_CRS_CONFIG));
	CHECK(index_of(EV_OTHER) < 0);
	return 0;
}

int main(int argc, char **argv)
{
	int test = (argc > 1) ? atoi(argv[1]) : -1;

	switch (test) {
	case 0: return case_usb_init_syncs_hsi48_to_sof();
	default:
		fprintf(stderr, "unknown case %d\n", test);
		return 2;
	}
}
