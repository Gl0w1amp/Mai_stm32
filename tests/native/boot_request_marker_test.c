/* Host fixture for the RAM request word at 0x20007F00 (Core/Src/dfu_jump.c).
 * The module's fixed address is redirected to fake_ram_word; each case sets
 * the word, runs the real boot-time handling in main()'s order (DFU check,
 * then the stale Affine request clear) and prints what is left. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static volatile uint32_t fake_ram_word;

/* FIRMWARE_MODULE */

static int boot(uint32_t word)
{
	uint8_t dfu;

	fake_ram_word = word;
	dfu = Check_DFU_Request();
	if (!dfu) {
		Clear_Stale_Affine_Bootloader_Request();
	}
	printf("dfu=%u word=%08lX\n", (unsigned)dfu, (unsigned long)fake_ram_word);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc < 2) {
		return 2;
	}
	switch (atoi(argv[1])) {
	case 1: return boot(0x424F4F54u);   /* stale Affine request */
	case 2: return boot(0xDEADBEEFu);   /* ST DFU request */
	case 3: return boot(0x12345678u);   /* any other value */
	case 4: return boot(0u);
	default: return 2;
	}
}
