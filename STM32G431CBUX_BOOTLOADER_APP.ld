/*
******************************************************************************
**
** @file        : STM32G431CBUX_BOOTLOADER_APP.ld
**
** @brief       : Linker script for STM32G431CBUx application image running
**                under the Affine USB-CDC bootloader.
**
**                Flash layout:
**                  0x08000000 - 0x08005FFF  Affine bootloader (24 KB)
**                  0x08006000 - 0x0801CFFF  Application image (92 KB)
**                  0x0801D000 - 0x0801DFFF  App settings (4 KB)
**                  0x0801E000 - 0x0801FFFF  Boot metadata (8 KB)
**
******************************************************************************
*/

ENTRY(Reset_Handler)

/* _estack sits at the top of the linker-managed RAM. RAM LENGTH below is
 * deliberately 256 bytes short of the physical 32K so 0x20007F00..0x20007FFF
 * stays outside this region, untouched by startup code and by the stack:
 *   0x20007F00  DFU / Affine-bootloader reset marker word (Core/Src/dfu_jump.c)
 *   0x20007F10  16-byte reset-guard boot record (Core/Src/reset_guard.c)
 * Both must survive a reset. Keeping _estack below them means the descending
 * MSP stack cannot clobber them. */
_estack = ORIGIN(RAM) + LENGTH(RAM);

/* Reserved for rare newlib allocations such as lock bootstrap.
 * FreeRTOS dynamic objects live in heap_4 instead.
 */
_Min_Heap_Size = 0x200;
_Min_Stack_Size = 0x800;

MEMORY
{
  RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 0x7F00  /* 32K - 256B reserve: reset marker + reset-guard record */
  FLASH (rx)  : ORIGIN = 0x08006000, LENGTH = 92K
}

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  .fw_header :
  {
    . = ALIGN(4);
    KEEP(*(.fw_header))
    . = ALIGN(4);
  } >FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)

    KEEP(*(.init))
    KEEP(*(.fini))

    . = ALIGN(4);
    _etext = .;
  } >FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  .ARM.extab (READONLY) :
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM (READONLY) :
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    *(.RamFunc)
    *(.RamFunc*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  . = ALIGN(4);
  .bss :
  {
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  /DISCARD/ :
  {
    libc.a(*)
    libm.a(*)
    libgcc.a(*)
  }

  .ARM.attributes 0 : { *(.ARM.attributes) }
}
