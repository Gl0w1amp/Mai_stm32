/**
  ******************************************************************************
  * @file    dfu_jump.c
  * @brief   DFU jump implementation for STM32G431
  ******************************************************************************
  */

#include "main.h"
#include "reset_guard.h"

/* Magic pattern stored in RAM to indicate DFU request.
 * The linker script (STM32G431CBUX_BOOTLOADER_APP.ld) keeps the top 256 bytes
 * of SRAM, 0x20007F00..0x20007FFF, out of every region and puts _estack below
 * them, so the descending MSP stack cannot clobber them. Two tenants:
 *   0x20007F00  this marker word (4 bytes)
 *   0x20007F10  the 16-byte reset-guard record (Core/Src/reset_guard.c)
 * The Affine address below must stay byte-for-byte in sync with the separate
 * Affine bootloader, which reads this fixed address. */
#define DFU_REQUEST_SIGNATURE   0xDEADBEEF
#define DFU_REQUEST_ADDRESS     (0x20000000 + 0x7F00)

/* Magic pattern stored in RAM to indicate Affine bootloader request */
#define AFFINE_BOOT_REQUEST_SIGNATURE   0x424F4F54UL
#define AFFINE_BOOT_REQUEST_ADDRESS     (0x20000000 + 0x7F00)

/**
  * @brief  Set DFU request flag and perform system reset
  * @retval None
  */
void Request_DFU_Mode_And_Reset(void)
{
    /* Store magic signature in RAM */
    *(volatile uint32_t*)DFU_REQUEST_ADDRESS = DFU_REQUEST_SIGNATURE;
    
    /* Ensure the write is completed */
    __DSB();
    __ISB();
    
    /* Perform system reset. Announce it first: the bootloader removes the
     * RCC reset flags, so an armed reset-guard marker left behind would make
     * the next boot count this as a watchdog reset. Interrupts are off from
     * here on; nothing below may block. */
    reset_guard_prepare_intentional_reset();
    NVIC_SystemReset();
}

/**
  * @brief  Set Affine bootloader request flag and perform system reset
  * @retval None
  */
void Request_Affine_Bootloader_And_Reset(void)
{
    *(volatile uint32_t*)AFFINE_BOOT_REQUEST_ADDRESS = AFFINE_BOOT_REQUEST_SIGNATURE;

    __DSB();
    __ISB();

    /* Intentional reset: see Request_DFU_Mode_And_Reset(). Also reached from
     * reset_guard_boot() before the scheduler exists. */
    reset_guard_prepare_intentional_reset();
    NVIC_SystemReset();
}

/**
  * @brief  Check if DFU mode was requested before reset
  * @retval 1 if DFU requested, 0 otherwise
  */
uint8_t Check_DFU_Request(void)
{
    if (*(volatile uint32_t*)DFU_REQUEST_ADDRESS == DFU_REQUEST_SIGNATURE)
    {
        /* Clear the signature */
        *(volatile uint32_t*)DFU_REQUEST_ADDRESS = 0;
        return 1;
    }
    return 0;
}

/**
  * @brief  Drop an Affine bootloader request left over from a bootloader visit
  * @retval None
  */
void Clear_Stale_Affine_Bootloader_Request(void)
{
    /* The Affine bootloader reads and clears this word only when no host
     * talks to it during its 1 s auto-boot window. A flashing host whose first
     * frame lands inside that window (the Hub's update flow about half the
     * time, boot_test.py flash --app-jump nearly always) keeps the bootloader,
     * and its closing BOOT_APP jumps here without a reset and without clearing
     * the word. The next software reset (a 1P/2P switch, RESET, a watchdog)
     * then found it and stayed in the bootloader. This app running at all
     * means the bootloader already chose to start it, so a request still set
     * now is stale. The 0x25 handler and the reset guard's fault-loop hand-off
     * set it again right before their resets; the hand-off runs after this. */
    if (*(volatile uint32_t*)AFFINE_BOOT_REQUEST_ADDRESS == AFFINE_BOOT_REQUEST_SIGNATURE)
    {
        *(volatile uint32_t*)AFFINE_BOOT_REQUEST_ADDRESS = 0;
    }
}

/**
  * @brief  Jump to DFU mode (STM32 built-in USB DFU bootloader)
  * @retval None
  */
void Enhanced_Jump_To_DFU_Mode(void)
{
    uint32_t i;
    void (*SysMemBootJump)(void);
    
    /* Disable all interrupts */
    __disable_irq();
    
    /* Disable SysTick */
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    
    /* Clear all interrupts */
    for (i = 0; i < 8; i++)
    {
        NVIC->ICER[i] = 0xFFFFFFFF;
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }
    
    /* Reset clock configuration */
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY));
    
    RCC->CFGR = 0x00000000;
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON);
    RCC->PLLCFGR = 0x00001000;
    
    /* Reset all peripherals */
    RCC->AHB1RSTR = 0xFFFFFFFF;
    RCC->AHB2RSTR = 0xFFFFFFFF;
    RCC->APB1RSTR1 = 0xFFFFFFFF;
    RCC->APB1RSTR2 = 0xFFFFFFFF;
    RCC->APB2RSTR = 0xFFFFFFFF;
    
    /* Release reset */
    RCC->AHB1RSTR = 0;
    RCC->AHB2RSTR = 0;
    RCC->APB1RSTR1 = 0;
    RCC->APB1RSTR2 = 0;
    RCC->APB2RSTR = 0;
    
    /* Enable SYSCFG clock */
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    
    /* Small delay for clock stabilization */
    for (i = 0; i < 1000; i++);
    
    /* Map system memory to 0x00000000 */
    SYSCFG->MEMRMP = 0x01;
    
    /* Small delay after remap */
    for (i = 0; i < 1000; i++);
    
    /* Get bootloader addresses */
    uint32_t bootloader_sp = *(volatile uint32_t*)(0x1FFF0000);
    uint32_t bootloader_pc = *(volatile uint32_t*)(0x1FFF0004);
    
    /* Set stack pointer */
    __set_MSP(bootloader_sp);
    
    /* Jump to bootloader */
    SysMemBootJump = (void (*)(void))bootloader_pc;
    SysMemBootJump();
    
    /* Should never reach here */
    while(1);
}
