/** board_hw.h - The HAL the board layer's portable files take, on the host: the tick, SYSCLK. */
#ifndef BOARD_HW_H
#define BOARD_HW_H

#include <stdint.h>

/* The firmware names its DMA buffers' section as its ELF linker script has it (.buffers); a Mach-O
   object names a section by its segment too, and takes no other. This host's copy lies in __DATA,
   as the native board's (board/native/stm32h7xx.h). */
#ifdef __APPLE__
#define section(name) section("__DATA,buffers")
#endif

/* Milliseconds, off the fake clock (fake_drivers.c, fake_uart.c's clock). */
uint32_t HAL_GetTick(void);

/* SYSCLK in Hz, as CMSIS names it (fake_board.c). */
extern uint32_t SystemCoreClock;

#endif /* BOARD_HW_H */
