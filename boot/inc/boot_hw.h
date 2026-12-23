/** boot_hw.h - Bootloader board pin tables, DWT timebase, clocks, GPIO, and USART helpers. */
#ifndef BOOT_HW_H
#define BOOT_HW_H

#include "boot.h"
#include "stm32h7xx.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** The clock tree: HSE 25 MHz / 5 = 5 MHz into PLL1, x64 = 320 MHz VCO, / 2 = 160 MHz core,
    HCLK 80 MHz, APB1 80 MHz so 8x oversampling divides 80 MHz by 16 for exact 10 Mbit/s. */
#define BOOT_HSE_HZ        25000000U  /**< external quartz oscillator frequency, Hz (board crystal) */
#define BOOT_PLL_M         5U         /**< PLL1 input divider */
#define BOOT_PLL_N         64U        /**< PLL1 VCO multiplier */
#define BOOT_PLL_P         2U         /**< PLL1 system-clock divider */
#define BOOT_CORE_HZ       (BOOT_HSE_HZ / BOOT_PLL_M * BOOT_PLL_N / BOOT_PLL_P)
#define BOOT_APB1_HZ       (BOOT_CORE_HZ / 2U)
#define BOOT_TICKS_PER_US  (BOOT_CORE_HZ / 1000000U)
#define BOOT_TICKS_PER_MS  (BOOT_CORE_HZ / 1000U)
/** Max polling iterations before a clock or UART bailout: a count, not a time - five instructions an iteration,
    so at least 1.25 s at 160 MHz and longer for every cycle a register read stalls (unmeasured); the flash
    waits are timed instead (boot_main.c's FLASH_OP_MS). */
#define BOOT_SPIN_LIMIT    40000000U
#define BOOT_RX_TAKE_CAP   32U        /**< max echo bytes drained from USART RX FIFO after TX */

typedef enum
{
  PIN_OUT_LOW,       /**< an output driven low, and left there */
  PIN_AF,            /**< an alternate function, push-pull, fast */
} pin_mode_t;

typedef struct
{
  GPIO_TypeDef *port;
  uint8_t       pin;
  pin_mode_t    mode;
  uint8_t       af;
} pin_t;

/** The table for one board type: every pin the bootloader drives, in the
    order they are driven - the safe levels first, the USARTs after. */
typedef struct
{
  const pin_t   *pins;
  uint32_t       count;
  USART_TypeDef *rs485[2];        /**< the two segments */
  USART_TypeDef *console;
  GPIO_TypeDef  *term_port;       /**< the 120 ohm termination */
  uint8_t        term_pin;
} board_t;

const board_t *boot_board_of(uint32_t type);
uint32_t       boot_ticks(void);
bool           boot_elapsed_ms(uint32_t since, uint32_t ms);
void           boot_dwt_init(void);
void           boot_clocks_up(void);
void           boot_clocks_down(void);
void           boot_pin_set(GPIO_TypeDef *port, uint8_t pin, bool high);
void           boot_pins_up(const board_t *b);
void           boot_usart_up(USART_TypeDef *u, uint32_t baud, bool rs485);
void           boot_usart_send(USART_TypeDef *u, const uint8_t *data, size_t n);
void           boot_usart_drop_echo(USART_TypeDef *u);

#endif
