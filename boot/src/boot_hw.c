/** boot_hw.c - Bootloader clocks, DWT timebase, safe GPIO levels, and USART drivers. */
#include "boot_hw.h"

/** The type switch and its tables. coaxial_63100: the six gate inputs low
    (both FETs of every leg off by a driven line - TIM1's idle state is RESET
    on all six), PA10 low so the STO pump is not fed, PB2 low so the AFE and
    the IMU stay unpowered, PE14 low so the termination is open; then USART2
    on PA1..3 (DE, TX, RX), UART5 on PC8/PC12/PD2 (DE, TX, RX), the console on
    PB10/PB11. coaxial_63020, the 20 A inverter board: the same pins for the
    STM32H753 gates, peripherals and RS485 buses. */
const board_t *boot_board_of(uint32_t type)
{
  static const pin_t PINS[] =
  {
    { GPIOE,  8U, PIN_OUT_LOW, 0U },
    { GPIOE,  9U, PIN_OUT_LOW, 0U },
    { GPIOE, 10U, PIN_OUT_LOW, 0U },
    { GPIOE, 11U, PIN_OUT_LOW, 0U },
    { GPIOE, 12U, PIN_OUT_LOW, 0U },
    { GPIOE, 13U, PIN_OUT_LOW, 0U },
    { GPIOA, 10U, PIN_OUT_LOW, 0U },
    { GPIOB,  2U, PIN_OUT_LOW, 0U },
    { GPIOE, 14U, PIN_OUT_LOW, 0U },
    { GPIOA,  1U, PIN_AF,      7U },
    { GPIOA,  2U, PIN_AF,      7U },
    { GPIOA,  3U, PIN_AF,      7U },
    { GPIOC,  8U, PIN_AF,      8U },
    { GPIOC, 12U, PIN_AF,      8U },
    { GPIOD,  2U, PIN_AF,      8U },
    { GPIOB, 10U, PIN_AF,      7U },
    { GPIOB, 11U, PIN_AF,      7U },
  };
  static const board_t BOARD_63100 =
  {
    PINS, sizeof(PINS) / sizeof(PINS[0]), { USART2, UART5 }, USART3, GPIOE, 14U,
  };
  static const board_t BOARD_63020 =
  {
    PINS, sizeof(PINS) / sizeof(PINS[0]), { USART2, UART5 }, USART3, GPIOE, 14U,
  };
  const board_t *board = NULL;

  switch (type)
  {
    case BOOT_TYPE_COAXIAL_63100: board = &BOARD_63100; break;
    case BOOT_TYPE_COAXIAL_63020: board = &BOARD_63020; break;
    default:                      break;
  }
  return board;
}

uint32_t boot_ticks(void)
{
  return DWT->CYCCNT;
}

bool boot_elapsed_ms(uint32_t since, uint32_t ms)
{
  return (boot_ticks() - since) >= (ms * BOOT_TICKS_PER_MS);
}

void boot_dwt_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;                  /* the M7's lock on the DWT */
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void boot_clocks_up(void)
{
  /* The LDO, as the startup configured it, settled; then VOS1 - one scale up
     from VOS3, so APB may run at 80 MHz. */
  for (uint32_t s0 = 0U; (s0 < BOOT_SPIN_LIMIT) && ((PWR->CSR1 & PWR_CSR1_ACTVOSRDY) == 0U); s0++) {}
  PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS_Msk) | PWR_D3CR_VOS_1 | PWR_D3CR_VOS_0;
  for (uint32_t s0 = 0U; (s0 < BOOT_SPIN_LIMIT) && ((PWR->D3CR & PWR_D3CR_VOSRDY) == 0U); s0++) {}

  RCC->CR |= RCC_CR_HSEON;
  for (uint32_t s0 = 0U; (s0 < BOOT_SPIN_LIMIT) && ((RCC->CR & RCC_CR_HSERDY) == 0U); s0++) {}

  if ((RCC->CR & RCC_CR_HSERDY) != 0U)
  {
    RCC->PLLCKSELR = RCC_PLLCKSELR_PLLSRC_HSE | (BOOT_PLL_M << RCC_PLLCKSELR_DIVM1_Pos);
    RCC->PLLCFGR = RCC_PLLCFGR_PLL1RGE_2 | RCC_PLLCFGR_DIVP1EN;   /* 4..8 MHz in, wide VCO */
    RCC->PLL1DIVR = ((BOOT_PLL_N - 1U) << RCC_PLL1DIVR_N1_Pos)
                    | (((uint32_t)BOOT_PLL_P - 1U) << RCC_PLL1DIVR_P1_Pos)
                    | (1UL << RCC_PLL1DIVR_Q1_Pos) | (1UL << RCC_PLL1DIVR_R1_Pos);
    RCC->CR |= RCC_CR_PLL1ON;
    for (uint32_t s0 = 0U; (s0 < BOOT_SPIN_LIMIT) && ((RCC->CR & RCC_CR_PLL1RDY) == 0U); s0++) {}
  }

  /* Core /1, HCLK /2, APB3 /1, APB1 /1, APB2 /1, APB4 /1: 160, 80, 80. */
  RCC->D1CFGR = RCC_D1CFGR_HPRE_DIV2;
  RCC->D2CFGR = 0U;
  RCC->D3CFGR = 0U;

  /* One wait state at 80 MHz on VOS1, and the programming delay for it. */
  FLASH->ACR = FLASH_ACR_LATENCY_1WS | FLASH_ACR_WRHIGHFREQ_0;

  if ((RCC->CR & RCC_CR_PLL1RDY) != 0U)
  {
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL1;
    for (uint32_t s0 = 0U;
         (s0 < BOOT_SPIN_LIMIT) && ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL1);
         s0++) {}
  }

  /* D2 SRAM, where the application runs - left on through the jump. */
  RCC->AHB2ENR |= RCC_AHB2ENR_SRAM1EN | RCC_AHB2ENR_SRAM2EN | RCC_AHB2ENR_SRAM3EN;
  (void)RCC->AHB2ENR;
  RCC->APB1LENR |= RCC_APB1LENR_USART2EN | RCC_APB1LENR_USART3EN | RCC_APB1LENR_UART5EN;
  (void)RCC->APB1LENR;
}

/** The tree back to reset before the jump: the application's HAL refuses to
    configure a PLL that is the system clock, and expects HSI. */
void boot_clocks_down(void)
{
  RCC->APB1LRSTR = RCC_APB1LRSTR_USART2RST | RCC_APB1LRSTR_USART3RST | RCC_APB1LRSTR_UART5RST;
  RCC->APB1LRSTR = 0U;
  RCC->APB1LENR &= ~(RCC_APB1LENR_USART2EN | RCC_APB1LENR_USART3EN | RCC_APB1LENR_UART5EN);

  RCC->CFGR &= ~RCC_CFGR_SW_Msk;                          /* HSI */
  for (uint32_t s0 = 0U;
       (s0 < BOOT_SPIN_LIMIT) && ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_HSI);
       s0++) {}
  RCC->CR &= ~RCC_CR_PLL1ON;
  for (uint32_t s0 = 0U; (s0 < BOOT_SPIN_LIMIT) && ((RCC->CR & RCC_CR_PLL1RDY) != 0U); s0++) {}
  RCC->CR &= ~RCC_CR_HSEON;
  RCC->PLLCKSELR = 0x02020200U;                           /* the reset values */
  RCC->PLLCFGR = 0x01FF0000U;
  RCC->PLL1DIVR = 0x01010280U;
  RCC->D1CFGR = 0U;
  RCC->D2CFGR = 0U;
  RCC->D3CFGR = 0U;
  FLASH->ACR = FLASH_ACR_LATENCY_7WS | FLASH_ACR_WRHIGHFREQ;    /* the reset value */
  PWR->D3CR = (PWR->D3CR & ~PWR_D3CR_VOS_Msk) | PWR_D3CR_VOS_0;  /* VOS3 */
  for (uint32_t s0 = 0U; (s0 < BOOT_SPIN_LIMIT) && ((PWR->D3CR & PWR_D3CR_VOSRDY) == 0U); s0++) {}
}

void boot_pin_set(GPIO_TypeDef *port, uint8_t pin, bool high)
{
  port->BSRR = high ? (1UL << pin) : (1UL << (pin + 16U));
}

void boot_pins_up(const board_t *b)
{
  RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN
                  | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN;
  (void)RCC->AHB4ENR;
  for (uint32_t i = 0U; i < b->count; i++)
  {
    const pin_t *p = &b->pins[i];
    const uint32_t two = 2U * p->pin;

    if (p->mode == PIN_OUT_LOW)
    {
      boot_pin_set(p->port, p->pin, false);       /* the level before the mode */
    }
    p->port->OTYPER &= ~(1UL << p->pin);
    p->port->PUPDR &= ~(3UL << two);
    p->port->OSPEEDR = (p->port->OSPEEDR & ~(3UL << two)) | (2UL << two);
    if (p->mode == PIN_AF)
    {
      const uint32_t four = 4U * (p->pin % 8U);

      p->port->AFR[p->pin / 8U] = (p->port->AFR[p->pin / 8U] & ~(0xFUL << four))
                                   | ((uint32_t)p->af << four);
    }
    p->port->MODER = (p->port->MODER & ~(3UL << two))
                     | ((p->mode == PIN_AF) ? (2UL << two) : (1UL << two));
  }
}

/** 8N1, FIFOs on. */
void boot_usart_up(USART_TypeDef *u, uint32_t baud, bool rs485)
{
  u->CR1 = 0U;
  u->CR2 = 0U;
  u->CR3 = rs485 ? USART_CR3_DEM : 0U;
  if (rs485)
  {
    const uint32_t div = 2U * BOOT_APB1_HZ / baud;

    u->BRR = (div & 0xFFF0U) | ((div & 0xFU) >> 1);
    u->CR1 = USART_CR1_FIFOEN | USART_CR1_OVER8 | USART_CR1_TE | USART_CR1_RE;
  }
  else
  {
    u->BRR = (BOOT_APB1_HZ + (baud / 2U)) / baud;
    u->CR1 = USART_CR1_FIFOEN | USART_CR1_TE | USART_CR1_RE;
  }
  u->ICR = 0xFFFFFFFFU;
  u->CR1 |= USART_CR1_UE;
}

/** Each byte as the FIFO takes it; a FIFO that never does ends the reply, unwaited. */
void boot_usart_send(USART_TypeDef *u, const uint8_t *data, size_t n)
{
  bool live = true;

  for (size_t i = 0U; live && (i < n); i++)
  {
    uint32_t spins = 0U;

    while (((u->ISR & USART_ISR_TXE_TXFNF) == 0U) && (spins < BOOT_SPIN_LIMIT))
    {
      spins++;
    }
    live = (spins < BOOT_SPIN_LIMIT);
    if (live)
    {
      u->TDR = data[i];
    }
  }
  for (uint32_t spins = 0U; live && ((u->ISR & USART_ISR_TC) == 0U) && (spins < BOOT_SPIN_LIMIT); spins++)
  {
  }
}

/** The RS485 pair hears itself - RE tied low, as the application's dev_uart.c has it: what
    just went out came back in, and is no request. The echo's last byte is in before TC. */
void boot_usart_drop_echo(USART_TypeDef *u)
{
  u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
  for (uint32_t spins = 0U;
       (spins < BOOT_RX_TAKE_CAP) && ((u->ISR & USART_ISR_RXNE_RXFNE) != 0U);
       spins++)
  {
    (void)u->RDR;
  }
}
