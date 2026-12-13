/** board_hw.h - CubeMX handles and shared SPI helpers, for the board layer only. */
#ifndef BOARD_HW_H
#define BOARD_HW_H

#include "main.h"
#include "board.h"
#include "board_units.h"

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;
extern UART_HandleTypeDef huart3;
extern SPI_HandleTypeDef hspi2;
extern SPI_HandleTypeDef hspi4;

/* The vector table's handlers the board layer holds: TIM1's update (board_pwm.c), the
   A1335's DMA end (board_angle.c). */
void TIM1_UP_IRQHandler(void);
void DMA1_Stream0_IRQHandler(void);

/** A port letter's registers, A-K; NULL for any other letter. */
static inline GPIO_TypeDef *board_port(char port)
{
  GPIO_TypeDef *regs = NULL;

  switch (port)
  {
    case 'A': regs = GPIOA; break;
    case 'B': regs = GPIOB; break;
    case 'C': regs = GPIOC; break;
    case 'D': regs = GPIOD; break;
    case 'E': regs = GPIOE; break;
    case 'F': regs = GPIOF; break;
    case 'G': regs = GPIOG; break;
    case 'H': regs = GPIOH; break;
    case 'I': regs = GPIOI; break;
    case 'J': regs = GPIOJ; break;
    case 'K': regs = GPIOK; break;
    default:  break;                  /* no port of that letter */
  }
  return regs;
}

/** The fastest SPI prescaler whose bitrate is <= limit_hz, and that bitrate.
    An unclocked kernel (0) gets the slowest. */
static inline uint32_t board_spi_prescaler(uint32_t kernel_hz, uint32_t limit_hz,
                                           uint32_t *bitrate_hz)
{
  static const uint32_t DIVIDERS[] =
  {
    SPI_BAUDRATEPRESCALER_2,   SPI_BAUDRATEPRESCALER_4,
    SPI_BAUDRATEPRESCALER_8,   SPI_BAUDRATEPRESCALER_16,
    SPI_BAUDRATEPRESCALER_32,  SPI_BAUDRATEPRESCALER_64,
    SPI_BAUDRATEPRESCALER_128, SPI_BAUDRATEPRESCALER_256,
  };
  const uint32_t n = sizeof(DIVIDERS) / sizeof(DIVIDERS[0]);
  uint32_t       at = n - 1U;     /* the slowest, where none is slow enough */

  for (uint32_t i = 0U; (kernel_hz != 0U) && (i < n); i++)
  {
    if ((kernel_hz >> (i + 1U)) <= limit_hz)
    {
      at = i;
      break;
    }
  }
  *bitrate_hz = kernel_hz >> (at + 1U);
  return DIVIDERS[at];
}

/** Busy-wait `us` microseconds, feeding the STO pump meanwhile. */
static inline void board_spin_us(uint32_t us)
{
  const uint32_t start = Board_Cycles();

  while ((uint32_t)(Board_Cycles() - start) < (us * (SystemCoreClock / US_PER_S)))
  {
    Board_StoKeepalive();
  }
}

#endif /* BOARD_HW_H */
