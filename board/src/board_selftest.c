/** board_selftest.c - What the board can prove about itself. */
#include "board.h"
#include "board_hw.h"
#include "modbus_crc.h"

/* The ADCs whose channel preselection holds no more than it should, a bit each; and all three of them. */
#define ADC1_CLEAN 1
#define ADC2_CLEAN 2
#define ADC3_CLEAN 4
#define ADCS_CLEAN 7

/* The image where it runs: the startup's first word, the linker script's end of code. */
extern const uint32_t g_pfnVectors[];   /* misra-deviation(8.11): the startup's vector table, sized there */
extern uint32_t _etext;

#define TIMEBASE_SETTLE_SPINS 1000U   /* the cycle counter moves in these at any plausible clock */

static void add(board_check_t *out, uint8_t *n, uint8_t capacity,
                const char *name, uint8_t status, int32_t value)
{
  if (*n < capacity)
  {
    out[*n].name = name;
    out[*n].status = status;
    out[*n].value = value;
    (*n)++;
  }
}

static uint8_t verdict(bool ok)
{
  return (uint8_t)(ok ? BOARD_CHECK_PASS : BOARD_CHECK_FAIL);
}

/* Every configured channel should leave at most its own bit and, for a
   differential channel, its negative input's bit in PCSEL; the injected
   group its phase's pair and its rank 2. */
static bool pcsel_clean(const ADC_TypeDef *adc)
{
  uint32_t bits = adc->PCSEL;
  uint8_t  count = 0U;

  while (bits != 0U)
  {
    bits &= (bits - 1U);
    count++;
  }

  return count <= (Board_SyncArmed() ? 3U : 2U);
}

/* Differential calibration factor. */
static int32_t adc_calfact_diff(const ADC_TypeDef *adc)
{
  const uint32_t factor = (adc->CALFACT & ADC_CALFACT_CALFACT_D) >> ADC_CALFACT_CALFACT_D_Pos;

  return (int32_t)factor;
}

uint8_t Board_SelfTest(board_check_t *out, uint8_t capacity)
{
  uint8_t n = 0U;

  /* Names are kept short deliberately. */

  /* ---- clock tree: provable from RCC ---- */
  add(out, &n, capacity, "hse_rdy", verdict((RCC->CR & RCC_CR_HSERDY) != 0U), 0);
  add(out, &n, capacity, "pll1_lock",
      verdict((RCC->CR & RCC_CR_PLL1RDY) != 0U), 0);
  add(out, &n, capacity, "clk_crystal", verdict(Board_SysClkOnCrystal()), 0);

  /* HAL derives this from the RCC registers while SystemCoreClock is a
     variable the startup code set. */
  const uint32_t derived = HAL_RCC_GetSysClockFreq();
  add(out, &n, capacity, "clk_agrees",
      verdict(derived == SystemCoreClock), (int32_t)derived);

  /* ---- the timebase the protocol depends on ---- */
  const uint32_t first = Board_Cycles();
  for (volatile uint32_t spin = 0U; spin < TIMEBASE_SETTLE_SPINS; spin++)
  {
  }
  add(out, &n, capacity, "cyccnt_runs", verdict(Board_Cycles() != first), 0);

  /* ---- the ADC reference is external by design ---- */
  const bool vref_external = ((VREFBUF->CSR & VREFBUF_CSR_ENVR) == 0U) &&
                             ((VREFBUF->CSR & VREFBUF_CSR_HIZ) != 0U);
  add(out, &n, capacity, "vref_ext", verdict(vref_external), 0);

  /* ---- ADC state ---- */
  add(out, &n, capacity, "cal_d1", BOARD_CHECK_INFO, adc_calfact_diff(ADC1));
  add(out, &n, capacity, "cal_d2", BOARD_CHECK_INFO, adc_calfact_diff(ADC2));
  add(out, &n, capacity, "cal_d3", BOARD_CHECK_INFO, adc_calfact_diff(ADC3));

  /* This one IS provable: more than two bits in PCSEL means the accumulation
     bug is back, and no reference is needed to say so. */
  const int32_t clean = (pcsel_clean(ADC1) ? ADC1_CLEAN : 0) |
                        (pcsel_clean(ADC2) ? ADC2_CLEAN : 0) |
                        (pcsel_clean(ADC3) ? ADC3_CLEAN : 0);
  add(out, &n, capacity, "adc_pcsel", verdict(clean == ADCS_CLEAN), clean);

  /* ---- firmware integrity ---- */
  const uint8_t  *image = (const uint8_t *)g_pfnVectors;
  const uintptr_t base = (uintptr_t)image;      /* misra-deviation(11.4): the image's start, a linker symbol */
  const uintptr_t end = (uintptr_t)&_etext;     /* misra-deviation(11.4): the image's end, a linker symbol */
  const uint32_t  length = (end > base) ? (uint32_t)(end - base) : 0U;

  /* Reported, not judged: the board has nothing to compare these against. */
  add(out, &n, capacity, "image_len", BOARD_CHECK_INFO, (int32_t)length);
  add(out, &n, capacity, "image_crc", BOARD_CHECK_INFO,
      (int32_t)modbus_crc16(image, length));

  /* ---- values for the executive to judge against its instruments ---- */
  add(out, &n, capacity, "sysclk_hz", BOARD_CHECK_INFO, (int32_t)Board_SysClkHz());
  add(out, &n, capacity, "hclk_hz", BOARD_CHECK_INFO, (int32_t)Board_HclkHz());
  add(out, &n, capacity, "afe_on", BOARD_CHECK_INFO, Board_AfeOn() ? 1 : 0);

  return n;
}
