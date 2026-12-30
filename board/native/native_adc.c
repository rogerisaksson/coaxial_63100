/** native_adc.c - Native ADC1-3 peripheral stubs and TRGO2 injected conversion path. */
#include "board.h"
#include "board_hw.h"
#include "native.h"

#include <string.h>

#define NATIVE_ADCS  3U
#define NATIVE_RANKS 4U

ADC_TypeDef native_adc3;
static ADC_TypeDef native_adc1;
static ADC_TypeDef native_adc2;

ADC_HandleTypeDef hadc1 = { &native_adc1, { 0U }, 0U };
ADC_HandleTypeDef hadc2 = { &native_adc2, { 0U }, 0U };
ADC_HandleTypeDef hadc3 = { &native_adc3, { 0U }, 0U };

static struct
{
  uint32_t channel;             /* the regular group's rank 1 */
  uint32_t rank[NATIVE_RANKS];  /* the injected sequence */
  uint32_t ranks;
  bool     injected;
  bool     it;
} adc_state[NATIVE_ADCS];

void native_adc_open(void)
{
  (void)memset(adc_state, 0, sizeof adc_state);
  (void)memset(&native_adc1, 0, sizeof native_adc1);
  (void)memset(&native_adc2, 0, sizeof native_adc2);
  (void)memset(&native_adc3, 0, sizeof native_adc3);
}

bool native_adc_armed(void)
{
  return adc_state[2].injected && adc_state[2].it;
}

/* ADC3's interrupt at its group's end, its flags cleared where the board's handler took it. */
static void native_adc_ended(void)
{
  ADC3->ISR |= ADC_FLAG_JEOC | ADC_FLAG_JEOS;
  if (Board_SyncIrq())
  {
    ADC3->ISR &= ~(ADC_FLAG_JEOC | ADC_FLAG_JEOS);
  }
}

/* TRGO2: each started injected group converts, then ADC3's interrupt. */
void native_adc_convert(void)
{
  ADC_HandleTypeDef *const handles[NATIVE_ADCS] = { &hadc1, &hadc2, &hadc3 };

  TIM1->CNT = TIM1->CCR5;
  for (uint8_t k = 0U; k < NATIVE_ADCS; k++)
  {
    if (adc_state[k].injected)
    {
      ADC_TypeDef             *const inst = handles[k]->Instance;
      volatile uint32_t *const jdr[4] = { &inst->JDR1, &inst->JDR2, &inst->JDR3, &inst->JDR4 };
      for (uint32_t r = 0U; (r < adc_state[k].ranks) && (r < 4U); r++)
      {
        *jdr[r] = native_afe_code(k, adc_state[k].rank[r]);
      }
    }
  }
  if (native_adc_armed())
  {
    native_adc_ended();
  }
}

static uint8_t native_adc_index(const ADC_HandleTypeDef *hadc)
{
  return (hadc == &hadc1) ? 0U : (hadc == &hadc2) ? 1U : 2U;
}

HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *hadc)
{
  (void)hadc;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *hadc, const ADC_ChannelConfTypeDef *c)
{
  adc_state[native_adc_index(hadc)].channel = c->Channel;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *hadc)
{
  (void)hadc;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *hadc, uint32_t timeout_ms)
{
  (void)timeout_ms;
  const uint8_t idx = native_adc_index(hadc);

  hadc->Instance->DR = native_afe_code(idx, adc_state[idx].channel);
  return HAL_OK;
}

uint32_t HAL_ADC_GetValue(const ADC_HandleTypeDef *hadc)
{
  return hadc->Instance->DR;
}

HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *hadc)
{
  (void)hadc;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADCEx_InjectedConfigChannel(ADC_HandleTypeDef *hadc,
                                                  const ADC_InjectionConfTypeDef *c)
{
  const uint8_t     k = native_adc_index(hadc);
  HAL_StatusTypeDef status = HAL_ERROR;

  if ((c->InjectedRank >= 1U) && (c->InjectedRank <= NATIVE_RANKS)
      && (c->InjectedNbrOfConversion <= NATIVE_RANKS))
  {
    adc_state[k].rank[c->InjectedRank - 1U] = c->InjectedChannel;
    adc_state[k].ranks = c->InjectedNbrOfConversion;
    status = HAL_OK;
  }
  return status;
}

HAL_StatusTypeDef HAL_ADCEx_InjectedStart(ADC_HandleTypeDef *hadc)
{
  adc_state[native_adc_index(hadc)].injected = true;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADCEx_InjectedStart_IT(ADC_HandleTypeDef *hadc)
{
  const uint8_t k = native_adc_index(hadc);

  adc_state[k].injected = true;
  adc_state[k].it = true;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADCEx_InjectedStop(ADC_HandleTypeDef *hadc)
{
  adc_state[native_adc_index(hadc)].injected = false;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_ADCEx_InjectedStop_IT(ADC_HandleTypeDef *hadc)
{
  const uint8_t k = native_adc_index(hadc);

  adc_state[k].injected = false;
  adc_state[k].it = false;
  return HAL_OK;
}
