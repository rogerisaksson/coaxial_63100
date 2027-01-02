/** board_sync.c - Phase currents sampled mid-period: TIM1 triggers, three ADCs. */
#include "board.h"
#include "board_irq.h"
#include "board_drive.h"
#include "stm32h7xx_hal.h"

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;

/** Phase order in the latched triple: U, V, W - the order board_adc lists. */
#define SYNC_U 0U
#define SYNC_V 1U
#define SYNC_W 2U

/** ADC channels the phases sit on, from the table in board_adc.c. */
#define SYNC_U_CHANNEL ADC_CHANNEL_1     /* ADC3 IN1,  PC3_C/PC2_C */
#define SYNC_V_CHANNEL ADC_CHANNEL_3     /* ADC1 IN3,  PA6/PA7 */
#define SYNC_W_CHANNEL ADC_CHANNEL_4     /* ADC2 IN4,  PC4/PC5 */

/** The DC link, rank 2 on ADC3 behind Phase U. */
#define SYNC_DCBUS_CHANNEL ADC_CHANNEL_10 /* ADC3 IN10, PC0 */

/** The NTC, rank 2 on ADC1 behind Phase V, for the same reason: the thermal
    observer reads it through the meter, and the meter is locked out for as
    long as the drive runs. */
#define SYNC_NTC_CHANNEL ADC_CHANNEL_9    /* ADC1 IN9,  PB0 */

/** The internal temperature sensor, rank 3 on ADC3 behind the DC bus. */
#define SYNC_DIE_CHANNEL ADC_CHANNEL_TEMPSENSOR

/** How far below the top OC5REF falls. */
#define SYNC_TRIGGER_LEAD 15U

/** The injected group's state: whether it is armed and ready, the trigger,
    the latest triple and the counts of updates and overruns. */
static struct
{
  /** CCR5 as last set. */
  uint16_t trigger;

  /* The mean square, accumulated where the samples are. */
  int64_t sq[3];
  int64_t sum[3];
  uint32_t squares;

  board_sync_sample_t latest;
  volatile uint32_t updates;
  volatile uint32_t overruns;
  volatile bool armed;
} s;

static void SYNC_ConfigTrigger(void)
{
  if (s.trigger == 0U)
  {
    s.trigger = (uint16_t)(TIM1->ARR - SYNC_TRIGGER_LEAD);
  }
  /* Channel 5, not 4: CubeMX reported channel 4 in conflict with another
     peripheral and it moved to 5. */
  TIM1->CCR5 = s.trigger;
  MODIFY_REG(TIM1->CR2, TIM_CR2_MMS2, TIM_TRGO2_OC5REF);
}

bool Board_SyncSetTrigger(uint16_t ticks)
{
  /* Straight into CCR5, armed or not: moving the sample point while the
     triples are running is the whole point of being able to move it. */
  bool set = false;

  if (Board_PwmReady() && (ticks <= TIM1->ARR))
  {
    s.trigger = ticks;
    TIM1->CCR5 = ticks;
    set = true;
  }
  return set;
}

uint16_t Board_SyncTrigger(void)
{
  /* CCR5 as written here, the only writer: read every PWM period. */
  return Board_PwmReady() ? s.trigger : 0U;
}

static bool SYNC_ConfigPhase(ADC_HandleTypeDef *hadc, uint32_t channel,
                             uint32_t rank, uint32_t nbr, uint32_t single_diff)
{
  /* Through HAL, not by writing PCSEL directly. */
  ADC_InjectionConfTypeDef in = {0};

  in.InjectedChannel = channel;
  in.InjectedRank = rank;
  in.InjectedSamplingTime = (channel == SYNC_DIE_CHANNEL)
                            ? ADC_SAMPLETIME_810CYCLES_5 : ADC_SAMPLETIME_1CYCLE_5;
  in.InjectedSingleDiff = single_diff;
  in.InjectedOffsetNumber = ADC_OFFSET_NONE;
  in.InjectedNbrOfConversion = nbr;
  in.InjectedDiscontinuousConvMode = DISABLE;
  in.AutoInjectedConv = DISABLE;
  in.QueueInjectedContext = DISABLE;
  in.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO2;
  in.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  in.InjecOversamplingMode = DISABLE;

  return (HAL_ADCEx_InjectedConfigChannel(hadc, &in) == HAL_OK);
}

bool Board_SyncArmed(void)
{
  return s.armed;
}

bool Board_SyncReady(void)
{
  /* A timer to trigger from, and that is all. */
  return Board_PwmReady();
}

/** The codes a phase's slope is taken over: half the span. */
#define SLOPE_CODES 32768

#define SYNC_LEGS 3U

/** The legs' sums since they were last taken, and how many periods they are over. Taken and reset under one disabled
    interrupt, as `Board_SyncLatest` copies the triple: a reader that caught the sum from one period and the count from
    the next would divide by the wrong number. */
static uint32_t squares_taken(int64_t sq[SYNC_LEGS], int64_t sum[SYNC_LEGS])
{
  const uint32_t masked = Board_IrqHold();
  const uint32_t n = s.squares;

  for (uint8_t leg = 0U; leg < SYNC_LEGS; leg++)
  {
    sq[leg] = s.sq[leg];
    sum[leg] = s.sum[leg];
    s.sq[leg] = 0;
    s.sum[leg] = 0;
  }
  s.squares = 0U;
  Board_IrqRelease(masked);
  return n;
}

bool Board_SyncMeanSquare(float *out)
{
  int64_t        sq[SYNC_LEGS] = { 0 };
  int64_t        sum[SYNC_LEGS] = { 0 };
  const uint32_t n = (out != NULL) ? squares_taken(sq, sum) : 0U;
  const uint8_t  legs = (n != 0U) ? SYNC_LEGS : 0U;

  /* The affine conversion undone once, not per sample; its slope over half the span, where
     the record's integer gain trim is whole - over one code it truncated to nothing and the
     trim never reached the mean square (FINDINGS). */
  for (uint8_t leg = 0U; leg < legs; leg++)
  {
    const float k = Board_PhaseAmps(leg, 0);
    const float g = (Board_PhaseAmps(leg, SLOPE_CODES) - k) / (float)SLOPE_CODES;
    const float mean_sq = (float)((double)sq[leg] / (double)n);
    const float mean_c = (float)((double)sum[leg] / (double)n);
    const float amps_sq = (g * g * mean_sq) + (2.0f * g * k * mean_c) + (k * k);

    out[leg] = (amps_sq < 0.0f) ? 0.0f : amps_sq;
  }
  return n != 0U;
}

void Board_SyncLatest(board_sync_sample_t *out)
{
  if (out != NULL)
  {
    /* Copied under a disabled interrupt, not field by field: the loop writes
       all three phases from one conversion and a reader that caught two of
       them from this triple and one from the last would see a current sum that
       never existed. */
    const uint32_t masked = Board_IrqHold();
    *out = s.latest;
    Board_IrqRelease(masked);
  }
}

void Board_SyncOnInjected(const void *hadc)
{
  /* Called from the injected end-of-sequence callback. */
  if (s.armed && (hadc == (const void *)&hadc3))
  {
    /* Through Board_AdcDifferential, not a cast: JDR is offset binary and
       casting it to int16_t put every quiet phase at the negative rail -
       measured, U read -31344 where the meter read +1423. */
    /* The data registers themselves. */
    s.latest.phase[SYNC_U] = (int16_t)Board_AdcDifferential(hadc3.Instance->JDR1);
    s.latest.phase[SYNC_V] = (int16_t)Board_AdcDifferential(hadc1.Instance->JDR1);
    s.latest.phase[SYNC_W] = (int16_t)Board_AdcDifferential(hadc2.Instance->JDR1);
    for (uint8_t leg = 0U; leg < 3U; leg++)
    {
      const int32_t c = s.latest.phase[leg];

      s.sq[leg] += (int64_t)c * (int64_t)c;
      s.sum[leg] += c;
    }
    s.squares++;
    s.latest.at = (uint16_t)TIM1->CNT;
    s.latest.dcbus = hadc3.Instance->JDR2;
    s.latest.mcu_die = hadc3.Instance->JDR3;
    s.latest.ntc = hadc1.Instance->JDR2;
    s.updates++;

    const int16_t logged[4] = { s.latest.phase[SYNC_U], s.latest.phase[SYNC_V],
                                s.latest.phase[SYNC_W], (int16_t)s.latest.at };
    Board_LogPush(BOARD_LOG_SOURCE_PHASES, logged, 4U);
    Board_DaqOnInjected(&s.latest);
    Board_DriveOnSample(s.latest.phase, s.latest.dcbus);
  }
}

void Board_SyncOverrun(void)
{
  s.overruns++;
}

/* The injected groups stopped, no channel left on the sampling network. */
static void latching_off(void)
{
  s.armed = false;

  if (Board_PwmReady())
  {
    (void)HAL_ADCEx_InjectedStop_IT(&hadc3);
    (void)HAL_ADCEx_InjectedStop(&hadc1);
    (void)HAL_ADCEx_InjectedStop(&hadc2);
    hadc1.Instance->PCSEL = 0U;
    hadc2.Instance->PCSEL = 0U;
    hadc3.Instance->PCSEL = 0U;
  }
}

/* Scan mode on, once, on an ADC CubeMX generated without it - the two-rank
   injected sequence needs it. */
static const char *scan_mode_on(ADC_HandleTypeDef *adc, const char *refusal)
{
  const char *refused = NULL;

  if (adc->Init.ScanConvMode != ADC_SCAN_ENABLE)
  {
    adc->Init.ScanConvMode = ADC_SCAN_ENABLE;
    refused = (HAL_ADC_Init(adc) == HAL_OK) ? NULL : refusal;
  }
  return refused;
}

/* The injected groups on their own channels, each its converter's ranks: whether every one configured. */
static bool groups_laid(void)
{
  return SYNC_ConfigPhase(&hadc3, SYNC_U_CHANNEL, ADC_INJECTED_RANK_1, 3U,
                          ADC_DIFFERENTIAL_ENDED)
         && SYNC_ConfigPhase(&hadc3, SYNC_DCBUS_CHANNEL, ADC_INJECTED_RANK_2, 3U,
                             ADC_SINGLE_ENDED)
         && SYNC_ConfigPhase(&hadc3, SYNC_DIE_CHANNEL, ADC_INJECTED_RANK_3, 3U,
                             ADC_SINGLE_ENDED)
         && SYNC_ConfigPhase(&hadc1, SYNC_V_CHANNEL, ADC_INJECTED_RANK_1, 2U,
                             ADC_DIFFERENTIAL_ENDED)
         && SYNC_ConfigPhase(&hadc1, SYNC_NTC_CHANNEL, ADC_INJECTED_RANK_2, 2U,
                             ADC_SINGLE_ENDED)
         && SYNC_ConfigPhase(&hadc2, SYNC_W_CHANNEL, ADC_INJECTED_RANK_1, 1U,
                             ADC_DIFFERENTIAL_ENDED);
}

/* The trigger laid and the groups started on it: NULL, or the reason and the latching off again. */
static const char *groups_started(void)
{
  SYNC_ConfigTrigger();

  s.latest.phase[SYNC_U] = 0;
  s.latest.phase[SYNC_V] = 0;
  s.latest.phase[SYNC_W] = 0;
  s.latest.at = 0U;
  s.sq[0] = 0;
  s.sq[1] = 0;
  s.sq[2] = 0;
  s.sum[0] = 0;
  s.sum[1] = 0;
  s.sum[2] = 0;
  s.squares = 0U;
  s.updates = 0U;
  s.overruns = 0U;

  const bool started = (HAL_ADCEx_InjectedStart(&hadc1) == HAL_OK)
                       && (HAL_ADCEx_InjectedStart(&hadc2) == HAL_OK)
                       && (HAL_ADCEx_InjectedStart_IT(&hadc3) == HAL_OK);

  if (started)
  {
    s.armed = true;
  }
  else
  {
    latching_off();
  }
  return started ? NULL : "an injected group would not start - disarm, check AFE_ON, "
                          "and arm again";
}

/* The injected groups armed: the refusal, NULL where none. */
static const char *arm_groups(void)
{
  /* The group's own channels and no meter's last one beside them. */
  hadc1.Instance->PCSEL = 0U;
  hadc2.Instance->PCSEL = 0U;
  hadc3.Instance->PCSEL = 0U;

  return groups_laid() ? groups_started()
                       : "an injected group would not configure - check AFE_ON is on "
                         "and that no meter read is in flight";
}

/* The converters set to scan, as two ranks need it, and their groups armed: NULL, or the reason. PCSEL is the trap this
   board has already been caught by twice, and the injected path meets it from the other side. */
static const char *latching_on(void)
{
  const char *refused = scan_mode_on(
      &hadc3, "ADC3 would not re-initialise with scan mode on, which the "
              "two-rank injected sequence needs - reset the board");

  if (refused == NULL)
  {
    refused = scan_mode_on(
        &hadc1, "ADC1 would not re-initialise with scan mode on, which the "
                "two-rank injected sequence needs - reset the board");
  }
  return (refused == NULL) ? arm_groups() : refused;
}

const char *Board_SyncArm(void)
{
  const char *refused = NULL;

  if (!Board_SyncReady())
  {
    refused = "no timer to trigger from - TIM1 is not configured, so the "
              "firmware needs regenerating and reflashing";
  }
  else if (s.armed)
  {
    /* Already armed is not a refusal. */
  }
  else
  {
    refused = latching_on();
  }
  return refused;
}

const char *Board_SyncDisarm(void)
{
  const char *refused = NULL;

  if (Board_Drive()->mode != DRIVE_OFF)
  {
    refused = "the drive runs on these samples, its trip with it - set drive "
              "mode 0 (off) first";
  }
  else
  {
    latching_off();
  }
  return refused;
}

void Board_SyncState(board_sync_state_t *out)
{
  if (out != NULL)
  {
    out->ready = Board_SyncReady();
    out->armed = s.armed;
    out->updates = s.updates;
    out->overruns = s.overruns;
    out->trigger = Board_SyncTrigger();
    Board_SyncLatest(&out->latest);
  }
}

bool Board_SyncIrq(void)
{
  /* Once a PWM period: the injected group's end of sequence and its queue
     overflow are the only two flags HAL_ADCEx_InjectedStart_IT enables on
     ADC3. */
  const uint32_t isr = ADC3->ISR;
  bool           ended = false;

  if ((isr & ADC_FLAG_JQOVF) != 0U)
  {
    s.overruns++;
    ADC3->ISR = ADC_FLAG_JQOVF;
  }
  if ((isr & ADC_FLAG_JEOS) != 0U)
  {
    SET_BIT(hadc3.State, HAL_ADC_STATE_INJ_EOC);
    Board_SyncOnInjected(&hadc3);
    /* Clear after the step so an overrun at 100 MIPS sheds one tick instead of livelocking main(). */
    ADC3->ISR = ADC_FLAG_JEOC | ADC_FLAG_JEOS;
    ended = true;
  }
  return ended;
}

/* HAL's weak callbacks, overridden here rather than in core/: main.c holds
   CubeMX functions and the two poll calls, and this is neither. */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  Board_SyncOnInjected(hadc);
}

void HAL_ADCEx_InjectedQueueOverflowCallback(ADC_HandleTypeDef *hadc)
{
  /* The trigger arrived before the last sequence finished. */
  (void)hadc;
  Board_SyncOverrun();
}
