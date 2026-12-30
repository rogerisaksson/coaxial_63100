/** board_adc.c - The ADC channel table and its reads. */
#include "board_adc_internal.h"

#include <math.h>
#include <stddef.h>

/* ADC+/- reference. */
float board_adc_cal_vref(void)
{
  return (float)Board_Cal()->vref_uv / MICRO_PER_UNIT;
}

/* One formula for what a code is worth, so the corrected read below cannot
   drift from the raw one above it. */

/* 1.5 cycles by default: FINDINGS records it as ruled out for the quiet
   channels because the 15 nF node cap supplies the S&H charge. */
static uint32_t s_sample_time = ADC_SAMPLETIME_1CYCLE_5;
static uint8_t  s_sample_index;

bool Board_AdcSetSampleTime(uint8_t index)
{
  /** The eight sampling times the H7 offers, shortest first. */
  static const uint32_t SAMPLE_TIMES[] =
  {
    ADC_SAMPLETIME_1CYCLE_5,   ADC_SAMPLETIME_2CYCLES_5,
    ADC_SAMPLETIME_8CYCLES_5,  ADC_SAMPLETIME_16CYCLES_5,
    ADC_SAMPLETIME_32CYCLES_5, ADC_SAMPLETIME_64CYCLES_5,
    ADC_SAMPLETIME_387CYCLES_5, ADC_SAMPLETIME_810CYCLES_5,
  };
  bool set = false;

  if (index < (sizeof(SAMPLE_TIMES) / sizeof(SAMPLE_TIMES[0])))
  {
    s_sample_time = SAMPLE_TIMES[index];
    s_sample_index = index;
    set = true;
  }
  return set;
}

uint8_t Board_AdcSampleTime(void)
{
  return s_sample_index;
}

int32_t Board_AdcDifferential(uint32_t raw)
{
  /* Offset binary, 32768 = 0 V (proven on ADC3 CH1 against 0.5 V). */
  return (int32_t)raw - ADC_MID_CODE;
}

float board_adc_code_to_volts(int32_t code, uint32_t single_diff)
{
  return (single_diff == ADC_SINGLE_ENDED)
         ? ((float)code / ADC_CODES) * board_adc_cal_vref()
         : ((float)code / ADC_HALF_CODES) * board_adc_cal_vref();
}

#define ADC_POLL_MS 10U   /* a conversion's time at the most */

/* One blocking read: rank 1 reconfigured, Start/PollForConversion/GetValue/Stop. */
static bool ADC_ReadOneChannel(ADC_HandleTypeDef *hadc, uint32_t channel, uint32_t singleDiff,
                               int32_t *outRaw, float *outVolts, uint32_t sampleTime)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  *outRaw = 0;
  *outVolts = 0.0f;

  sConfig.Channel = channel;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  /* Per channel, falling back to the shared setting. */
  sConfig.SamplingTime = (sampleTime != 0U) ? sampleTime : s_sample_time;
  sConfig.SingleDiff = singleDiff;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;

  /* HAL only ORs into PCSEL and never clears it, so every channel ever
     configured on this ADC stays preselected and connected to the sampling
     network (measured on target: ADC3 PCSEL = 0xC03, i.e. */
  /* Not while the current loop owns the converters. */
  const bool ours = !Board_SyncArmed();

  if (ours)
  {
    hadc->Instance->PCSEL = 0U;
  }
  const bool started = ours && (HAL_ADC_ConfigChannel(hadc, &sConfig) == HAL_OK) && (HAL_ADC_Start(hadc) == HAL_OK);

  if (started)
  {
    /* The STO chain's pump fed while the converter works: a host's read of many samples
       blocks main() for milliseconds, and the pump starves past about 120 us. */
    Board_StoKeepalive();
  }
  /* A timed-out conversion fails rather than leaving *outRaw at 0. */
  const bool read = started && (HAL_ADC_PollForConversion(hadc, ADC_POLL_MS) == HAL_OK);

  if (read)
  {
    const uint32_t raw = HAL_ADC_GetValue(hadc);

    *outRaw = (singleDiff == ADC_SINGLE_ENDED)
              ? (int32_t)raw                  /* 0..65535, 0 = 0 V */
              : Board_AdcDifferential(raw);
    *outVolts = board_adc_code_to_volts(*outRaw, singleDiff);
  }
  if (started)
  {
    (void)HAL_ADC_Stop(hadc);
  }
  return read;
}

/* NTC on PB0 (ADC1 IN9): 3.3V -> NTC (high side) -> PB0 -> 10k fixed (low
   side) -> GND. */
static float NTC_VoltsToCelsius(float v_node)
{
  const board_cal_t *cal = Board_Cal();
  const float vref = board_adc_cal_vref();
  float celsius = NAN;

  if ((v_node <= 0.0f) || (v_node >= vref))
  {
    /* The divider math breaks down at the rails. */
  }
  else
  {
    const float t25 = (float)cal->ntc_t25_ck / 100.0f;
    const float beta = (float)cal->ntc_beta_mk / MILLI_PER_UNIT;
    float r_ntc = (float)cal->ntc_rfixed_ohm * ((vref / v_node) - 1.0f);
    float inv_T = (1.0f / t25) + (1.0f / beta) *
                  logf(r_ntc / (float)cal->ntc_r25_ohm);
    celsius = (1.0f / inv_T) - KELVIN_AT_ZERO_C;
  }
  return celsius;
}

/** The die, C, off its factory points (TS_CAL1, TS_CAL2 at 3.3 V): the LL macro's
    arithmetic in float - its whole degrees put 0.5 K steps under a reading the thermal
    identification anchors on. */
static float die_celsius(int32_t raw)
{
  const float c1 = (float)*TEMPSENSOR_CAL1_ADDR;
  const float c2 = (float)*TEMPSENSOR_CAL2_ADDR;
  const float code = (float)raw * board_adc_cal_vref() * (float)MILLI_PER_UNIT
                     / (float)TEMPSENSOR_CAL_VREFANALOG;

  return (c2 > c1)
         ? ((float)TEMPSENSOR_CAL1_TEMP
            + (code - c1) * (float)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (c2 - c1))
         : NAN;
}

/* PC0/IN10 is fed through an external 49.9k/2.2k resistor divider (R12/R11,
   top/bottom to GND), so the pin voltage is only 2.2/(49.9+2.2) of the real
   DC bus voltage. */
float board_adc_dcbus_volts(float v_node)
{
  const board_cal_t *cal = Board_Cal();

  return v_node * (float)(cal->bus_r_top_ohm + cal->bus_r_bottom_ohm) /
         (float)cal->bus_r_bottom_ohm;
}

/* A phase code is the drop across RU1||RU2 - two 7 mohm WSHM2818, so 3.5
   mohm - seen through the THS4551's Rf 1.5k over Rg 330. */
float board_adc_phase_amps(float v_pin)
{
  const board_cal_t *cal = Board_Cal();
  const float volts_per_amp = ((float)cal->shunt_uohm / MICRO_PER_UNIT) *
                              ((float)cal->amp_gain_ppm / PPM_PER_UNIT);

  return v_pin / volts_per_amp;
}

/* Pass 1: every single-ended channel (these ride on the same ADC silicon as
   a phase, but aren't phase current/voltage themselves - labelled by pin/
   purpose rather than U/V/W). */
/* Which ADC carries which phase is fixed by the pinout, not by preference: U
   on ADC3, V on ADC1, W on ADC2. */
static const AdcChannelDesc s_adcTable[] =
{
  { &hadc3, "ADC3", ADC_CHANNEL_1,  "IN1",  "PC3_C/PC2_C", ADC_DIFFERENTIAL_ENDED, "Phase U", ADC_UNIT_PHASE  , 0U },
  { &hadc1, "ADC1", ADC_CHANNEL_3,  "IN3",  "PA6/PA7",     ADC_DIFFERENTIAL_ENDED, "Phase V", ADC_UNIT_PHASE  , 0U },
  { &hadc2, "ADC2", ADC_CHANNEL_4,  "IN4",  "PC4/PC5",     ADC_DIFFERENTIAL_ENDED, "Phase W", ADC_UNIT_PHASE  , 0U },
  { &hadc2, "ADC2", ADC_CHANNEL_5,  "IN5",  "PB1",         ADC_SINGLE_ENDED,       "Clevel",  ADC_UNIT_NONE  , 0U },
  { &hadc1, "ADC1", ADC_CHANNEL_9,  "IN9",  "PB0",         ADC_SINGLE_ENDED,       "NTC",     ADC_UNIT_NTC   , 0U },
  { &hadc3, "ADC3", ADC_CHANNEL_10, "IN10", "PC0",         ADC_SINGLE_ENDED,       "DC bus",  ADC_UNIT_DCBUS , 0U },
  { &hadc3, "ADC3", ADC_CHANNEL_11, "IN11", "PC1",         ADC_SINGLE_ENDED,       "Cinj",    ADC_UNIT_NONE  , 0U },
  /* The two supply senses, both single-ended off ADC1. */
  { &hadc1, "ADC1", ADC_CHANNEL_18, "IN18", "PA4",         ADC_SINGLE_ENDED,       "+5V",   ADC_UNIT_RAIL5   , 0U },
  { &hadc1, "ADC1", ADC_CHANNEL_19, "IN19", "PA5",         ADC_SINGLE_ENDED,       "Vgate", ADC_UNIT_VGATE   , 0U },

  /* The die's own thermometer. */
  { &hadc3, "ADC3", ADC_CHANNEL_TEMPSENSOR, "VSENSE", "internal", ADC_SINGLE_ENDED, "MCU die", ADC_UNIT_DIE, ADC_SAMPLETIME_810CYCLES_5 },
};

uint8_t Board_AdcCount(void)
{
  return (uint8_t)(sizeof(s_adcTable) / sizeof(s_adcTable[0]));
}

const AdcChannelDesc *board_adc_row(uint8_t index)
{
  return (index < Board_AdcCount()) ? &s_adcTable[index] : NULL;
}

/** Amperes from a centred phase code, channel trim included. */
float Board_PhaseAmps(uint8_t leg, int32_t centred)
{
  static const uint8_t index[3] = { CH_PHASE_U, CH_PHASE_V, CH_PHASE_W };
  float amps = 0.0f;

  if (leg < 3U)
  {
    amps = board_adc_phase_amps(board_adc_code_to_volts(Board_CalApply(index[leg], centred),
                                                        ADC_DIFFERENTIAL_ENDED));
  }
  return amps;
}

bool Board_AdcIsPhase(uint8_t index)
{
  return (index == CH_PHASE_U) || (index == CH_PHASE_V) ||
         (index == CH_PHASE_W);
}

int32_t Board_AdcPhaseSlot(uint8_t index, const int16_t *phase)
{
  /* The injected triple is U, V, W in that order - board_sync.c's SYNC_U,
     SYNC_V, SYNC_W - and so is the channel table's first three rows. */
  int32_t slot = 0;

  if (phase == NULL)
  {
    /* No sample: 0. */
  }
  else if (index == CH_PHASE_U) { slot = phase[0]; }
  else if (index == CH_PHASE_V) { slot = phase[1]; }
  else                          { slot = phase[2]; }
  return slot;
}

bool Board_AdcInjected(uint8_t index)
{
  /* Injected sequence: phases, DC link and MCU die on ADC3, NTC on ADC1. */
  return Board_AdcIsPhase(index) || (index == CH_DCBUS) ||
         (index == CH_NTC) || (index == CH_MCU_DIE);
}

int32_t Board_AdcInjectedSlot(uint8_t index,
                              const board_sync_sample_t *sample)
{
  int32_t slot = 0;

  if (sample == NULL)
  {
    /* No sample: 0. */
  }
  else if (index == CH_DCBUS) { slot = (int32_t)sample->dcbus; }
  else if (index == CH_NTC)     { slot = (int32_t)sample->ntc; }
  else if (index == CH_MCU_DIE) { slot = (int32_t)sample->mcu_die; }
  else                          { slot = Board_AdcPhaseSlot(index, sample->phase); }
  return slot;
}

_Static_assert(BOARD_CAL_CHANNELS ==
               (sizeof(s_adcTable) / sizeof(s_adcTable[0])),
               "the calibration record and the ADC table disagree on how "
               "many channels there are");

/* The CH_* constants index the table unchecked: these hold them inside it. */
_Static_assert(CH_MCU_DIE < (sizeof(s_adcTable) / sizeof(s_adcTable[0])),
               "CH_MCU_DIE is past the end of the ADC table");

/* The acquisition task's arrays are sized by their own constant, which is
   the table's length. */
_Static_assert(BOARD_DAQ_MAX_CHANNELS ==
               (sizeof(s_adcTable) / sizeof(s_adcTable[0])),
               "the acquisition task cannot reach every ADC channel");
_Static_assert(CH_DCBUS < (sizeof(s_adcTable) / sizeof(s_adcTable[0])),
               "CH_DCBUS is past the end of the ADC table");
_Static_assert(CH_NTC < (sizeof(s_adcTable) / sizeof(s_adcTable[0])),
               "CH_NTC is past the end of the ADC table");
_Static_assert(CH_PHASE_W < (sizeof(s_adcTable) / sizeof(s_adcTable[0])),
               "CH_PHASE_W is past the end of the ADC table");

/* One uncorrected read of a table row: the code as the converter gave it. */
bool board_adc_read_row(const AdcChannelDesc *d, int32_t *raw, float *volts)
{
  return ADC_ReadOneChannel(d->hadc, d->channel, d->singleDiff, raw, volts,
                            d->sampleTime);
}

/* One read by table index, corrected. */
bool board_adc_read_index(uint8_t index, int32_t *raw, float *volts)
{
  const AdcChannelDesc *d = &s_adcTable[index];
  bool read = true;

  /* The meter is locked out while the injected group owns PCSEL, but what the group
     converts is latched every period - the triple, and as rank 2 the DC link on ADC3 and the
     NTC on ADC1: read off the latest, the thermal observer keeps its thermometer, the link
     its reading and a software-clocked task its phases under the drive. */
  if (Board_SyncArmed() && Board_AdcInjected(index))
  {
    board_sync_sample_t latched;

    Board_SyncLatest(&latched);
    *raw = Board_CalApply(index, Board_AdcInjectedSlot(index, &latched));
    *volts = board_adc_code_to_volts(*raw, d->singleDiff);
  }
  else if (board_adc_read_row(d, raw, volts))
  {
    *raw = Board_CalApply(index, *raw);
    *volts = board_adc_code_to_volts(*raw, d->singleDiff);
  }
  else
  {
    read = false;
  }
  return read;
}

static uint8_t board_adc_index(const ADC_HandleTypeDef *h)
{
  uint8_t which = 0U;

  if (h == &hadc1)      { which = 1U; }
  else if (h == &hadc2) { which = 2U; }
  else if (h == &hadc3) { which = 3U; }
  else                  { /* none of the three */ }
  return which;
}

static uint8_t board_unit(AdcUnit u)
{
  uint8_t unit = BOARD_UNIT_NONE;

  if (u == ADC_UNIT_DCBUS)      { unit = BOARD_UNIT_MILLIVOLT; }
  else if (u == ADC_UNIT_NTC)   { unit = BOARD_UNIT_CENTIDEGC; }
  else if (u == ADC_UNIT_PHASE) { unit = BOARD_UNIT_MILLIAMP; }
  else if (u == ADC_UNIT_RAIL5) { unit = BOARD_UNIT_MILLIVOLT; }
  else if (u == ADC_UNIT_VGATE) { unit = BOARD_UNIT_MILLIVOLT; }
  else if (u == ADC_UNIT_DIE)   { unit = BOARD_UNIT_CENTIDEGC; }
  else                          { /* a reading with no unit */ }
  return unit;
}

bool Board_AdcChan(uint8_t index, board_chan_t *info)
{
  bool known = false;

  if ((index < Board_AdcCount()) && (info != NULL))
  {
    const AdcChannelDesc *d = &s_adcTable[index];

    info->adc_index    = board_adc_index(d->hadc);
    info->channel      = (uint8_t)__LL_ADC_CHANNEL_TO_DECIMAL_NB(d->channel);
    info->pin          = d->pin;
    info->differential = (d->singleDiff == ADC_DIFFERENTIAL_ENDED);
    info->signal       = d->signal;
    info->unit         = board_unit(d->unit);
    known = true;
  }
  return known;
}

/* A row's reading `v`, V, and its corrected code `raw` as the wire has them: microvolts, and
   the quantity the row's unit names. */
static void scale_reading(const AdcChannelDesc *d, float v, int32_t raw, int32_t *microvolts,
                          int32_t *scaled)
{
  *microvolts = (int32_t)(v * MICRO_PER_UNIT);
  *scaled     = 0;

  if (d->unit == ADC_UNIT_DCBUS)
  {
    const float millivolts = board_adc_dcbus_volts(v) * MILLI_PER_UNIT;

    *scaled = (int32_t)millivolts;
  }

  if (d->unit == ADC_UNIT_NTC)
  {
    const float c = NTC_VoltsToCelsius(v);
    *scaled = (!isfinite(c)) ? 0 : (int32_t)(c * CENTI_PER_UNIT);
  }

  if (d->unit == ADC_UNIT_PHASE)
  {
    const float milliamps = board_adc_phase_amps(v) * MILLI_PER_UNIT;

    *scaled = (int32_t)milliamps;
  }

  if (d->unit == ADC_UNIT_DIE)
  {
    /* The die's own factory calibration, read from system memory. */
    const float c = die_celsius(raw);

    *scaled = (!isfinite(c)) ? 0 : (int32_t)(c * CENTI_PER_UNIT);
  }

  /* The two rails behind a divider: the record's resistors, and no reading
     through a divider whose bottom leg is unknown. */
  const bool divided = (d->unit == ADC_UNIT_RAIL5) || (d->unit == ADC_UNIT_VGATE);
  const board_cal_t *cal = Board_Cal();
  const uint32_t top = (d->unit == ADC_UNIT_RAIL5)
                     ? cal->r5_r_top_ohm : cal->vg_r_top_ohm;
  const uint32_t bottom = (d->unit == ADC_UNIT_RAIL5)
                        ? cal->r5_r_bottom_ohm : cal->vg_r_bottom_ohm;

  if (divided && (bottom > 0UL))
  {
    const uint32_t whole = top + bottom;
    const float    millivolts = v * (float)whole / (float)bottom * MILLI_PER_UNIT;

    *scaled = (int32_t)millivolts;
  }
}

bool Board_AdcRead(uint8_t index, int32_t *raw, int32_t *microvolts, int32_t *scaled)
{
  float v;
  bool  read = false;

  if ((index < Board_AdcCount()) && (raw != NULL) && (microvolts != NULL) && (scaled != NULL) &&
      board_adc_read_index(index, raw, &v))
  {
    scale_reading(&s_adcTable[index], v, *raw, microvolts, scaled);
    read = true;
  }
  return read;
}

bool Board_PhaseRaw(int32_t *u, int32_t *v, int32_t *w)
{
  float fu;
  float fv;
  float fw;
  bool  read = false;

  if ((u != NULL) && (v != NULL) && (w != NULL))
  {
    /* One failed phase refuses the scan whole. */
    read = board_adc_read_index(CH_PHASE_U, u, &fu) &&
           board_adc_read_index(CH_PHASE_V, v, &fv) &&
           board_adc_read_index(CH_PHASE_W, w, &fw);
  }
  return read;
}

void Board_PhaseScale(uint8_t leg, int32_t *offset_raw, float *amps_per_code)
{
  /* Board_PhaseAmps, linearised: the record is affine in the code and the
     shunt arithmetic is linear in the volts, so one factor carries the lot. */
  static const uint8_t index[3] = { CH_PHASE_U, CH_PHASE_V, CH_PHASE_W };
  int32_t offset = 0;
  int32_t ppm = 0;

  if (leg < 3U)
  {
    (void)Board_CalChannel(index[leg], &offset, &ppm);
    *offset_raw = offset;
    *amps_per_code = (1.0f + (float)ppm / PPM_PER_UNIT)
                     * board_adc_phase_amps(board_adc_code_to_volts(1, ADC_DIFFERENTIAL_ENDED));
  }
  else
  {
    *offset_raw = 0;
    *amps_per_code = 0.0f;
  }
}

void Board_DcBusScale(int32_t *offset_raw, float *volts_per_code)
{
  int32_t offset = 0;
  int32_t ppm = 0;

  (void)Board_CalChannel(CH_DCBUS, &offset, &ppm);
  *offset_raw = offset;
  *volts_per_code = (1.0f + (float)ppm / PPM_PER_UNIT)
                    * board_adc_dcbus_volts(board_adc_code_to_volts(1, ADC_SINGLE_ENDED));
}

bool Board_DcBus(int32_t *raw, int32_t *millivolts)
{
  float v;
  bool  read = false;

  if ((raw != NULL) && (millivolts != NULL) && board_adc_read_index(CH_DCBUS, raw, &v))
  {
    const float mv = board_adc_dcbus_volts(v) * MILLI_PER_UNIT;

    *millivolts = (int32_t)mv;
    read = true;
  }
  return read;
}

/** The MCU's own die, centi-degrees C. */
bool Board_McuDie(int32_t *raw, int32_t *centidegc)
{
  int32_t microvolts = 0;
  bool    read = false;

  if ((raw != NULL) && (centidegc != NULL))
  {
    read = Board_AdcRead(CH_MCU_DIE, raw, &microvolts, centidegc);
  }
  return read;
}

bool Board_Ntc(int32_t *raw, int32_t *centidegc)
{
  float       v = 0.0f;
  const bool  converted = (raw != NULL) && (centidegc != NULL) && board_adc_read_index(CH_NTC, raw, &v);
  const float c = converted ? NTC_VoltsToCelsius(v) : NAN;
  /* NAN/Inf at the divider rails, where the resistance is not recoverable. */
  const bool  read = isfinite(c) != 0;

  if (read)
  {
    *centidegc = (int32_t)(c * CENTI_PER_UNIT);
  }
  return read;
}
