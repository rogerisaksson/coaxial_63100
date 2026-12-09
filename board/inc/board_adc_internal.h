/** board_adc_internal.h - Shared ADC channel descriptors and helpers across board_adc units. */
#ifndef BOARD_ADC_INTERNAL_H
#define BOARD_ADC_INTERNAL_H

#include "board.h"
#include "board_units.h"
#include "board_hw.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The converter's 16-bit result: the full scale of codes, the half of it
   that is a differential reading's span, and the mid code that reads 0 V in
   offset binary. */
#define ADC_CODES      65536.0f
#define ADC_HALF_CODES 32768.0f
#define ADC_MID_CODE   32768

/* The calibration record is indexed by these same numbers, and the record's
   length is checked against the table at compile time: a row added without a
   matching row there is a channel that would silently stop being corrected. */
#define CH_PHASE_U 0U
#define CH_PHASE_V 1U
#define CH_PHASE_W 2U
#define CH_NTC     4U
#define CH_DCBUS   5U
#define CH_MCU_DIE 9U   /* last row: the internal sensor */

/* One row per configured ADC channel, read and printed in a single table. */
typedef enum
{
  ADC_UNIT_NONE = 0,   /* leave the scaled/unit columns empty */
  ADC_UNIT_DCBUS,      /* volts at the DC bus, via the external divider */
  ADC_UNIT_NTC,        /* degrees C, via the R25/B thermistor conversion */
  ADC_UNIT_PHASE,      /* amperes, via the shunt and the amplifier gain */
  /* Two more voltages, and two more dividers. */
  ADC_UNIT_RAIL5,      /* the +5 rail, through R113's 10k/10k */
  ADC_UNIT_VGATE,      /* the gate driver supply, 47k+10k over 10k */
  ADC_UNIT_DIE         /* degrees C, from the die's factory calibration */
} AdcUnit;

typedef struct
{
  ADC_HandleTypeDef *hadc;

  const char        *adcName;
  uint32_t           channel;
  const char        *chName;
  const char        *pin;
  uint32_t           singleDiff;
  const char        *signal;   /* "" where the pin has no assigned signal */
  AdcUnit            unit;
  uint32_t           sampleTime; /* 0 = use the shared setting */
} AdcChannelDesc;

const AdcChannelDesc *board_adc_row(uint8_t index);
float board_adc_cal_vref(void);
float board_adc_code_to_volts(int32_t code, uint32_t single_diff);
float board_adc_dcbus_volts(float v_node);
float board_adc_phase_amps(float v_pin);
bool board_adc_read_row(const AdcChannelDesc *d, int32_t *raw, float *volts);
bool board_adc_read_index(uint8_t index, int32_t *raw, float *volts);

#endif /* BOARD_ADC_INTERNAL_H */
