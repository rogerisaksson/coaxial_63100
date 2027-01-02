/** board_thermal_internal.h - Shared observer glue state across board_thermal units. */
#ifndef BOARD_THERMAL_INTERNAL_H
#define BOARD_THERMAL_INTERNAL_H

#include "board_limits.h"
#include "board.h"
#include "board_units.h"
#include "board_drive.h"
#include "board_hw.h"
#include "board_power.h"
#include "drive.h"
#include "thermal.h"
#include "thermal_ident.h"
#include "thermal_run.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** The thermal glue's state: the observer, its losses and power, the envelope and its
    budget, the three thermometers' sampling, the identification, the ceilings' margin. */
typedef struct
{
  /** The observer, its identification and its envelope: the core's, one code. */
  thermal_run_t run;

  /** The last DC link voltage that was a measurement, volts. */
  float link_volts;
  bool ready;
  uint32_t last_ms;
  /* The clamp's derate held off until this tick: thermal op 14. */
  bool wep;
  uint32_t wep_until;
  /* The host's airspeed across the board, m/s, held until this tick: op 16. */
  bool airspeed_active;
  float airspeed;
  uint32_t airspeed_until;
  bool holding;                   /**< the thermal observer holds the AFE rail */
  uint32_t held_ms;               /**< when it took it */
  bool afe_was;                   /**< the rail at the last poll */
  uint32_t afe_up_ms;             /**< when the rail was last seen coming up */
  uint32_t sampled_ms;            /**< when the last sample finished */
  thermal_sense_t last_seen;
  uint32_t seen_ms;               /**< when last_seen was taken */
  bool seen;                      /**< whether anything has answered */
  uint32_t every_ms;
  uint32_t settle_ms;
  /** The observer's clock, ms since init: the wall's times `haste`. The
      sampling, the trip cap and `seen_ms` run on it. */
  uint32_t millis;
  uint32_t haste;
  uint32_t steps;                 /**< model integrations, for a rate */
  float speed_rpm;                /**< the rotor at the last step */
} board_thermal_state_t;

extern board_thermal_state_t board_thermal_s;

float board_thermal_margin_floor(void);
void board_thermal_soa_from_cal(void);
void board_thermal_network_from_cal(thermal_cfg_t *cfg);
void board_thermal_losses_from_cal(thermal_loss_t *loss);
void board_thermal_network_refresh(void);

#endif /* BOARD_THERMAL_INTERNAL_H */
