/** board_thermal.c - The thermal observer and its envelope on this hardware. */
#include "board_thermal_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* The reply's arrays are sized by literals in board.h; the loops that fill
   them run to the enum in thermal.h. */
_Static_assert(BOARD_THERMAL_NODES == (int)THERMAL_NODES, "board.h's node count is thermal.h's");
_Static_assert(BOARD_THERMAL_EDGES == THERMAL_EDGES, "board.h's edge count is thermal.h's");
_Static_assert(BOARD_THERMAL_IDENT_SCALES == THERMAL_IDENT_RECORD,
               "board.h's scale count is thermal_ident.h's");

board_thermal_state_t board_thermal_s = {
  .link_volts = -1.0f, .last_seen = { NAN, NAN, NAN }, .every_ms = THERMAL_SAMPLE_EVERY_MS,
  .settle_ms = THERMAL_SAMPLE_SETTLE_MS, .haste = 1U
};

/* The network's start where no NTC has answered, C; a float's bounds that still fit an int32. */
#define THERMAL_DEFAULT_START_C 25.0f
#define THERMAL_SAT_I32_MIN_F   (-2147483648.0f)
#define THERMAL_SAT_I32_MAX_F   2147483520.0f

static int32_t sat_i32(float x)
{
  int32_t out;

  if (!isfinite(x))
  {
    out = 0;
  }
  else if (x <= THERMAL_SAT_I32_MIN_F)
  {
    out = INT32_MIN;
  }
  else if (x >= THERMAL_SAT_I32_MAX_F)
  {
    out = INT32_MAX;
  }
  else
  {
    out = (int32_t)x;
  }
  return out;
}

void Board_ThermalInit(void)
{
  thermal_cfg_t base;
  thermal_loss_t loss;

  /* Start on the NTC where its reference is up, otherwise somewhere plausible: down, it
     reads mid-scale. */
  int32_t raw = 0;
  int32_t centi = 0;
  const bool have = Board_AfeOn() && Board_Ntc(&raw, &centi);
  const float start_c = have ? ((float)centi / CENTI_PER_UNIT) : THERMAL_DEFAULT_START_C;

  board_thermal_network_from_cal(&base);
  board_thermal_losses_from_cal(&loss);
  board_thermal_s.millis = 0U;
  thermal_run_init(&board_thermal_s.run, &base, &loss, start_c);
  /* The envelope comes from the calibration record, not from this file. */
  board_thermal_soa_from_cal();
  board_thermal_s.last_ms = HAL_GetTick();
  board_thermal_s.sampled_ms = 0U;
  board_thermal_s.held_ms = board_thermal_s.last_ms;
  board_thermal_s.holding = false;
  board_thermal_s.afe_was = Board_AfeOn();
  board_thermal_s.afe_up_ms = board_thermal_s.last_ms;
  board_thermal_s.wep = false;
  board_thermal_s.airspeed = 0.0f;
  board_thermal_s.airspeed_active = false;
  board_thermal_s.steps = 0U;
  board_thermal_s.speed_rpm = 0.0f;
  board_thermal_s.ready = true;
}

/** Read every thermometer. */
static void sense_read(thermal_sense_t *out)
{
  int32_t raw = 0;
  int32_t centi = 0;

  /* The three need the AFE's reference: without it the thermistor reads mid-scale, 25.00 C,
     and the MCU's die 545 C (FINDINGS). */
  if (Board_AfeOn())
  {
    out->ntc_c = Board_Ntc(&raw, &centi) ? ((float)centi / CENTI_PER_UNIT) : NAN;
    out->mcu_c = Board_McuDie(&raw, &centi) ? ((float)centi / CENTI_PER_UNIT) : NAN;

    /* The A1335 sits in the AFE corner, so its die anchors that node, not the
       board. */
    out->afe_c = Board_AngleDie(&centi) ? ((float)centi / CENTI_PER_UNIT) : NAN;
  }
}

/** A sample when one is due on the observer's clock, `clock`; the reference
    settles on the wall's, `now`. The rail up by another: read once it has settled, borrow nothing. Borrowed: held till
    the reference has come up, read, and given back. */
static void sense_sample(uint32_t now, uint32_t clock, thermal_sense_t *out)
{
  out->ntc_c = NAN;
  out->afe_c = NAN;
  out->mcu_c = NAN;

  /* Zero is off: unsigned, a zero period would borrow the rail every poll. */
  const bool due = (board_thermal_s.every_ms != 0U)
                   && ((clock - board_thermal_s.sampled_ms) >= board_thermal_s.every_ms);
  const bool holding = board_thermal_s.holding;
  const bool up = Board_AfeOn();
  const uint32_t since = holding ? board_thermal_s.held_ms : board_thermal_s.afe_up_ms;
  const bool settled = (now - since) >= board_thermal_s.settle_ms;
  const bool reads = up && settled && (holding || due);
  const bool asks = !holding && due && !up;

  if (reads)
  {
    sense_read(out);
  }
  if (reads && holding)
  {
    (void)Board_PowerRelease(BOARD_RAIL_AFE, BOARD_USER_THERMAL);
  }
  const bool borrowed = asks && Board_PowerAcquire(BOARD_RAIL_AFE, BOARD_USER_THERMAL);

  board_thermal_s.held_ms = borrowed ? now : board_thermal_s.held_ms;   /* the reference has not come up yet */
  board_thermal_s.holding = borrowed || (holding && up && !settled);
  /* Refused, armed: back off a whole interval rather than retrying at 10 Hz. */
  board_thermal_s.sampled_ms = (reads || (asks && !borrowed)) ? clock : board_thermal_s.sampled_ms;
}

/** The rotor's mechanical speed, rpm, off the estimate the loop runs on: its electrical rad/s
    over the record's pole pairs. The chain beside it (obs, a PLL of 200 and 8 000) does not
    acquire a rotor spooled at 81 000 rad/s^2: 0-4 rad/s at a hover's 2 957. */
static float speed_now(void)
{
  const drive_t *d = Board_Drive();
  const uint32_t pairs = Board_Cal()->motor_pole_pairs;
  float          rpm = 0.0f;

  if ((d != NULL) && (pairs != 0U) && (d->mode != DRIVE_OFF) && (isfinite(d->omega_hat) != 0))
  {
    const float mech = fabsf(d->omega_hat) / (float)pairs;   /* rad/s */

    rpm = mech * 60.0f / TWO_PI_F;
  }
  return rpm;
}

/** The phases' currents and their mean squares, the model's where the drive runs on it, else the synced triple's: none
    where neither is. */
static void phases_now(thermal_load_t *load)
{
  const drive_t *d = Board_Drive();
  const bool     model = (d != NULL) && (d->source == DRIVE_SOURCE_MODEL);
  const bool     armed = Board_SyncArmed();

  if (model && armed)
  {
    float drain[BOARD_PWM_PHASES];

    (void)Board_SyncMeanSquare(drain);
  }
  if (model)
  {
    for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
    {
      load->phase_amps[i] = d->model.i_abc[i];
    }
    (void)Board_DriveModelMeanSquare(load->phase_sq);
  }
  else if (armed)
  {
    board_sync_sample_t sample;

    Board_SyncLatest(&sample);
    for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
    {
      /* Through Board_PhaseAmps, so the shunt and gain stay in the
         calibration record. */
      load->phase_amps[i] = Board_PhaseAmps(i, sample.phase[i]);
    }

    /* The mean square, which is what the conduction is made of. */
    (void)Board_SyncMeanSquare(load->phase_sq);
  }
  else
  {
    /* Neither the model nor the synced triple: no phase current. */
  }
}

/** What heats the board this step: the duties, the synced triple's currents, the link
    while the AFE reads it, the record's dead time, the drive's speed. */
static void load_now(thermal_load_t *load)
{
  const uint32_t period = Board_PwmPeriod();

  load->afe_on = Board_AfeOn();
  /* The drivers' supply is FAULTOUT's (PE15): U9's +15V7 on the schematic's board; on the
     unmodified bench board it follows AFE_ON inversely. */
  load->switching = Board_PwmIsEnabled() && Board_Pe15();
  for (uint8_t i = 0U; i < 3U; i++)
  {
    load->duty[i] = (period > 0U)
                    ? ((float)Board_PwmGetDuty(i) / (float)period) : 0.0f;
  }

  phases_now(load);

  int32_t dc_raw = 0;
  int32_t millivolt = 0;
  if (load->afe_on && Board_DcBus(&dc_raw, &millivolt))
  {
    board_thermal_s.link_volts = (float)millivolt / MILLI_PER_UNIT;
  }
  /* Zero says "never measured", and the model falls back to the voltage its
     switching figure was calibrated at rather than inventing a scale. */
  load->link_volts = (board_thermal_s.link_volts > 0.0f) ? board_thermal_s.link_volts : 0.0f;
  load->t_dead_s = (float)Board_Cal()->deadtime_ns * 1.0e-9f;
  load->speed_rpm = speed_now();
}

/** The emergency power's grant on or off, for the envelope and the drive's own ceiling at once: kept by each, the
    envelope's ran out and the drive stood on its silicon's most for good. */
static void wep_to(bool on)
{
  board_thermal_s.wep = on;
  Board_DriveSetWep(on ? 1.0f : 0.0f);
}

/** A slice of the run on this poll's load and sample, the clamp and the stage acted on - the
    one place this file acts rather than reports. The STO chain's pump fed between the run's
    parts: a slice at -O0 is 140 000 instructions. */
static void run_slice(const thermal_load_t *load, const thermal_sense_t *seen, uint32_t slice)
{
  thermal_run_in_t in;
  thermal_run_out_t out;

  in.load = *load;
  /* The host's airspeed while it holds; the core folds it into the rotor's wash. */
  const uint32_t airspeed_left = board_thermal_s.airspeed_until - HAL_GetTick();

  if (board_thermal_s.airspeed_active && ((int32_t)airspeed_left <= 0))
  {
    board_thermal_s.airspeed_active = false;
  }
  in.load.airspeed_m_s = board_thermal_s.airspeed_active ? board_thermal_s.airspeed : 0.0f;
  in.seen = *seen;
  in.slice_ms = slice;
  in.clock_ms = board_thermal_s.millis;
  const uint32_t wep_left = board_thermal_s.wep_until - HAL_GetTick();

  if (board_thermal_s.wep && ((int32_t)wep_left <= 0))
  {
    wep_to(false);
  }
  in.wep = board_thermal_s.wep;
  in.switching = Board_PwmIsEnabled();
  in.clamp_amps = Board_DriveClamp();
  thermal_run_slice(&board_thermal_s.run, &in, &out, Board_StoKeepalive);
  Board_DriveDerate(out.derate);
  if (out.drop)
  {
    Board_PwmDisable();
  }
}

/** A step of the observer's clock, `span` ms of it, `now` the wall's: the load, a sample when
    one is due, the run in slices. */
static void poll_step(uint32_t now, uint32_t span)
{
  board_thermal_s.millis += span;

  thermal_load_t load;

  (void)memset(&load, 0, sizeof(load));
  load.link_amps = -1.0f;               /* < 0: estimate it from the phases */

  load_now(&load);
  board_thermal_s.speed_rpm = load.speed_rpm;

  thermal_sense_t seen;
  const bool afe = Board_AfeOn();

  if (afe && !board_thermal_s.afe_was)
  {
    board_thermal_s.afe_up_ms = now;
  }
  board_thermal_s.afe_was = afe;
  sense_sample(now, board_thermal_s.millis, &seen);

  /* Keep whatever answered. */
  if (isfinite(seen.ntc_c) || isfinite(seen.afe_c) || isfinite(seen.mcu_c))
  {
    board_thermal_s.last_seen = seen;
    board_thermal_s.seen_ms = board_thermal_s.millis;
    board_thermal_s.seen = true;
  }
  if (isfinite(seen.ntc_c) != 0)
  {
    Board_DriveSetPcbTemp(seen.ntc_c);
  }
  Board_DriveSetLegPath(thermal_leg_path(&board_thermal_s.run.base));

  /* In slices, the envelope on every one and the STO chain's pump fed between them. */
  const uint32_t most = THERMAL_CATCHUP_MS * board_thermal_s.haste;
  uint32_t left = (span > most) ? most : span;

  while (left > 0U)
  {
    const uint32_t slice = (left > THERMAL_STEP_MS) ? THERMAL_STEP_MS : left;

    left -= slice;
    run_slice(&load, &seen, slice);
    /* A sample is folded in once, on the first slice. */
    seen.mcu_c = NAN;
    seen.afe_c = NAN;
    seen.ntc_c = NAN;
    board_thermal_s.steps++;
    Board_StoKeepalive();
  }

  /* After every poll: the ceilings re-trimmed once the margin has moved a step. */
  thermal_run_follow(&board_thermal_s.run, board_thermal_s.millis);
}

void Board_ThermalPoll(void)
{
  const uint32_t now = HAL_GetTick();
  const uint32_t since = now - board_thermal_s.last_ms;      /* unsigned: the wrap is free */

  /* A step of the observer's clock, not the wall's: the envelope acts as often on a hasted
     world as on a bench, or the clamp lags a leg's constant (FINDINGS). */
  if (board_thermal_s.ready && ((since * board_thermal_s.haste) >= THERMAL_STEP_MS))
  {
    board_thermal_s.last_ms = now;
    /* The observer's clock: the wall's, or a world's hasted (op 13). */
    poll_step(now, since * board_thermal_s.haste);
  }
}

bool Board_ThermalState(board_thermal_t *out)
{
  bool ready = false;

  if ((out != NULL) && board_thermal_s.ready)
  {
    out->ntc_measured = isfinite(board_thermal_s.last_seen.ntc_c);
    out->ntc_centidegc = out->ntc_measured
                         ? sat_i32(board_thermal_s.last_seen.ntc_c * CENTI_PER_UNIT) : 0;
    out->afe_measured = isfinite(board_thermal_s.last_seen.afe_c);
    out->afe_centidegc = out->afe_measured
                         ? sat_i32(board_thermal_s.last_seen.afe_c * CENTI_PER_UNIT) : 0;
    out->mcu_measured = isfinite(board_thermal_s.last_seen.mcu_c);
    out->mcu_centidegc = out->mcu_measured
                         ? sat_i32(board_thermal_s.last_seen.mcu_c * CENTI_PER_UNIT) : 0;
    /* A flag, not `seen_ms != 0`: the clock reads 0 at init and at its wrap. */
    out->seen_ms_ago = board_thermal_s.seen
                       ? (board_thermal_s.millis - board_thermal_s.seen_ms) : 0U;

    const thermal_t *th = &board_thermal_s.run.th;

    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      out->node_centidegc[i] = sat_i32(th->t[i] * CENTI_PER_UNIT);
    }
    out->ambient_centidegc = sat_i32(th->ambient * CENTI_PER_UNIT);
    out->expected_ntc_centidegc = sat_i32(thermal_expected_ntc(th) * CENTI_PER_UNIT);
    out->seconds = board_thermal_s.millis / MS_PER_S;
    out->steps = board_thermal_s.steps;
    out->settled = th->settled;
    for (int leg = 0; leg < 3; leg++)
    {
      const int   node = THERMAL_DRIVER_AT(leg);
      const float over = thermal_junction(th, &board_thermal_s.run.power, (thermal_node_t)node)
                         - th->t[node];

      out->junction_over_centi[leg] = sat_i32(over * CENTI_PER_UNIT);
    }
    out->speed_rpm = sat_i32(board_thermal_s.speed_rpm);
    ready = true;
  }
  return ready;
}

bool Board_ThermalBudget(board_budget_t *out)
{
  bool ready = false;

  if ((out != NULL) && board_thermal_s.ready)
  {
    const thermal_budget_t *budget = &board_thermal_s.run.budget;

    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      out->used[i] = budget->used[i];
    }
    out->worst = budget->worst;
    out->worst_node = budget->worst_node;
    out->millis_to_limit = budget->millis_to_limit;
    out->throttling = budget->throttling;
    out->tripped = budget->tripped;
    /* What is applied, the recovery slew in it: the raw factor flickers where the clamp
       does not. */
    out->derate = Board_DriveDerating();
    for (uint8_t i = 0U; i < (uint8_t)BOARD_THERMAL_NODES; i++)
    {
      out->soak_j[i] = budget->soak_j[i];
    }
    /* The effective duty, off the compares: what the clamp and the derate left. */
    {
      const uint32_t period = Board_PwmPeriod();

      for (uint8_t i = 0U; i < BOARD_PWM_PHASES; i++)
      {
        out->duty[i] = (period > 0U)
          ? ((float)Board_PwmGetDuty(i) / (float)period) : 0.0f;
      }
    }
    out->trips = board_thermal_s.run.trips;
    /* MINOR 12's winding fields, from the winding node. */
    out->winding_c = board_thermal_s.run.th.t[THERMAL_WINDING];
    out->winding_used = budget->used[THERMAL_WINDING];
    out->winding_derate = board_thermal_s.run.winding_derate;
    out->hold_amps = board_thermal_s.run.hold_amps;
    ready = true;
  }
  return ready;
}

bool Board_ThermalSetSample(uint32_t every_ms, uint32_t settle_ms)
{
  const bool set = board_thermal_s.ready;

  if (set && (every_ms == 0U) && board_thermal_s.holding)
  {
    (void)Board_PowerRelease(BOARD_RAIL_AFE, BOARD_USER_THERMAL);
    board_thermal_s.holding = false;
  }
  if (set)
  {
    board_thermal_s.every_ms = every_ms;
    board_thermal_s.settle_ms = settle_ms;
  }
  return set;
}

void Board_ThermalSampling(uint32_t *every_ms, uint32_t *settle_ms)
{
  *every_ms = board_thermal_s.every_ms;
  *settle_ms = board_thermal_s.settle_ms;
}

bool Board_ThermalWep(uint32_t ms)
{
  const bool set = board_thermal_s.ready && (ms <= THERMAL_WEP_MAX_MS);

  if (set)
  {
    board_thermal_s.wep_until = HAL_GetTick() + ms;
    wep_to(ms > 0U);
  }
  if (set && board_thermal_s.wep)
  {
    Board_DriveDerate(1.0f);
  }
  return set;
}

bool Board_ThermalAirspeed(uint32_t mm_s)
{
  bool set = false;

  if (board_thermal_s.ready && (mm_s <= THERMAL_AIRSPEED_MAX_MM_S))
  {
    board_thermal_s.airspeed = (float)mm_s / MILLI_PER_UNIT;
    board_thermal_s.airspeed_until = HAL_GetTick() + THERMAL_AIRSPEED_HOLD_MS;
    board_thermal_s.airspeed_active = (mm_s != 0U);
    set = true;
  }
  return set;
}

bool Board_ThermalSetClock(uint32_t haste)
{
  bool set = false;

  if (board_thermal_s.ready && (haste != 0U) && (haste <= THERMAL_HASTE_MAX))
  {
    board_thermal_s.haste = haste;
    set = true;
  }
  return set;
}
