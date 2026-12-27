/** ctrl_loop.c - A board's loop on its drive: ctrl's runner ticked in the drive's sample. */
#include "ctrl_loop.h"

#include <math.h>
#include <stddef.h>

#define DIVIDER_MAX 65535.0f

/** The slots in pass order. */
static ctrl_part_t *slot_part(ctrl_loop_t *l, uint8_t slot)
{
  ctrl_part_t *const parts[CTRL_LOOP_SLOTS] = {
    &l->r.f.prefilter, &l->r.f.measure, &l->r.f.estimator, &l->r.f.regulator,
  };

  return parts[slot];
}

bool ctrl_loop_due(ctrl_loop_t *l)
{
  bool due = false;

  if (l->running)
  {
    const uint16_t count = (uint16_t)(l->count + 1U);

    due = (count >= l->divider);
    l->count = due ? 0U : count;
  }
  return due;
}

void ctrl_loop_step(ctrl_loop_t *l, drive_t *d, float angle_deg)
{
  const float x = (l->measured == CTRL_LOOP_OMEGA) ? d->omega_hat
                  : ((l->measured == CTRL_LOOP_IQ) ? d->iq : angle_deg);

  if (isnan(x) == 0)
  {
    const bool amps = l->command == CTRL_LOOP_IQ_REF;
    /* A current asked is carried as far as the drive's clamp, its derate in it, and its
       link's volts. */
    const float raw_u = ctrl_runner_step(&l->r, l->dt, x,
                                         amps ? fminf(d->p.i_max, drive_room(d)) : INFINITY);
    const float u = isfinite(raw_u) ? raw_u : 0.0f;

    if (amps)
    {
      d->sp.iq_ref = u;
    }
    else
    {
      /* Written to the setpoint alone the held frame stood where the mode began. */
      drive_set_theta_setpoint(d, u);
    }
  }
  else
  {
    l->blind++;
    if (l->command == CTRL_LOOP_IQ_REF)
    {
      /* No reading, no torque: the current last asked was closed on a shaft the loop no longer sees, and stood
         it would run the shaft away; the drive takes a zero as it takes a current asked that is not a number.
         A theta's frame stands: the drive's own loop holds the rotor on it. */
      d->sp.iq_ref = 0.0f;
    }
  }
}

void ctrl_loop_state(const ctrl_loop_t *l, ctrl_loop_state_t *out)
{
  out->running = l->running;
  out->playing = l->running && l->r.playing;
  out->measured = l->measured;
  out->command = l->command;
  out->hz = (l->dt > 0.0f) ? (uint16_t)lrintf(1.0f / l->dt) : 0U;
  out->free = ctrl_rows_free(&l->r);
  out->rows = (uint16_t)(CTRL_ROWS - 1U - out->free);
  out->queued_s = ctrl_rows_seconds(&l->r);
  out->played = l->r.played;
  out->idle = l->r.idle;
  out->blind = l->blind;
  out->setpoint = l->r.setpoint;
  out->ref = l->r.f.ref;
  out->value = l->r.f.value;
  out->estimate = l->r.f.estimate;
  out->out = l->r.f.command;
}

const char *ctrl_loop_slot(ctrl_loop_t *l, uint8_t slot, uint8_t kind, const float *params,
                           uint8_t n)
{
  const char *why = NULL;

  if (l->running)
  {
    why = "the loop is running - op 5 off first";
  }
  else if (slot >= CTRL_LOOP_SLOTS)
  {
    why = "slot is 0 prefilter, 1 measure, 2 estimator, 3 regulator";
  }
  else if (kind >= (uint8_t)CTRL_KINDS)
  {
    why = "no such kind - 0 none, 1 Gain, 2 Slew, 3 Wrap, 4 LowPass, 5 SpeedKalman, "
          "6 PI, 7 AngleHold, 8 Direct, 9 SpeedPI";
  }
  else if (n != ctrl_kind_params[kind])
  {
    why = "that kind takes another number of parameters (machine.rig.parts PARAMS)";
  }
  else
  {
    (void)ctrl_part_set(slot_part(l, slot), kind, params);
  }
  return why;
}

const char *ctrl_loop_wire(ctrl_loop_t *l, float ts, uint8_t measured, uint8_t command,
                           uint16_t hz)
{
  const char *why = NULL;

  if (l->running)
  {
    why = "the loop is running - op 5 off first";
  }
  else if (measured >= CTRL_LOOP_MEASURES)
  {
    why = "measured is 0 angle deg, 1 omega_hat rad/s, 2 iq A";
  }
  else if (command >= CTRL_LOOP_COMMANDS)
  {
    why = "command is 0 theta rad, 1 iq_ref A";
  }
  else if ((hz == 0U) || !(ts > 0.0f))
  {
    why = "hz is 1 up to the PWM rate, and the drive needs its period first";
  }
  else
  {
    const float periods = 1.0f / (ts * (float)hz);

    if (periods < 0.5f)
    {
      why = "hz is past the PWM rate";
    }
    else
    {
      l->divider = (uint16_t)lrintf(fminf(fmaxf(periods, 1.0f), DIVIDER_MAX));
      l->dt = (float)l->divider * ts;
      l->measured = measured;
      l->command = command;
      l->wired = true;
    }
  }
  return why;
}

const char *ctrl_loop_rows(ctrl_loop_t *l, const uint16_t *ms, const float *setpoint, uint8_t n)
{
  const char *why = NULL;

  if (n > ctrl_rows_free(&l->r))
  {
    why = "more rows than the ring has room for - op 0 says how many";
  }
  else
  {
    for (uint8_t i = 0U; i < n; i++)
    {
      (void)ctrl_rows_push(&l->r, ms[i], setpoint[i]);
    }
  }
  return why;
}

const char *ctrl_loop_run(ctrl_loop_t *l, drive_t *d, bool on)
{
  const char *why = NULL;

  if (!on)
  {
    if (l->running && (l->command == CTRL_LOOP_IQ_REF))
    {
      /* The current it asked goes with it, as a blind loop's does: stood, it would run the shaft away with no loop
         closed on it. A theta's frame stands. */
      d->sp.iq_ref = 0.0f;
    }
    l->running = false;
  }
  else if (!l->wired)
  {
    why = "nothing wired - op 2 first";
  }
  else if (l->r.f.regulator.kind == (uint8_t)CTRL_NONE)
  {
    why = "no regulator in slot 3 - op 1 first";
  }
  else
  {
    ctrl_feedback_reset(&l->r.f);
    l->count = 0U;
    l->running = true;
  }
  return why;
}
