/** drive_internal.h - What the controller's files share: bounds, sums, the rotor's speed. */
#ifndef DRIVE_INTERNAL_H
#define DRIVE_INTERNAL_H

#include "drive.h"
#include "board_units.h"

#include <math.h>

/** Periods from the step that asks for a duty to the sample that shows it. */
#define PIPELINE 2U

static inline float clampf(float x, float lo, float hi)
{
  return fminf(fmaxf(x, lo), hi);
}

static inline void acc_add(drive_acc_t *a, float x)
{
  a->n++;
  a->sum += (double)x;
  a->sumsq += (double)x * (double)x;
}

/** How much of the angle error comes from the back-EMF, 0..1 by speed. */
static inline float bemf_weight(const drive_t *d, float speed)
{
  const float w = fabsf(speed);
  float g;

  if (!(d->p.w_hi <= d->p.w_lo))
  {
    g = clampf((w - d->p.w_lo) / (d->p.w_hi - d->p.w_lo), 0.0f, 1.0f);
  }
  else
  {
    g = (w > d->p.w_lo) ? 1.0f : 0.0f;
  }
  return g;
}

/** The rotor's speed as its back-EMF says it, the estimate's where lambda is unknown. Weighed
    by the estimate's own speed, noise at rest past w_hi handed over to a back-EMF of nothing,
    which read back the drive's feed-forward and held the estimate there. */
static inline float rotor_speed(const drive_t *d)
{
  return (d->p.lambda > 0.0f) ? d->bemf_speed : d->omega_hat;
}

/** The loop as no period had run: its integrators, its injection and its rings emptied. */
void drive_loop_reset(drive_t *d);

/** The demodulator: the current's step a period along the injected axis and across it. Whether a cycle of them is whole
    and one to take. */
bool drive_demodulated(drive_t *d, float alpha, float beta, uint16_t n);

/** The rotor's angle and speed a period on, pulled by what tells them now: the injection's cycle, the back-EMF by its
    weight `w`, or the frame commanded. */
void drive_rotor_observed(drive_t *d, float alpha, float beta, bool injecting,
                          bool cycle_done, float w, float c, float s);

#endif
