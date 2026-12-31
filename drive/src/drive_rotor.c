/** drive_rotor.c - The rotor's angle and speed, by the injected wave's answer and the back-EMF. */
#include "drive_internal.h"

#include <math.h>

/* The injection's cycles before one is taken: the first stands on the wave's start. */
#define INJ_WARM_CYCLES 2U

/** The back-EMF's speed filter, s: thirty of the current loop's 64 us, so a torque step's
    L di/dt, which the magnitude does not subtract, passes as a thirtieth of itself. */
#define BEMF_TAU_S 0.002f

static void window_innovation(drive_window_t *w, float e)
{
  /* The lagged products of the innovation, for the whiteness test the host
     runs: a residual that still correlates with itself carries a model
     error, and rho_j = lag[j] / lag[0] is what says so. */
  w->e_ring[w->e_head] = e;
  for (uint8_t j = 0U; j <= DRIVE_LAGS; j++)
  {
    const uint8_t back = (uint8_t)((w->e_head + (DRIVE_LAGS + 1U) - j)
                                   % (DRIVE_LAGS + 1U));

    w->lag[j] += (double)e * (double)w->e_ring[back];
  }
  w->e_head = (uint8_t)((w->e_head + 1U) % (DRIVE_LAGS + 1U));
  acc_add(&w->acc[DRIVE_ACC_EPS], e);
}

/** A cycle of the injection whole: its means, and whether it is one to take. */
static bool cycle_taken(drive_t *d, uint32_t cycle)
{
  const float per = 1.0f / (float)cycle;

  d->demod_q = d->acc_q * per;
  d->demod_d = d->acc_d * per;
  d->acc_q = 0.0f;
  d->acc_d = 0.0f;
  d->cyc_count = 0U;
  d->inj_warm = (uint8_t)(d->inj_warm + ((d->inj_warm < INJ_WARM_CYCLES) ? 1U : 0U));
  d->inj_valid = (d->inj_warm >= INJ_WARM_CYCLES);
  if (d->inj_valid)
  {
    d->ih = fabsf(d->demod_d);
    d->eps_amps = d->demod_q;
    acc_add(&d->win.acc[DRIVE_ACC_IH], d->ih);
  }
  return d->inj_valid;
}

/** The demodulator. */
bool drive_demodulated(drive_t *d, float alpha, float beta, uint16_t n)
{
  const uint32_t at = (d->periods - PIPELINE) & 3U;
  const float s = d->sign_hist[at];

  /* Every difference counts and the cycles abut: 2n consecutive differences
     see n of each sign whatever the alignment, which is what cancels the
     fundamental. Each is taken stationary and read along the axis its step was
     injected on: a difference of currents each rotated into its own frame read
     the frame's turn under the fundamental as angle - at the demo's handover 12 A
     of d current fed 4.4 of each correction back, the estimate a pole off.
     */
  if (d->have_prev)
  {
    const float da = alpha - d->alpha_prev;
    const float db = beta - d->beta_prev;
    const float c = d->cos_hist[at];
    const float sn = d->sin_hist[at];

    d->acc_d += s * ((da * c) + (db * sn));
    d->acc_q += s * ((db * c) - (da * sn));
    d->cyc_count++;
  }
  d->alpha_prev = alpha;
  d->beta_prev = beta;
  d->have_prev = true;

  const uint32_t cycle = 2U * (uint32_t)n;

  return (d->cyc_count >= (uint16_t)cycle) && cycle_taken(d, cycle);
}

/** The back-EMF's angle error in the loop's frame `c`, `s` - NAN, not the loop's: the rotor observer's own -, 0 where the
    voltage left is none to read. What the current's flux takes goes by how fast the frame turns, its pulls with it: by omega_hat
    alone a pull came back as an error l1 Lq iq / (T lambda omega) as large, and over 1 the rotor was lost. */
static float bemf_angle(const drive_t *d, float alpha, float beta, float c, float s)
{
  float cf = c;
  float sf = s;
  float idh;
  float iqh;
  float vdh;
  float vqh;

  if (c != c)
  {
    drive_sincos(d->theta_hat, &sf, &cf);
  }
  drive_park_cs(alpha, beta, cf, sf, &idh, &iqh);
  drive_park_cs(d->va_out, d->vb_out, cf, sf, &vdh, &vqh);

  const float turns = d->omega_hat + d->omega_pulled;
  const float ed = vdh - (d->p.r * idh) + (turns * d->p.lq * iqh);
  const float eq = vqh - (d->p.r * iqh) - (turns * d->p.ld * idh);
  const float sg = (d->omega_hat >= 0.0f) ? 1.0f : -1.0f;
  const bool none = (fabsf(ed) + fabsf(eq)) < DRIVE_BEMF_EPS_V;

  return none ? 0.0f : drive_atan2(-ed * sg, eq * sg);
}

/** The back-EMF's angle error in the rotor observer's frame, or 0 below
    w_lo. */
static float bemf_error(const drive_t *d, float alpha, float beta, float w,
                        float c, float s)
{
  return (w <= 0.0f) ? 0.0f : bemf_angle(d, alpha, beta, c, s);
}

/** |back-EMF| in the loop's frame turning at `w_frame`, V: the fundamental the loop drove
    less what R and the frame's turn take of its current, the injection's ripple averaged out
    of both - through R the raw ripple read 10 rad/s at rest at 2 V. */
static float bemf_magnitude(const drive_t *d, float w_frame)
{
  const float ed = d->vd - (d->p.r * d->id) + (w_frame * d->p.lq * d->iq);
  const float eq = d->vq - (d->p.r * d->iq) - (w_frame * d->p.ld * d->id);

  return sqrtf((ed * ed) + (eq * eq));
}

/** The angle's error this period in `e`, and the share of the loop's gain it is taken with in `g`: false where nothing
    reads the angle - off, pulsing, between two cycles of the injection, or below the back-EMF's speed. */
static bool angle_read(const drive_t *d, bool injecting, bool cycle_done, float w, float *e, float *g)
{
  const float e_b = d->e_bemf;
  bool read;

  if ((d->mode == DRIVE_SENSORLESS) && injecting)
  {
    read = cycle_done && (d->p.eps_gain != 0.0f);
    *e = read ? (((1.0f - w) * (d->eps_amps / d->p.eps_gain)) + (w * e_b)) : 0.0f;
    *g = 1.0f;
  }
  else
  {
    /* Past injection, or command frame past back-EMF speed: PLL damping scales by w
       across [w_lo, w_hi] so crossing w_lo never slams full gain onto a drifted angle. */
    read = (w > 0.0f) && (d->mode != DRIVE_OFF) && (d->mode != DRIVE_POLARITY);
    *e = e_b;
    *g = w;
  }
  return read;
}

/** How much of a step the current loop closes in a period: its bandwidth, kp / Lq, by the period. */
static float loop_closes(const drive_t *d)
{
  return (d->p.lq > 0.0f) ? clampf((d->p.kp * d->ts) / d->p.lq, 0.0f, 1.0f) : 1.0f;
}

/** The rotor's angle and speed pulled by the error `raw` with `g` of the gain, the speed within what the link drives. */
static void rotor_pulled(drive_t *d, float raw, float g)
{
  const float e = raw - (TWO_PI_F * floorf((raw + PI_F) * INV_TWO_PI_F));   /* to (-pi, pi] */

  d->theta_hat += g * d->p.l1 * e;
  d->omega_hat += (g * g) * d->p.l2 * e;
  if ((d->p.lambda > 0.0f) && (d->vdc > 0.0f))
  {
    const float w_cap = 2.0f * (d->p.v_frac * d->vdc * INV_SQRT3_F) / d->p.lambda;

    d->omega_hat = clampf(d->omega_hat, -w_cap, w_cap);
  }
  d->eps = e;
  window_innovation(&d->win, e);
}

void drive_rotor_observed(drive_t *d, float alpha, float beta, bool injecting,
                          bool cycle_done, float w, float c, float s)
{
  const bool cmd_frame = (d->mode == DRIVE_HOLD) || (d->mode == DRIVE_VOLT);
  float e;
  float g;

  d->e_bemf = bemf_error(d, alpha, beta, w, c, s);
  if (d->p.lambda > 0.0f)
  {
    const float mag = bemf_magnitude(d, cmd_frame ? d->omega_cmd : d->omega_hat);

    d->bemf_speed += ((mag / d->p.lambda) - d->bemf_speed) * (d->ts / BEMF_TAU_S);
  }

  const bool read = angle_read(d, injecting, cycle_done, w, &e, &g);

  const float was = d->theta_hat;

  if (read)
  {
    rotor_pulled(d, e, g);
  }
  d->omega_pulled += (((d->theta_hat - was) / d->ts) - d->omega_pulled) * loop_closes(d);
  if (read || !cmd_frame)
  {
    d->theta_hat = drive_wrap(d->theta_hat + (d->omega_hat * d->ts));
  }
  else
  {
    /* Command frame below back-EMF speed: hold rotor in commanded frame. */
    d->theta_hat = d->theta_cmd;
    d->omega_hat = d->omega_cmd;
  }
}
