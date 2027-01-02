/** drive.c - One PWM period of the control law: currents read, the loop on them, duties asked. */
#include "drive_internal.h"

#include <math.h>
#include <string.h>

/* ---- the window ------------------------------------------------------- */

void drive_window_take(drive_t *d, drive_window_t *out)
{
  *out = d->win;
  (void)memset(&d->win, 0, sizeof(d->win));
}

/* ---- the moments ------------------------------------------------------ */

void drive_moments_arm(drive_t *d, uint32_t periods)
{
  (void)memset(&d->mom, 0, sizeof(d->mom));
  d->mom.want = periods;
}

void drive_moments_feed(drive_t *d, const int32_t *codes)
{
  drive_moments_t *m = &d->mom;

  if ((m->want != 0U) && (m->n < m->want))
  {
    for (uint8_t k = 0U; k < DRIVE_MOMENT_CHANNELS; k++)
    {
      const int32_t c = codes[k];
      const bool first = m->n == 0U;

      m->lo[k] = (first || (c < m->lo[k])) ? c : m->lo[k];
      m->hi[k] = (first || (c > m->hi[k])) ? c : m->hi[k];
      m->sum[k] += (int64_t)c;

      const int64_t sq = (int64_t)c * (int64_t)c;

      m->sumsq[k] += (uint64_t)sq;
    }
    m->n++;
  }
}

/* ---- one period ------------------------------------------------------- */

/** The feedback the loop acts on: the raw dq, or their mean over one
    injection cycle so the HF ripple does not reach the PI and come back out
    as an fs/2 voltage the demodulator would read as inductance. */
static void feedback(drive_t *d, float id_raw, float iq_raw, bool injecting,
                     uint16_t n, float *id, float *iq)
{
  d->fb_d[d->fb_head] = id_raw;
  d->fb_q[d->fb_head] = iq_raw;
  d->fb_head = (uint8_t)((d->fb_head + 1U) % DRIVE_FB_RING);
  if (d->fb_fill < DRIVE_FB_RING)
  {
    d->fb_fill++;
  }

  if (injecting)
  {
    const uint16_t span = (uint16_t)(2U * n);
    const uint16_t use = (d->fb_fill < span) ? d->fb_fill : span;
    float sd = 0.0f;
    float sq = 0.0f;

    for (uint16_t k = 0U; k < use; k++)
    {
      const uint8_t at = (uint8_t)((d->fb_head + DRIVE_FB_RING - 1U - k)
                                   % DRIVE_FB_RING);

      sd += d->fb_d[at];
      sq += d->fb_q[at];
    }
    *id = sd / (float)use;
    *iq = sq / (float)use;
  }
  else
  {
    *id = id_raw;
    *iq = iq_raw;
  }
}

/** The d current, A (<= 0), that holds the magnets' back-EMF on the circle where
    alone it would overrun it: the flux vmax / |w_e| is lambda + Ld id. A rotor past
    its link's speed - a pack sagged under it - was lost to its back-EMF, the
    bridge's diodes its only path, and tripped the board; under the link's speed
    the field is whole. */
static float field_weakened(const drive_t *d, float vmax, float w_e, float i_lim)
{
  const float w = fabsf(w_e);
  float id_fw = 0.0f;

  if (((w * d->p.lambda) > vmax) && (d->p.ld > 0.0f))
  {
    id_fw = fmaxf(((vmax / w) - d->p.lambda) / d->p.ld, -i_lim);
  }
  return id_fw;
}

/** The PI with decoupling, and the vector limit: the d axis whole, q what the
    circle leaves of it - the field's current stays its reference at the limit,
    the torque's gives way. An axis cut integrates only what pulls it back in.
    The field weakened only past the link's speed (field_weakened); the torque's
    current what the current circle leaves beside the field's. */
static void current_loop(drive_t *d, float id, float iq, float vmax,
                         float w_e, float *vd, float *vq)
{
  const float i_lim = fminf(d->p.i_max, d->th.i_max_dyn);
  const float id_in = isfinite(d->sp.id_ref) ? d->sp.id_ref : 0.0f;
  const float iq_in = isfinite(d->sp.iq_ref) ? d->sp.iq_ref : 0.0f;
  const float id_ref = clampf(id_in + field_weakened(d, vmax, w_e, i_lim), -i_lim, i_lim);
  const float iq_lim = (id_ref == 0.0f) ? i_lim : sqrtf(fmaxf(0.0f, (i_lim * i_lim) - (id_ref * id_ref)));
  const float iq_ref = clampf(iq_in, -iq_lim, iq_lim);
  const float ed = id_ref - id;
  const float eq = iq_ref - iq;
  const float vd_u = (d->p.kp * ed) + d->xd - (w_e * d->p.lq * iq);
  const float vq_u = (d->p.kp * eq) + d->xq + (w_e * d->p.ld * id)
                     + (w_e * d->p.lambda);
  const float vd_c = clampf(vd_u, -vmax, vmax);
  const float room = sqrtf(fmaxf(0.0f, (vmax * vmax) - (vd_c * vd_c)));
  const float vq_c = clampf(vq_u, -room, room);
  const bool d_cut = (vd_u > vmax) || (vd_u < -vmax);
  const bool q_cut = (vq_u > room) || (vq_u < -room);

  *vd = vd_c;
  *vq = vq_c;
  if (!d_cut || ((ed * vd_u) < 0.0f))
  {
    d->xd += d->p.ki * d->ts * ed;
  }
  if (!q_cut || ((eq * vq_u) < 0.0f))
  {
    d->xq += d->p.ki * d->ts * eq;
  }
}

/** Two pulses along theta_hat, +V then -V, a gap after each; then OFF. Their lengths are the mode's from its entry: read
    off the setpoints as it ran, a pulse told longer in the gap began over. */
static float polarity(drive_t *d, float id)
{
  const uint32_t p = d->pol_len;
  const uint32_t g = d->pol_gap;
  const uint32_t at = d->pol_step;
  float v = 0.0f;

  d->pol_step++;
  if (at < p)
  {
    v = d->sp.pol_volts;
    d->pol_pos = fmaxf(fabsf(id), d->pol_pos);
  }
  else if (at < (p + g))
  {
    v = 0.0f;
  }
  else if (at < ((2U * p) + g))
  {
    v = -d->sp.pol_volts;
    d->pol_neg = fmaxf(fabsf(id), d->pol_neg);
  }
  else if (at >= ((2U * p) + (2U * g)))
  {
    d->mode = DRIVE_OFF;
    drive_loop_reset(d);
  }
  else
  {
    /* The gap after the second pulse: nothing driven. */
  }
  return v;
}

static void command_frame(drive_t *d)
{
  if ((d->mode == DRIVE_HOLD) || (d->mode == DRIVE_VOLT))
  {
    const float step = d->sp.accel * d->ts;
    const float gap = d->sp.omega_target - d->omega_cmd;

    d->omega_cmd = (fabsf(gap) <= step) ? d->sp.omega_target
                                        : (d->omega_cmd + ((gap > 0.0f) ? step : -step));
    d->theta_cmd = drive_wrap(d->theta_cmd + (d->omega_cmd * d->ts));
  }
}

/* Whether a leg's current is past the trip, or no number. */
static bool over_trip(const drive_t *d, const float *i)
{
  bool within = true;

  for (uint8_t k = 0U; within && (k < DRIVE_PHASES); k++)
  {
    within = fabsf(i[k]) <= d->p.i_trip;
  }
  return !within;
}

/* The drive off on a fault. */
static void dropped(drive_t *d, drive_fault_t fault)
{
  d->fault = fault;
  d->mode = DRIVE_OFF;
  drive_loop_reset(d);
}

/* A current past the trip drops the stage, as the thermal ceiling does; a
   stage dropped under a running mode is a fault too. True: stop here. */
static bool tripped(drive_t *d, const float *i, bool stage_enabled)
{
  const bool trip = stage_enabled && over_trip(d, i);

  if (trip)
  {
    dropped(d, DRIVE_FAULT_OVERCURRENT);
  }
  else if (!stage_enabled && (d->mode != DRIVE_OFF))
  {
    dropped(d, DRIVE_FAULT_STAGE);
  }
  else
  {
    /* The stage up and within, or off with the drive: nothing to drop. */
  }
  return trip;
}

/* No injection this period: its demodulator starts over. */
static void injection_idle(drive_t *d)
{
  d->inj_valid = false;
  d->inj_warm = 0U;
  d->cyc_count = 0U;
  d->have_prev = false;
  d->acc_q = 0.0f;
  d->acc_d = 0.0f;
  d->ih = 0.0f;
}

/* The fundamental's dq voltage for the mode. Sensorless, the loop's speed is the estimate's
   back-EMF share `w`: at rest the injection's estimate steps each update, and fed forward as
   w lambda it moved the current the demodulator reads as angle - 2 306 rad/s from rest at a
   400 Hz PLL, native's -8 000 with 16 A. The PI carries the back-EMF below w_lo. */
static void fundamental(drive_t *d, float id, float iq, float id_raw, float vmax, float w,
                        float *vd, float *vq)
{
  switch (d->mode)
  {
    case DRIVE_VOLT:
      *vd = d->sp.vd;
      *vq = d->sp.vq;
      break;
    case DRIVE_HOLD:
      current_loop(d, id, iq, vmax, d->omega_cmd, vd, vq);
      break;
    case DRIVE_SENSORLESS:
      current_loop(d, id, iq, vmax, w * d->omega_hat, vd, vq);
      break;
    case DRIVE_POLARITY:
      *vd = polarity(d, id_raw);
      break;
    default:
      break;
  }
}

/** A period of the injected square wave onto the stationary voltage, its sign turned each `n` and its axis - the frame's,
    or a phase ahead of it - kept with it at `at`. */
static void wave_added(drive_t *d, uint32_t at, float amp, uint16_t n, float th,
                       float c, float s, float *va, float *vb)
{
  float cf = c;
  float sf = s;

  if (d->inj_count == 0U)
  {
    d->inj_sign = -d->inj_sign;
    d->inj_count = n;
  }
  d->inj_count--;
  if (d->p.inj_phase != 0.0f)
  {
    drive_sincos(th + d->p.inj_phase, &sf, &cf);
  }
  d->sign_hist[at] = d->inj_sign;
  d->cos_hist[at] = cf;
  d->sin_hist[at] = sf;
  *va += amp * d->inj_sign * cf;
  *vb += amp * d->inj_sign * sf;
}

/* The injection's square wave onto the stationary voltage, its sign and axis kept. */
static void inject(drive_t *d, bool injecting, float amp, uint16_t n, float th,
                   float c, float s, float *va, float *vb)
{
  const uint32_t at = d->periods & 3U;

  if (injecting)
  {
    wave_added(d, at, amp, n, th, c, s, va, vb);
  }
  else
  {
    d->sign_hist[at] = 0.0f;
  }
}

/* One period into the statistics window. */
static void window_add(drive_t *d, float id, float iq, float vd, float vq,
                       float vdc, float peak)
{
  acc_add(&d->win.acc[DRIVE_ACC_ID], id);
  acc_add(&d->win.acc[DRIVE_ACC_IQ], iq);
  acc_add(&d->win.acc[DRIVE_ACC_VD], vd);
  acc_add(&d->win.acc[DRIVE_ACC_VQ], vq);
  acc_add(&d->win.acc[DRIVE_ACC_VDC], vdc);
  d->win.n++;
  d->win.i_peak = fmaxf(peak, d->win.i_peak);
}

/* A step moves the estimate a fraction of a turn: a gap past half of one is its wrap. */
static void count_turns(drive_t *d, float was)
{
  if ((d->theta_hat - was) < -PI_F)
  {
    d->turns += 1U;
  }
  else if ((d->theta_hat - was) > PI_F)
  {
    d->turns -= 1U;
  }
  else
  {
    /* Within half a turn of the last: no wrap crossed. */
  }
}

/* The inverter's error on the fundamental, cancelled before it happens where a dead-time table
   is set: the raw sample carries an fs/2 injection ripple whose sign turns every period. */
static void dead_time(const drive_t *d, float id, float iq, float c, float s, float *va,
                      float *vb)
{
  if (d->p.dt_step > 0.0f)
  {
    float ia_f;
    float ib_f;
    float i_f[DRIVE_PHASES];
    float comp[DRIVE_PHASES];
    float ca;
    float cb;

    drive_inv_park_cs(id, iq, c, s, &ia_f, &ib_f);
    i_f[0] = ia_f;
    i_f[1] = (-0.5f * ia_f) + (HALF_SQRT3_F * ib_f);
    i_f[2] = (-0.5f * ia_f) - (HALF_SQRT3_F * ib_f);
    for (uint8_t k = 0U; k < DRIVE_PHASES; k++)
    {
      comp[k] = drive_dt_volts(&d->p, i_f[k]);
    }
    drive_clarke(comp, &ca, &cb);
    *va += ca;
    *vb += cb;
  }
}

typedef struct
{
  float    alpha;
  float    beta;
  float    id_raw;
  float    iq_raw;
  float    id;
  float    iq;
  float    w;
  float    amp;
  uint16_t n;
  bool     cmd_frame;
  bool     injecting;
} drive_step_ctx_t;

static inline void step_sense(drive_t *d, const float *i, float vdc, drive_step_ctx_t *ctx)
{
  ctx->cmd_frame = (d->mode == DRIVE_HOLD) || (d->mode == DRIVE_VOLT);
  (void)drive_thermal_step(d, i, vdc, ctx->cmd_frame ? d->omega_cmd : d->omega_hat);
  drive_clarke(i, &ctx->alpha, &ctx->beta);

  const float th = ctx->cmd_frame ? d->theta_cmd : d->theta_hat;
  uint16_t    n = d->p.inj_periods;
  float       c;
  float       s;

  ctx->w = bemf_weight(d, ctx->cmd_frame ? d->omega_cmd : rotor_speed(d));
  n = (n == 0U) ? 1U : ((n > (DRIVE_FB_RING / 2U)) ? (DRIVE_FB_RING / 2U) : n);
  ctx->n = n;
  ctx->amp = d->p.inj_volts * (1.0f - ctx->w);
  ctx->injecting = (ctx->amp > 0.0f) && (d->mode != DRIVE_OFF) && (d->mode != DRIVE_POLARITY);
  drive_sincos(th, &s, &c);
  drive_park_cs(ctx->alpha, ctx->beta, c, s, &ctx->id_raw, &ctx->iq_raw);

  const bool cycle_done = ctx->injecting ? drive_demodulated(d, ctx->alpha, ctx->beta, n) : false;

  if (!ctx->injecting)
  {
    injection_idle(d);
  }
  feedback(d, ctx->id_raw, ctx->iq_raw, ctx->injecting, n, &ctx->id, &ctx->iq);
  d->id = ctx->id;
  d->iq = ctx->iq;

  const float was = d->theta_hat;

  drive_rotor_observed(d, ctx->alpha, ctx->beta, ctx->injecting, cycle_done, ctx->w,
                       ctx->cmd_frame ? NAN : c, ctx->cmd_frame ? NAN : s);
  count_turns(d, was);
  command_frame(d);
}

static inline void step_drive_out(drive_t *d, const drive_step_ctx_t *ctx, float vdc,
                                  bool stage_enabled, drive_out_t *out)
{
  const float th_out = ctx->cmd_frame ? d->theta_cmd : d->theta_hat;
  const float v_mod = fmaxf(d->th.v_mod_scale, 1.0f);
  const float vmax = clampf((d->p.v_frac * v_mod * vdc * INV_SQRT3_F) - ctx->amp,
                            0.0f, DRIVE_VMAX_CAP_V);
  float       c;
  float       s;
  float       vd = 0.0f;
  float       vq = 0.0f;
  float       va;
  float       vb;

  drive_sincos(th_out, &s, &c);
  fundamental(d, ctx->id, ctx->iq, ctx->id_raw, vmax, ctx->w, &vd, &vq);
  drive_inv_park_cs(vd, vq, c, s, &va, &vb);
  if (d->th.gamma_wep > 0.0f)
  {
    const float hex_scale = drive_hex_clamp(&va, &vb, vdc, d->p.v_frac);

    vd *= hex_scale;
    vq *= hex_scale;
  }
  d->vd = vd;
  d->vq = vq;
  d->va_out = va;
  d->vb_out = vb;
  drive_observer_step(&d->obs, &d->p, va, vb, ctx->alpha, ctx->beta, d->ts);
  dead_time(d, ctx->id, ctx->iq, c, s, &va, &vb);
  inject(d, ctx->injecting, ctx->amp, ctx->n, th_out, c, s, &va, &vb);
  if (stage_enabled && (d->mode != DRIVE_OFF))
  {
    (void)drive_svm(va, vb, vdc, out->duty);
    out->driven = true;
  }
  else
  {
    d->va_out = 0.0f;
    d->vb_out = 0.0f;
  }
  window_add(d, ctx->id, ctx->iq, vd, vq, vdc,
             sqrtf((ctx->id_raw * ctx->id_raw) + (ctx->iq_raw * ctx->iq_raw)));
}

bool drive_step(drive_t *d, const drive_sample_t *in, bool stage_enabled,
                drive_out_t *out)
{
  float i[DRIVE_PHASES] = {0.0f, 0.0f, 0.0f};
  bool  trip;

  d->periods++;
  d->vdc = in->vdc;
  for (uint8_t k = 0U; k < DRIVE_PHASES; k++)
  {
    i[k] = in->i[k] * d->p.sign;
    out->duty[k] = 0.0f;
  }
  out->driven = false;
  trip = tripped(d, i, stage_enabled);
  if (!trip)
  {
    drive_step_ctx_t ctx;

    step_sense(d, i, in->vdc, &ctx);
    step_drive_out(d, &ctx, in->vdc, stage_enabled, out);
  }
  return trip;
}
