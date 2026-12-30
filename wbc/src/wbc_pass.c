/** wbc_pass.c - a pass of the robot's world on the host, its arrays laid once (wbc.h): the robot's drives told as
    machine.law.drives tells them, its world's torques and their meters as
    machine.world.physics steps them, its IMU, encoders, soles and skin as machine.senses.edge
    reads them, its drives' heat as machine.body.heat keeps it - numpy's arithmetic operation
    for operation, its clip and its pairwise sum, so a pass is the same bit for bit. Portable C11. */
#include "wbc_pass.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"
#include "board_joint_law.h"
#include "board_units.h"

#include <stdbool.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/* A pass's rows hold a value a joint at most, its pos and neg the counts its loop keeps: one row of
   numpy's pairwise sum each (npblock). */
_Static_assert(WBC_PASS_MAX <= NP_BLOCK, "a pass's rows sum as one of numpy's");

/** Clear `sb` and evaluate the knees' passive extension and stride-stop spring torques. */
static void drives_knee_spring(wbc_drives_t *p, double ys, double stood0, double stood1, int in_hop)
{
  const int        n = p->n;
  const double     under = (in_hop != 0) ? 0.0 : p->knee_under;
  const double     pull = (in_hop != 0) ? 0.0 : p->knee_pull;
  const double     stood[2] = {stood0, stood1};
  double *restrict sb = p->sb;

  for (int i = 0; i < n; i++)
  {
    sb[i] = 0.0;
  }
  /* the robot's knees' spring: back from straight, and against folding back past straight (engaged ahead where
     a standing knee's stopping point crosses `under` over a held stride) */
  for (int k = 0; k < 2; k++)
  {
    const int    j = p->knee[k];
    const double qk = p->y[p->q_at + p->joints[j]];
    const double qvk = p->y[p->qd_at + p->joints[j]];
    const double qk_stop = qk + ((stood[k] * p->stop_reach) * npmin(0.0, qvk));
    const double ramp = (p->stop_width > 0.0)
                          ? npmax((p->knee_ramp - qk) / p->knee_ramp_span, (under - qk_stop) / p->stop_width)
                          : ((p->knee_ramp - qk) / p->knee_ramp_span);
    const double raw_sb = ((p->knee_nm * npclip(1.0 - (qk / p->knee_soft), 0.0, p->knee_soft_max))
                           + (p->knee_stop_k * npmax(0.0, under - qk)))
                          - ((pull * npclip(ramp, 0.0, p->knee_ramp_max)) * npmin(0.0, qvk));

    p->sb[j] = npclip(raw_sb * ys, -p->clamp_j[j], p->clamp_j[j]);
  }
}

/** Whether a joint at a stop (`at_lo`, `at_hi`) is asked further into it by acceleration `qa`. */
static bool pressed(int at_lo, int at_hi, double qa)
{
  return ((at_lo != 0) && (qa < 0.0)) || ((at_hi != 0) && (qa > 0.0));
}

/** Update extended-state observer and overload hold timer for joint `i`. */
static void drives_eso(wbc_drives_t *p, int i, double dt, double wo, double wo3, double ys, double bleed, int in_hop,
                       double qm, double qpos, double qa)
{
  const int    n = p->n;
  const double c3 = 3.0 * wo;
  const double c33 = (3.0 * wo) * wo;
  const double sw = (p->sea != NULL) ? p->sea[i] : 0.0;
  const double q_obs = (sw > 0.0) ? qpos : qm;
  const double wi = (sw > 0.0) ? (wo * sw) : wo;
  const double c3i = (sw > 0.0) ? (3.0 * wi) : c3;
  const double c33i = (sw > 0.0) ? ((3.0 * wi) * wi) : c33;
  const double wo3i = (sw > 0.0) ? ((wi * wi) * wi) : wo3;
  const int    at_lo = ((sw > 0.0) && (qpos <= p->q_lo[i])) ? 1 : 0;
  const int    at_hi = ((sw > 0.0) && (qpos >= p->q_hi[i])) ? 1 : 0;
  const double qa_eso = pressed(at_lo, at_hi, qa) ? 0.0 : qa;
  double      *eso0 = p->eso;
  double      *eso1 = &p->eso[n];
  double      *eso2 = &p->eso[2 * n];
  const double e = q_obs - eso0[i];

  eso0[i] += dt * (eso1[i] + (c3i * e));
  eso1[i] += dt * (((qa_eso + ((p->sb[i] + p->bus->given[i]) / p->jeff[i])) + eso2[i]) + (c33i * e));
  if ((at_lo == 0) && (at_hi == 0))
  {
    eso2[i] += dt * (wo3i * e);
  }
  if ((in_hop == 0) || (sw > 0.0))
  {
    const double z_lim = (p->eso_z_share * p->clamp[i]) / npmax(p->eso_j_floor, p->jeff[i]);

    eso0[i] = npclip(eso0[i], q_obs - p->eso_q_band, q_obs + p->eso_q_band);
    eso2[i] = npclip(eso2[i], -z_lim, z_lim);
  }
  eso1[i] *= 1.0 - bleed;
  eso2[i] *= 1.0 - bleed;
  p->hold[i] = (p->over[i] != 0U) ? (p->wep_hold_s * ys) : npmax(0.0, (p->hold[i] * (1.0 - bleed)) - dt);
}

/** Joint `i`'s setpoint `q` as a hop holds it: a knee never past straight, the neck and the head in the hop's bounds. */
static double hop_held(const wbc_drives_t *p, int i, double q)
{
  const bool knee = (i == p->knee[0]) || (i == p->knee[1]);
  const bool necked = (p->cervical[0] >= 0) && (p->cervical[1] >= 0);
  double     held = knee ? npmax(0.0, q) : q;

  held = (necked && (i == p->cervical[0])) ? npclip(held, p->hop_neck_lo, p->hop_neck_hi) : held;
  return (necked && (i == p->cervical[1])) ? npclip(held, -p->hop_head_lim, p->hop_head_lim) : held;
}

/** Propagate setpoint, feed-forward torque, and release clamp for joint `i`. */
static void drives_setpoint(wbc_drives_t *p, int i, double dt, double ys, double leak, int in_hop, int wb,
                            double qpos, double qvel, double asked, double qa)
{
  const double b_pas = ((1.0 - ys) * p->passive_damp) * npmin(p->jeff[i], p->passive_j_cap);
  const double eso2_i = p->eso[(2 * p->n) + i];

  /* the setpoint carried on by the ask, leaking to the encoder */
  p->ref_v[i] = ((1.0 - leak) * (p->ref_v[i] + (qa * dt))) + ((leak * ys) * qvel);
  if (in_hop == 0)
  {
    p->ref_v[i] = npclip(p->ref_v[i], -p->ref_v_max, p->ref_v_max);
  }
  p->ref_q[i] += (p->ref_v[i] * dt) + (leak * (qpos - p->ref_q[i]));
  if (in_hop != 0)
  {
    p->ref_q[i] = hop_held(p, i, p->ref_q[i]);
  }
  else
  {
    const bool stopped = ((p->ref_q[i] <= p->q_lo[i]) && (p->ref_v[i] < 0.0))
                         || ((p->ref_q[i] >= p->q_hi[i]) && (p->ref_v[i] > 0.0));

    p->ref_v[i] = stopped ? 0.0 : p->ref_v[i];
    p->ref_q[i] = npclip(p->ref_q[i], p->q_lo[i], p->q_hi[i]);
  }
  /* less its inertia's share of what the jerk's clip cut: its observer, told the clipped ask,
     pushed against the rest - a jamb's touch yielded the robot's arm 0.24 rad where 0.55 */
  p->feed[i] = (((wbc_bus_slew(p->bus, i, dt, p->tau[i] * ys) + p->sb[i]) - (p->jeff[i] * eso2_i)) - (b_pas * qvel))
               - (p->jeff[i] * (asked - qa));
  /* a light limb's dry drag along the way its setpoint goes: the asked rate's, none the encoder's, no loop on it */
  p->feed[i] += p->dry[i] * wbc_tanh(p->ref_v[i] / p->dry_slip);
  p->limit[i] = ((p->hold[i] > 0.0) ? ((wb != 0) ? p->wep_lim[i] : p->wep[i]) : p->clamp_j[i]) * p->release[i];
}

void wbc_pass_drives(wbc_drives_t *p, double dt, double wo, double wo3, double ys, double stood0, double stood1,
                     int in_hop, int wb)
{
  const int    n = p->n;
  const double leak = npmin(1.0, dt / npmax(1e-6, p->leak_s * ys));
  const double bleed = npmin(1.0, leak * (1.0 - ys));

  drives_knee_spring(p, ys, stood0, stood1, in_hop);
  for (int i = 0; i < n; i++)
  {
    const int    jo = p->joints[i];
    const double qm = p->y[p->qm_at + jo];
    const double qpos = p->y[p->q_at + jo];
    const double qvel = p->y[p->qd_at + jo];
    double       qa = p->qacc[p->act[i]] * ys;
    double       asked;

    if (in_hop == 0)
    {
      qa = npclip(qa, -p->qacc_max, p->qacc_max);
    }
    asked = qa;
    qa = wbc_bus_ask(p->bus, i, dt, qa);
    drives_eso(p, i, dt, wo, wo3, ys, bleed, in_hop, qm, qpos, qa);
    drives_setpoint(p, i, dt, ys, leak, in_hop, wb, qpos, qvel, asked, qa);
  }
  /* the master bus insert (wbc_bus.c): the robot's torque command through the tank, the zero crossing, the
   * slew */
  for (int i = 0; i < n; i++)
  {
    p->feed[i] = wbc_bus_feed(p->bus_k, p->bus, i, dt, p->y[p->qd_at + p->joints[i]], p->feed[i],
                              p->jeff[i] * p->posture_kd);
  }
  wbc_bus_pass(p->bus_k, p->bus, dt);
}

void wbc_pass_tick(wbc_tick_t *t, double dt, double now, double wo, double limp)
{
  wbc_drives_t *p = t->drives;
  const int     n = p->n;
  double        held = 0.0;

  /* the robot's holds read before the step spends them: 1 where any is not none (`hold.any()`) */
  for (int i = 0; i < n; i++)
  {
    held = (p->hold[i] != 0.0) ? 1.0 : held;
  }
  const double ys = wbc_imp_surety(t->imp, t->field, t->surety, dt, NAN, now, t->vec);
  const double drv = 1.0 - wbc_cube(1.0 - ys);
  const double wo_s = wo * drv;
  const double rest = 1.0 - limp;
  const double k_to = t->field->st[t->field->k_to];
  const double k_from = t->field->st[t->field->k_from];
  const double k = (k_from > k_to) ? k_from : k_to;
  const double striding = t->field->a[t->imp->a_strides] * npclip(t->field->out[t->field->held_out], 0.0, 1.0);
  const double st0 = t->field->a[t->imp->a_stance];
  const double st1 = t->field->a[t->imp->a_stance + 1];
  const double stood0 = (st0 * (1.0 - st1)) * striding;
  const double stood1 = (st1 * (1.0 - st0)) * striding;
  double       left;

  t->surety = ys;
  wbc_pass_drives(p, dt, wo_s, wbc_cube(wo_s), drv, stood0, stood1, (k > t->hop_k) ? 1 : 0, 1);
  {
    double *restrict       rq = p->ref_q;
    double *restrict       lim = t->limit;
    const double *restrict rng = t->rng;
    const double *restrict kept = t->kept;

    for (int i = 0; i < n; i++)
    {
      rq[i] = npminimum(npmaximum(rq[i], rng[2 * i]), rng[(2 * i) + 1]);
      lim[i] = kept[i] * rest;
    }
  }
  left = t->left + (dt * ((t->wep_fill * (1.0 - held)) - held));
  left = (left > 0.0) ? left : 0.0;
  t->left = (left < t->wep_s) ? left : t->wep_s;
}

/** Copy optional vector `src` (length `n`) or zero `dst` when NULL. */
static void ctrl_copy_opt(int n, const double *restrict src, double *restrict dst)
{
  if (src != NULL)
  {
    for (int i = 0; i < n; i++)
    {
      dst[i] = src[i];
    }
  }
  else
  {
    for (int i = 0; i < n; i++)
    {
      dst[i] = 0.0;
    }
  }
}

/** Clamp each parallel drive pair's shared current symmetrically in `ctrl`. */
static void ctrl_pair_mix(const wbc_world_t *w, int n, const double *tau, double *restrict ctrl)
{
  /* a parallel pair's two identical drives: each's current the first's share plus or less the second's,
     clamped to each joint's limit and to the pair's symmetric per-motor current ceiling */
  for (int k = 0; k < w->npairs; k++)
  {
    const int p = w->pairs[2 * k];
    const int r = w->pairs[(2 * k) + 1];

    /* a pair's joints among the n laid above: past them `tau` holds none of theirs, uninitialised or past its end */
    if ((p >= 0) && (p < n) && (r >= 0) && (r < n))
    {
      const double top_p = w->limit[p] / w->kt[p];
      const double top_r = w->limit[r] / w->kt[r];
      const double top = ((top_p > 0.0) && (top_r > 0.0)) ? npmax(top_p, top_r) : 0.0;
      const double a = npclip(tau[p] / w->kt[p], -top_p, top_p);
      const double b = npclip(tau[r] / w->kt[r], -top_r, top_r);
      const double one = npclip(a + b, -top, top);
      const double two = npclip(a - b, -top, top);

      ctrl[p] = (w->kt[p] * (one + two)) / 2.0;
      ctrl[r] = (w->kt[r] * (one - two)) / 2.0;
    }
  }
}

void wbc_pass_ctrl(wbc_world_t *w, double span, const double *ahead, const double *wrate)
{
  const int                     n = (w->n < WBC_PASS_MAX) ? w->n : WBC_PASS_MAX;
  const double *restrict        target = w->target;
  const double *restrict        rate = w->rate;
  const double *restrict        delta = w->delta;
  const double *restrict        zero = w->zero;
  const double *restrict        gains = w->gains;
  const double *restrict        feed = w->feed;
  const double *restrict        limit = w->limit;
  const double *restrict        qpos = w->qpos;
  const double *restrict        qvel = w->qvel;
  const int *restrict           qadr = w->qadr;
  const int *restrict           vadr = w->vadr;
  const unsigned char *restrict shorted = w->shorted;
  const unsigned char *restrict cut = w->cut;
  double *restrict              ctrl = w->ctrl;
  const double                  wound = w->wound;
  _Alignas(64) double           tau[WBC_PASS_MAX];
  _Alignas(64) double           qp[WBC_PASS_MAX];
  _Alignas(64) double           qv[WBC_PASS_MAX];
  _Alignas(64) double           ah[WBC_PASS_MAX];
  _Alignas(64) double           wr[WBC_PASS_MAX];

  for (int i = 0; i < n; i++)
  {
    qp[i] = qpos[qadr[i]];
    qv[i] = qvel[vadr[i]];
  }
  ctrl_copy_opt(n, ahead, ah);
  ctrl_copy_opt(n, wrate, wr);
  for (int i = 0; i < n; i++)
  {
    const double ref = (target[i] + (rate[i] * span)) + ah[i];
    const double seen = (qp[i] + (wound * delta[i])) + zero[i];
    const double seen_d = qv[i] + wr[i];
    double       t = board_joint_law(gains[2 * i], gains[(2 * i) + 1], ref, seen, rate[i], seen_d, feed[i]);

    t = ((shorted[i] | cut[i]) != 0U) ? 0.0 : t;
    tau[i] = t;
    ctrl[i] = npclip(t, -limit[i], limit[i]);
  }
  ctrl_pair_mix(w, n, tau, ctrl);
}

void wbc_pass_motor(wbc_world_t *w, double step_s)
{
  const int              n = (w->n < WBC_PASS_MAX) ? w->n : WBC_PASS_MAX;
  double *restrict       motor = w->motor;
  const double *restrict ctrl = w->ctrl;
  _Alignas(64) double    held[WBC_PASS_MAX] = {0};
  _Alignas(64) double    squared[WBC_PASS_MAX] = {0};

  for (int i = 0; i < n; i++)
  {
    const double m = ctrl[i];

    motor[i] = m;
    held[i] = fabs(m);
    squared[i] = m * m;
  }
  w->effort += npsum(held, n) * step_s;
  w->heat += wbc_dot(w->blas, w->loss, 1, squared, 1, n) * step_s;
}

void wbc_pass_metered(wbc_world_t *w, const double *speed, double step_s)
{
  const int n = (w->n < WBC_PASS_MAX) ? w->n : WBC_PASS_MAX;
  double    pos[WBC_PASS_MAX] = {0};
  double    neg[WBC_PASS_MAX] = {0};
  int       np_ = 0;
  int       nn = 0;

  for (int i = 0; i < n; i++)
  {
    const double sp = (speed != NULL) ? speed[i] : w->qvel[w->vadr[i]];
    const double power = w->motor[i] * sp;

    if (power > 0.0)
    {
      pos[np_] = power;
      np_++;
    }
    if (power < 0.0)
    {
      neg[nn] = power;
      nn++;
    }
    w->geared[i] = npmax(w->geared[i], fabs(w->ctrl[i] - (w->armature[i] * w->qacc[w->vadr[i]])));
  }
  w->work += npblock(pos, np_, 1) * step_s;
  w->brake -= npblock(neg, nn, 1) * step_s;
}

void wbc_pass_averaged(const wbc_world_t *w, double k, double *restrict torque, double *restrict power)
{
  const int              n = (w->n < WBC_PASS_MAX) ? w->n : WBC_PASS_MAX;
  const double *restrict ctrl = w->ctrl;
  const double *restrict qvel = w->qvel;
  const int *restrict    vadr = w->vadr;

  for (int i = 0; i < n; i++)
  {
    torque[i] += k * (ctrl[i] - torque[i]);
    power[i] += k * ((ctrl[i] * qvel[vadr[i]]) - power[i]);
  }
}

double wbc_pass_drawn(const wbc_world_t *w, const double *tau, const double *speed, const double *loss,
                      const unsigned char *driven, const double *testing, const double *ohm, double housekeeping_w,
                      double switching_w)
{
  const int n = (w->n < WBC_PASS_MAX) ? w->n : WBC_PASS_MAX;
  double    pos[WBC_PASS_MAX] = {0};
  double    copper = 0.0;
  double    check = 0.0;
  int       driven_n = 0;
  int       on_n = 0;

  for (int i = 0; i < n; i++)
  {
    const double sp = (speed != NULL) ? speed[i] : w->qvel[w->vadr[i]];

    pos[i] = npmax(tau[i] * sp, 0.0);
    copper += loss[i] * (tau[i] * tau[i]);
    check += ohm[i] * (testing[i] * testing[i]);
    driven_n += (driven[i] != 0U) ? 1 : 0;
    on_n += (((driven[i] != 0U) && (w->shorted[i] == 0U) && (w->cut[i] == 0U)) || (testing[i] > 0.0)) ? 1 : 0;
  }
  return (((npsum(pos, n) + copper) + (housekeeping_w * (double)driven_n)) + (switching_w * (double)on_n)) + check;
}

void wbc_pass_felt(const wbc_world_t *w, double *y, int quat_at, int gyro_at, int accel_at, int q_at, int qd_at,
                   int qm_at)
{
  static const double    g[3] = {0.0, -WBC_GRAVITY, 0.0};
  const int              n = (w->n < WBC_PASS_MAX) ? w->n : WBC_PASS_MAX;
  const double          *r = (w->pelvis_saved != 0) ? w->pelvis_xmat : (&w->xmat[9 * w->pelvis]);
  const double *restrict qpos = w->qpos;
  const double *restrict qvel = w->qvel;
  const double *restrict delta = w->delta;
  const double *restrict zero = w->zero;
  const int *restrict    qadr = w->qadr;
  const int *restrict    vadr = w->vadr;
  double *restrict       y_q = &y[q_at];
  double *restrict       y_qd = &y[qd_at];
  double *restrict       y_qm = &y[qm_at];
  const double           wound = w->wound;
  _Alignas(64) double    qp[WBC_PASS_MAX];
  _Alignas(64) double    qv[WBC_PASS_MAX];
  double                 v[3];

  for (int i = 0; i < 4; i++)
  {
    y[quat_at + i] = qpos[3 + i];
  }
  for (int i = 0; i < 3; i++)
  {
    y[gyro_at + i] = qvel[3 + i];
    v[i] = w->qacc[i] - g[i];
  }
  for (int i = 0; i < 3; i++)
  {
    y[accel_at + i] = ((r[i] * v[0]) + (r[3 + i] * v[1])) + (r[6 + i] * v[2]);
  }
  for (int i = 0; i < n; i++)
  {
    qp[i] = qpos[qadr[i]];
    qv[i] = qvel[vadr[i]];
  }
  for (int i = 0; i < n; i++)
  {
    const double q = qp[i];

    y_q[i] = q;
    y_qd[i] = qv[i];
    y_qm[i] = (q + (wound * delta[i])) + zero[i];
  }
}
