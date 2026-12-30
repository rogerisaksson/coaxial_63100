/** wbc_pass_heat.c - a pass's drive heat and hem steps on the host (wbc_pass.h). Portable C11. */
#include "wbc_pass.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"
#include "board_units.h"

#include <stdbool.h>
#include <math.h>

void wbc_pass_heat_load(wbc_heat_t *h, const double *restrict torques, const double *restrict qd)
{
  const int                     n = h->n;
  const unsigned char *restrict active = h->active;
  const double *restrict        kt = h->kt;
  const double *restrict        ratio_k = h->ratio_k;
  double *restrict              sq = h->sq;
  double *restrict              limb_rad_s = h->limb_rad_s;
  double *restrict              krpm = h->krpm;
  long long *restrict           ticks = h->ticks;

  for (int i = 0; i < n; i++)
  {
    const int    on = (active[i] != 0U) ? 1 : 0;
    const double amps = (on != 0) ? (torques[i] / kt[i]) : 0.0;
    const double w = (on != 0) ? fabs(qd[i]) : 0.0;

    sq[i] = amps * amps;
    ticks[i] = (on != 0) ? 1LL : 0LL;
    limb_rad_s[i] = w;
    krpm[i] = w * ratio_k[i];
  }
}

static void heat_node_envelope(wbc_heat_t *h, int i, double hh, double fet, const double net[4], int envelope)
{
  const double *t = &h->t[4 * i];
  const double *cap4 = &h->capacity[4 * i];
  const double  amb = h->ambient_c;
  const double  die = t[0] + (fet * h->rth_jc);
  const double  cap = npmin(1.0, h->cap[i] + (h->at - h->cap_at[i]) * h->trip_recover_per_s);
  double        used[4];
  int           worst = 0;

  h->die[i] = die;
  /* the envelope: each node's span spent, its hold inside the lookahead counted as spent */
  for (int k = 0; k < 4; k++)
  {
    const double limit = amb + (cap * (h->ceiling[k] - amb));
    const int    pos = (net[k] > 0.0) ? 1 : 0;
    const double hold = (pos != 0) ? npmax(0.0, ((limit - t[k]) * cap4[k]) / net[k]) : h->lookahead_s;

    used[k] = npclip((t[k] - amb) / (limit - amb), 0.0, 1.0);
    used[k] = npmax(used[k], (pos != 0) ? npclip(1.0 - (hold / h->lookahead_s), 0.0, 1.0) : 0.0);
    worst = (used[k] > used[worst]) ? k : worst;
  }
  h->spent[i] = used[worst];
  h->worst[i] = worst;
  const double want = (used[worst] <= h->throttle_at) ? 1.0 : npmax(0.0, (1.0 - used[worst]) / (1.0 - h->throttle_at));
  int          past = (die >= h->tj_max_c) ? 1 : 0;

  for (int k = 0; k < 4; k++)
  {
    past = (t[k] >= h->ceiling[k]) ? 1 : past;
  }
  const bool trips = (envelope != 0) && (past != 0) && (h->gates[i] != 0U);

  h->derate[i] = (envelope != 0) ? npmin(want, h->derate[i] + (h->recover_per_s * hh)) : h->derate[i];
  if (trips)
  {
    h->gates[i] = 0U;
    h->trips[i] += 1;
    h->cap[i] = h->trip_margin;
    h->cap_at[i] = h->at;
  }
}

static void heat_substeps(wbc_heat_t *h, int i, int sub_n, double sub_h, double p_sw, double p_lam,
                          double p_win, double g_la, double g_sa, double g_wa, double net[4])
{
  double       *t = &h->t[4 * i];
  const double *cap4 = &h->capacity[4 * i];
  const double  amb = h->ambient_c;

  for (int s = 0; s < sub_n; s++)
  {
    const double into = (t[0] - t[1]) / h->into_k_w;
    const double q_ls = (t[1] - t[2]) * h->g_ls[i];
    const double q_ws = (t[3] - t[2]) * h->g_ws[i];

    net[0] = p_sw - into;
    net[1] = ((p_lam + into) - q_ls) - (t[1] - amb) * g_la;
    net[2] = (q_ls + q_ws) - (t[2] - amb) * g_sa;
    net[3] = (p_win - q_ws) - (t[3] - amb) * g_wa;
    for (int k = 0; k < 4; k++)
    {
      t[k] += (sub_h * net[k]) / cap4[k];
    }
  }
}

static void heat_node_step(wbc_heat_t *h, int i, double hh, int sub_n, double sub_h, const double *air,
                           const double *rds, int envelope)
{
  const double *t = &h->t[4 * i];
  const double  amb = h->ambient_c;
  const double  ticks = (double)h->ticks[i];
  const double  sq = (ticks > 0.0) ? (h->sq[i] / npmax(1.0, ticks)) : 0.0;
  const double  board = sq * (h->scale[i] * h->scale[i]);
  const double  dt_sw = npmax(0.0, t[0] - amb);
  const double  rds_k = (rds != NULL) ? rds[i] : (1.0 + (h->rds_alpha * dt_sw)) + (h->rds_beta * dt_sw) * dt_sw;
  const double  air_k = (air != NULL) ? air[i]
                                    : (1.0 + (h->limb_air_k * npmin(h->limb_air_max, h->limb_rad_s[i]))) / h->cloth_air[i];
  const double  rot_for = 1.0 + (h->rotor_air_k * sqrt(h->krpm[i]));
  const double  fet = (0.5 * board) * h->rds_ohm * rds_k;
  const double  sw_on = ((h->gates[i] != 0U) && (h->shorted[i] == 0U)) ? 1.0 : 0.0;
  const double  p_sw = (3.0 * fet) + (h->switching_w * sw_on);
  const double  p_lam = ((1.5 * board) * h->shunt_ohm) + h->house_w[i];
  const double  p_win = (h->r[i] * sq) * (1.0 + (COPPER_TEMPCO_PER_K * npmax(0.0, t[3] - amb)));
  const double  g_la = (h->lam_air_share * air_k) / h->lam_k_w[i];
  const double  g_sa = ((h->stator_air_share * air_k) * (1.0 + (h->stator_rotor_share * (rot_for - 1.0)))) / h->lam_k_w[i];
  const double  g_wa = (air_k * rot_for) / h->win_k_w[i];
  double        net[4] = {p_sw, p_sw, p_sw, p_sw};

  h->sq[i] = 0.0;
  h->ticks[i] = 0;
  heat_substeps(h, i, sub_n, sub_h, p_sw, p_lam, p_win, g_la, g_sa, g_wa, net);
  heat_node_envelope(h, i, hh, fet, net, envelope);
}

void wbc_pass_heat(wbc_heat_t *h, double dt, const double *air, const double *rds, int envelope)
{
  const double hh = dt * h->haste;
  const double raw_sub = ((h->substep_s > 0.0) && isfinite(hh / h->substep_s)) ? (floor(hh / h->substep_s) + 1.0) : 1.0;
  const int    sub_n = (raw_sub >= 1000000.0) ? 1000000 : ((raw_sub > 1.0) ? (int)raw_sub : 1);
  const double sub_h = hh / (double)sub_n;

  h->at += hh;
  for (int i = 0; i < h->n; i++)
  {
    heat_node_step(h, i, hh, sub_n, sub_h, air, rds, envelope);
  }
}

void wbc_pass_heat_peak(const wbc_heat_t *h, double *restrict out)
{
  const int              n = h->n;
  const double *restrict tt = h->t;
  const double *restrict die = h->die;

  for (int i = 0; i < n; i++)
  {
    const double t0 = tt[4 * i];
    const double t1 = tt[(4 * i) + 1];
    const double t2 = tt[(4 * i) + 2];
    const double t3 = tt[(4 * i) + 3];
    const double d = die[i];
    double       top = (t1 > t0) ? t1 : t0;

    top = (t2 > top) ? t2 : top;
    top = (t3 > top) ? t3 : top;
    out[i] = (d >= top) ? d : top;
  }
}

/** Where a hem's numbers stand in `c` (wbc_pass_hem): its arm, mass, inertia and J, its stiffness and damping; its stop's
    impedance from dmin to dmax over a width, its stiffness and damping; each hinge's inverse weight, low and high. */
enum
{
  HEM_ARM, HEM_MASS, HEM_INERTIA, HEM_J, HEM_K, HEM_B, HEM_DMIN, HEM_DMAX, HEM_WIDTH, HEM_STOP_K, HEM_STOP_B, HEM_INVW,
  HEM_LOW = HEM_INVW + 2,
  HEM_HIGH = HEM_LOW + 2
};

/** Each hinge past its stop pushed back as MuJoCo's soft constraint pushes, never pulled; `hit` where either is past. */
static void hem_stop(const double *c, double J, const double was[2], const double rate[2],
                     double qdd[2], unsigned char *hit)
{
  *hit = 0U;
  for (int i = 0; i < 2; i++)
  {
    const double low = c[HEM_LOW + i];
    const double high = c[HEM_HIGH + i];
    const double r_pen = (was[i] < low) ? (low - was[i]) : ((was[i] > high) ? (was[i] - high) : 0.0);
    const double sgn = (was[i] < low) ? 1.0 : ((was[i] > high) ? -1.0 : 0.0);

    if (!(r_pen > 0.0))
    {
      continue; /* between its stops */
    }
    const double share = r_pen / c[HEM_WIDTH];
    const double x = (share < 1.0) ? share : 1.0;
    const double imp = c[HEM_DMIN] + (c[HEM_DMAX] - c[HEM_DMIN]) * ((x * x) * (3.0 - (2.0 * x)));
    const double aref = sgn * ((c[HEM_STOP_K] * imp) * r_pen) - (c[HEM_STOP_B] * rate[i]);
    const double back = (aref - qdd[i]) / (1.0 + (((1.0 - imp) / imp) * c[HEM_INVW + i]) * J);

    *hit = 1U;
    qdd[i] = ((sgn * (aref - qdd[i])) > 0.0) ? (qdd[i] + back) : qdd[i];
  }
}

static void hem_step(int t, const double *ap, const double *om, const double *alb, const double *c,
                     double *qx_p, double *qz_p, double *vx_p, double *vz_p, double qdd[2], unsigned char *hit)
{
  const double   L = c[HEM_ARM];
  const double   mass = c[HEM_MASS];
  const double   I0 = c[HEM_INERTIA];
  const double   J = c[HEM_J];
  const double   qx = *qx_p;
  const double   qz = *qz_p;
  const double   vx = *vx_p;
  const double   vz = *vz_p;
  const wbc_sc_t ax = wbc_sc(qx);
  const wbc_sc_t az = wbc_sc(qz);
  const double   cx = ax.c;
  const double   sx = ax.s;
  const double   cz = az.c;
  const double   sz = az.s;
  const double   r0 = L * sz;
  const double   r1 = ((-L) * cx) * cz;
  const double   r2 = ((-L) * sx) * cz;
  const double   x1 = (L * sx) * cz;
  const double   x2 = ((-L) * cx) * cz;
  const double   z0 = L * cz;
  const double   z1 = (L * cx) * sz;
  const double   z2 = (L * sx) * sz;
  const double   d0 = (om[(3 * t) + 1] * r2) - (om[(3 * t) + 2] * r1);
  const double   d1 = (om[(3 * t) + 2] * r0) - (om[3 * t] * r2);
  const double   d2 = (om[3 * t] * r1) - (om[(3 * t) + 1] * r0);
  const double   v0 = (0.0 * vx) + (z0 * vz);
  const double   v1 = (x1 * vx) + (z1 * vz);
  const double   v2 = (x2 * vx) + (z2 * vz);
  const double   af0 = ((ap[3 * t] + ((alb[(3 * t) + 1] * r2) - (alb[(3 * t) + 2] * r1)))
                        + ((om[(3 * t) + 1] * d2) - (om[(3 * t) + 2] * d1))) + (2.0 * ((om[(3 * t) + 1] * v2) - (om[(3 * t) + 2] * v1)));
  const double   af1 = ((ap[(3 * t) + 1] + ((alb[(3 * t) + 2] * r0) - (alb[3 * t] * r2)))
                        + ((om[(3 * t) + 2] * d0) - (om[3 * t] * d2))) + (2.0 * ((om[(3 * t) + 2] * v0) - (om[3 * t] * v2)));
  const double   af2 = ((ap[(3 * t) + 2] + ((alb[3 * t] * r1) - (alb[(3 * t) + 1] * r0)))
                        + ((om[3 * t] * d1) - (om[(3 * t) + 1] * d0))) + (2.0 * ((om[3 * t] * v1) - (om[(3 * t) + 1] * v0)));
  const double   tx = (((-mass) * (((0.0 * af0) + (x1 * af1)) + (x2 * af2)) - (I0 * alb[3 * t])) - (c[HEM_K] * qx)) - (c[HEM_B] * vx);
  const double   tz = (((-mass) * (((z0 * af0) + (z1 * af1)) + (z2 * af2)) - (I0 * ((alb[(3 * t) + 2] * cx) - (alb[(3 * t) + 1] * sx)))) - (c[HEM_K] * qz))
                      - (c[HEM_B] * vz);
  const double   was[2] = {qx, qz};
  const double   rate[2] = {vx, vz};

  qdd[0] = tx / J;
  qdd[1] = tz / J;
  hem_stop(c, J, was, rate, qdd, hit);
}

void wbc_pass_hem(int n, double dt, const double *ap, const double *om, const double *alb, const double *c,
                  double *state, double *q, double *v, double *a, unsigned char *hit)
{
  double qx = state[0];
  double qz = state[1];
  double vx = state[2];
  double vz = state[3];

  for (int t = 0; t < n; t++)
  {
    double qdd[2];

    hem_step(t, ap, om, alb, c, &qx, &qz, &vx, &vz, qdd, &hit[t]);
    q[2 * t] = qx;
    q[(2 * t) + 1] = qz;
    v[2 * t] = vx;
    v[(2 * t) + 1] = vz;
    a[2 * t] = qdd[0];
    a[(2 * t) + 1] = qdd[1];
    vx += qdd[0] * dt;
    vz += qdd[1] * dt;
    qx += vx * dt;
    qz += vz * dt;
  }
  state[0] = qx;
  state[1] = qz;
  state[2] = vx;
  state[3] = vz;
}
