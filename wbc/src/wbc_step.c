/** wbc_step.c - machine.stack.wrench.step in C (wbc_step.h): maps, rows, its solve (wbc_rounds.c), shrink -
    numpy's arithmetic and its OpenBLAS (wbc_blas.h) operation for operation. Portable C11. */
#include "wbc_np.h"
#include "wbc_rounds.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

/** numpy's clip: nan kept, a bound where the value is outside. */
static double clipped(double x, double lo, double hi)
{
  const double m = (x != x) ? x : ((x > lo) ? x : lo);

  return (m != m) ? m : ((m < hi) ? m : hi);
}

/** The drives' torques and every acceleration at the unknowns `u`; when `full == NULL`, `qdd` is given. */
static void torques(const wbc_step_t *p, const double *restrict full, const double *restrict full0,
                    const double stance[2], const double *restrict u, double alpha, int nu, double *restrict tau,
                    double *restrict qdd, double *restrict work)
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n;
  const int         nd = p->nd;
  double *restrict  q = work;
  double *restrict  Mq = &q[n];
  double *restrict  Ja = &Mq[n];
  double *restrict  y = &Ja[6 * nd];
  const double     *uc = &u[p->nu0];
  double            x6[6];

  if (full != NULL)
  {
    wbc_matmul(l, VIEW(full, nu, 1), VIEW(u, 1, 0), q, 1, 0, n, nu, 1);
    for (int i = 0; i < n; i++)
    {
      qdd[i] = q[i] + ((alpha == 1.0) ? full0[i] : (alpha * full0[i]));
    }
  }
  wbc_matmul(l, VIEW(p->M, n, 1), VIEW(qdd, 1, 0), Mq, 1, 0, n, n, 1);
  for (int i = 0; i < nd; i++)
  {
    const double hi = p->h[p->act[i]];

    tau[i] = Mq[p->act[i]] + ((alpha == 1.0) ? hi : (alpha * hi));
  }
  for (int c = 0; c < p->nc; c++)
  {
    for (int r = 0; r < 3; r++)
    {
      for (int i = 0; i < nd; i++)
      {
        Ja[(i * 3) + r] = p->cJ[c][(r * n) + p->act[i]];
      }
    }
    wbc_matmul(l, VIEW(Ja, 3, 1), VIEW(&uc[3 * c], 1, 0), y, 1, 0, nd, 3, 1);
    for (int i = 0; i < nd; i++)
    {
      tau[i] = tau[i] - y[i];
    }
  }
  for (int k = 0; k < 2; k++)
  {
    for (int r = 0; r < 6; r++)
    {
      for (int i = 0; i < nd; i++)
      {
        Ja[(i * 6) + r] = p->J6[k][(r * n) + p->act[i]];
      }
      x6[r] = stance[k] * u[(6 * k) + r];
    }
    wbc_matmul(l, VIEW(Ja, 6, 1), VIEW(x6, 1, 0), y, 1, 0, nd, 6, 1);
    for (int i = 0; i < nd; i++)
    {
      tau[i] = tau[i] - y[i];
    }
  }
}

void wbc_step_paired(int nd, int npairs, const int pairs[][2], const double *kt, const double *tau, double *out)
{
  (void)memcpy(out, tau, (size_t)nd * sizeof(double));
  for (int q = 0; q < npairs; q++)
  {
    const int    p = pairs[q][0];
    const int    r = pairs[q][1];
    const double a = tau[p] / kt[p];
    const double c = tau[r] / kt[r];

    out[p] = a + c;
    out[r] = a - c;
  }
}

void wbc_step_paired_limit(int nd, int npairs, const int pairs[][2], const double *kt, const double *limit, double *out)
{
  (void)memcpy(out, limit, (size_t)nd * sizeof(double));
  for (int q = 0; q < npairs; q++)
  {
    const int    p = pairs[q][0];
    const int    r = pairs[q][1];
    const double tp = limit[p] / kt[p];
    const double tr = limit[r] / kt[r];
    const double top = ((tp > 0.0) && (tr > 0.0)) ? npmax(tp, tr) : 0.0;

    out[r] = top;
    out[p] = top;
  }
}

/** machine.stack.wrench.shrunk: how far from tau0 toward tau every drive stays within its limit. */
double wbc_step_shrunk(int nd, const double *restrict tau, const double *restrict tau0, const double *restrict lo,
                       const double *restrict hi)
{
  double least = 0.0;

  for (int i = 0; i < nd; i++)
  {
    const double t0 = ((tau0[i] >= lo[i]) && (tau0[i] <= hi[i])) ? tau0[i] : 0.0;
    const double d = tau[i] - t0;
    const double leaves = ((d > 0.0) ? (hi[i] - t0) : (lo[i] - t0)) / d;
    const double enters = ((d > 0.0) ? (lo[i] - t0) : (hi[i] - t0)) / d;
    double       s = (d == 0.0) ? (1.0 * (((tau[i] >= lo[i]) && (tau[i] <= hi[i])) ? 1.0 : 0.0)) : npmin(1.0, leaves);

    s = (s >= npmax(0.0, (d == 0.0) ? 0.0 : enters)) ? s : 0.0;
    least = i ? npmin(least, s) : s;
  }
  return clipped(least, 0.0, 1.0);
}

/** The solve's geometry (wbc_rounds.c): the step's rows, metrics, soles and friction. */
static void geo_laid(const wbc_step_t *p, wbc_geo_t *geo, int nu, const double stance[2], const double *about, const double *sumf,
                     const double *moment, const double *part, const double *row, const double *full, const double *swung,
                     const double *spare, double *kin, double *FM, const double *caps, const double *slips, double grounded)
{
  geo->nu = nu;
  geo->k3 = 3 * p->nc;
  geo->inner = ((stance[0] > 0.0) && (stance[1] > 0.0)) ? 1 : 0;
  geo->about = about;
  geo->sumf = sumf;
  geo->moment = moment;
  geo->part = part;
  geo->up = row;
  geo->lift = &sumf[nu];
  geo->stance = stance;
  geo->full = full;
  geo->swung = swung;
  geo->spare = spare;
  geo->kinetic = kin;
  geo->fm = FM;
  geo->kin_ready = 0;
  geo->caps = caps;
  geo->slips = slips;
  geo->frames[0] = p->R[0];
  geo->frames[1] = p->R[1];
  geo->mass = p->mass;
  geo->grounded = grounded;
  geo->give = 1.0;
  geo->strides = p->strides;
  geo->edges[0] = p->edge[0];
  geo->edges[1] = p->edge[1];
  geo->mu[0] = p->mus[0];
  geo->mu[1] = p->mus[1];
}

/** Partition `p->work` into `ws`. */
static void carve_step_ws(wbc_step_t *p, wbc_step_ws_t *ws)
{
  const int n = p->n;
  const int nd = p->nd;
  const int nu = p->nu0 + (3 * p->nc);

  ws->T = p->work;
  ws->E = &ws->T[6 * n];
  ws->t0 = &ws->E[n * nu];
  ws->a6 = &ws->t0[n];
  ws->Gm = &ws->a6[nu];
  ws->P = &ws->Gm[6 * nu];
  ws->full = &ws->P[6 * nu];
  ws->full0 = &ws->full[n * nu];
  ws->ME = &ws->full0[n];
  ws->sumf = &ws->ME[6 * nu];
  ws->about = &ws->sumf[3 * nu];
  ws->R0 = &ws->about[3 * nu];
  ws->rhs = &ws->R0[WBC_STEP_R * nu];
  ws->rhs0 = &ws->rhs[WBC_STEP_R];
  ws->H0 = &ws->rhs0[WBC_STEP_R];
  ws->g0 = &ws->H0[nu * nu];
  ws->kin = &ws->g0[nu];
  ws->FM = &ws->kin[nu * nu];
  ws->S = &ws->FM[n * nu];
  ws->r = &ws->S[4 * nu * WBC_STEP_C];
  ws->r0 = &ws->r[4 * WBC_STEP_C];
  ws->part = &ws->r0[4 * WBC_STEP_C];
  ws->spare = &ws->part[nu];
  ws->swung = &ws->spare[nu];
  ws->moment = &ws->swung[nu];
  ws->whole = &ws->moment[nu];
  ws->stood = &ws->whole[nu];
  ws->u = &ws->stood[nu];
  ws->tau = &ws->u[nu];
  ws->tau0 = &ws->tau[nd];
  ws->carried = &ws->tau0[nd];
  ws->qdd = &ws->carried[nd];
  ws->limit = &ws->qdd[n];
  ws->row = &ws->limit[nd];
  ws->rest = &ws->row[3 * nu];
}

/** First-answer soles and per-group weighted squared residuals (`rows_free` for all `WBC_STEP_GROUPS`). */
static void step_residuals(wbc_step_t *p, const wbc_step_ws_t *ws, const int mark[WBC_STEP_GROUPS + 1])
{
  const int     nu = p->nu0 + (3 * p->nc);
  const double *u = ws->u;
  const double *R0 = ws->R0;
  const double *rhs = ws->rhs;

  (void)memcpy(&p->soles_free[0][0], u, (size_t)12 * sizeof(double));
  for (int g = 0; g < WBC_STEP_GROUPS; g++)
  {
    double sum = 0.0;

    if (g == WBC_ROWS_POSTURE)
    {
      for (int i = mark[g]; i < mark[g + 1]; i++)
      {
        const int    k = i - mark[g];
        const double res = (R0[(i * nu) + 12 + k] * u[12 + k]) - rhs[i];

        sum += res * res;
      }
    }
    else if ((g == WBC_ROWS_SWING) || (g == WBC_ROWS_SPARE))
    {
      for (int i = mark[g]; i < mark[g + 1]; i++)
      {
        const int    k = i - mark[g];
        const double res = (R0[(i * nu) + k] * u[k]) - rhs[i];

        sum += res * res;
      }
    }
    else
    {
      for (int i = mark[g]; i < mark[g + 1]; i++)
      {
        const double res = wbc_dot(&p->blas, &R0[i * nu], 1, u, 1, nu) - rhs[i];

        sum += res * res;
      }
    }
    p->rows_free[g] = sum;
  }
}

/** Shrink overloaded torques toward stood solution and zero. */
static int step_shrink(wbc_step_t *p, const wbc_step_ws_t *ws, wbc_geo_t *geo, const double stance[2],
                       const double *felt, int at, const double *nlimit, const double *plim, const double *nplim,
                       const double *ptau, double *scale_out, double *s0_out)
{
  const int nd = p->nd;
  const int nu = p->nu0 + (3 * p->nc);
  double    zeros[WBC_STEP_D] = {0};
  double    g_stood[WBC_STEP_U];
  double    ptau0[WBC_STEP_D];
  double    pcarried[WBC_STEP_D];
  double    s0 = 1.0;
  double    scale = 1.0;
  int       over0 = 0;
  int       bad;

  wbc_matmul(&p->blas, VIEW(ws->R0, 1, nu), VIEW(ws->rhs0, 1, 0), g_stood, 1, 0, nu, at, 1);
  bad = wbc_within(p, geo, ws->H0, g_stood, ws->S, ws->r0, felt, -p->height_band, p->height_band, ws->stood, NULL, ws->rest);
  if (bad == 0)
  {
    double s_j;
    double s_m;

    torques(p, ws->full, ws->full0, stance, ws->stood, 1.0, nu, ws->tau0, ws->qdd, ws->rest);
    wbc_step_paired(nd, p->npairs, p->pairs, p->kt, ws->tau0, ptau0);
    s_j = wbc_step_shrunk(nd, ws->tau, ws->tau0, nlimit, ws->limit);
    s_m = wbc_step_shrunk(nd, ptau, ptau0, nplim, plim);
    scale = (s_m < s_j) ? s_m : s_j;
    for (int j = 0; j < nu; j++)
    {
      ws->u[j] = ws->whole[j] + ((scale - 1.0) * (ws->whole[j] - ws->stood[j]));
    }
    for (int i = 0; i < nd; i++)
    {
      over0 = ((over0 != 0) || (fabs(ws->tau0[i]) > ws->limit[i]) || (fabs(ptau0[i]) > plim[i])) ? 1 : 0;
      ws->carried[i] = ws->tau[i] + ((scale - 1.0) * (ws->tau[i] - ws->tau0[i]));
      pcarried[i] = ptau[i] + ((scale - 1.0) * (ptau[i] - ptau0[i]));
    }
  }
  /* what it stands with is past its limits too: the whole toward none */
  if (over0 != 0)
  {
    const double s0_j = wbc_step_shrunk(nd, ws->carried, zeros, nlimit, ws->limit);
    const double s0_m = wbc_step_shrunk(nd, pcarried, zeros, nplim, plim);

    s0 = (s0_m < s0_j) ? s0_m : s0_j;
  }
  if (s0 < 1.0)
  {
    for (int j = 0; j < nu; j++)
    {
      ws->u[j] = s0 * ws->u[j];
    }
  }
  if (bad == 0)
  {
    torques(p, ws->full, ws->full0, stance, ws->u, s0, nu, ws->carried, ws->qdd, ws->rest);
  }
  *scale_out = s0 * scale;
  *s0_out = s0;
  return bad;
}

/** Polish chest axial yaw on `u2` using `WBC_STEP_STANCE_DAMP` map and commit Stage 2 torques and accelerations. */
static int step_trunk_apply(wbc_step_t *p, const wbc_step_ws_t *ws, const double stance[2], const double *want,
                            const double *rt1, const double *H2, double dc_y, double w_t, double s0,
                            const double *qdd1_raw, double *u2, double *ptau, double *more)
{
  const int    n = p->n;
  const int    nd = p->nd;
  const int    nu = p->nu0 + (3 * p->nc);
  const int    cc = WBC_STEP_CHEST_COL;
  const double ry_cc = rt1[nu + cc];
  const double h_base = H2[(cc * nu) + cc] - (ry_cc * ry_cc);
  double       du[WBC_STEP_U];
  double       u2_loc[WBC_STEP_U];
  double       rt2[3 * WBC_STEP_U];
  double       dqdd[WBC_STEP_N];
  double       qdd_raw[WBC_STEP_N];
  int          bad;

  for (int j = 0; j < nu; j++)
  {
    u2_loc[j] = u2[j];
    du[j] = u2_loc[j] - ws->whole[j];
  }
  bad = wbc_step_null_full(p, ws, stance, want);
  if (bad == 0)
  {
    double ry2_du;
    double ry2_cc;

    wbc_matmul(&p->blas, VIEW(p->Jr[1], n, 1), VIEW(ws->full, nu, 1), rt2, nu, 1, 3, n, nu);
    for (int j = 0; j < (3 * nu); j++)
    {
      rt2[j] = w_t * rt2[j];
    }
    ry2_du = wbc_dot(&p->blas, &rt2[nu], 1, du, 1, nu);
    ry2_cc = rt2[nu + cc];
    du[cc] = du[cc] + ((ry2_cc * (dc_y - ry2_du)) / (h_base + (ry2_cc * ry2_cc)));
    for (int j = 0; j < nu; j++)
    {
      u2_loc[j] = ws->whole[j] + du[j];
      ws->u[j] = ws->u[j] + du[j];
    }
    wbc_matmul(&p->blas, VIEW(ws->full, nu, 1), VIEW(du, 1, 0), dqdd, 1, 0, n, nu, 1);
    for (int i = 0; i < n; i++)
    {
      qdd_raw[i] = qdd1_raw[i] + dqdd[i];
      ws->qdd[i] = ws->qdd[i] + dqdd[i];
    }
    torques(p, NULL, NULL, stance, u2_loc, 1.0, nu, ws->tau, qdd_raw, more);
    wbc_step_paired(nd, p->npairs, p->pairs, p->kt, ws->tau, ptau);
    torques(p, NULL, NULL, stance, ws->u, s0, nu, ws->carried, ws->qdd, more);
  }
  return bad;
}

/** The trunk's turn about the world's up laid on the step's normal equations: its rows `rt1`, its gradient `dc_g`, their
    matrix `H2`, the centre of mass's rows `sc` and its acceleration there `ac`, which the turn leaves. */
static void trunk_null_laid(const wbc_step_t *p, const wbc_step_ws_t *ws, double w_t, double share, double dc[3],
                            double *rt1, double *H2, double *dc_g, double *sc, double ac[3])
{
  const int    n = p->n;
  const int    nu = p->nu0 + (3 * p->nc);
  const double kg = p->w_keep * p->g;
  double       tref[4];
  double       te[3];
  double       te_ref[3];

  wbc_matmul(&p->blas, VIEW(p->Jr[1], n, 1), VIEW(ws->full, nu, 1), rt1, nu, 1, 3, n, nu);
  wbc_step_turn_error(&p->blas, p->turn[1], p->tquat[1], te);
  wbc_step_stage1_turn(p->tquat[1], p->turn[1], tref);
  wbc_step_turn_error(&p->blas, tref, p->tquat[1], te_ref);
  for (int j = 0; j < (3 * nu); j++)
  {
    rt1[j] = w_t * rt1[j];
    sc[j] = ws->sumf[j] / p->mass;
  }
  for (int i = 0; i < 3; i++)
  {
    const double wy = (i == 1) ? p->tw[1][1] : 0.0;

    dc[i] = (w_t * share) * ((p->turn_kd[0] * (te[i] - te_ref[i])) - (p->turn_kd[1] * wy));
  }
  (void)memcpy(H2, ws->H0, (size_t)nu * (size_t)nu * sizeof(double));
  wbc_matmul(&p->blas, VIEW(rt1, 1, nu), VIEW(dc, 1, 0), dc_g, 1, 0, nu, 3, 1);
  for (int j = 0; j < nu; j++)
  {
    const double anchor = (kg * kg) * (ws->part[j] * ws->part[j]);

    H2[(j * nu) + j] = H2[(j * nu) + j] + anchor;
  }
  wbc_matmul(&p->blas, VIEW(sc, nu, 1), VIEW(ws->whole, 1, 0), ac, 1, 0, 3, nu, 1);
}

/** Upright trunk yaw solved in the primary 3D CoM force null space (`machine.stack.within.trunk_step`). */
static int step_trunk_null(wbc_step_t *p, const wbc_step_ws_t *ws, wbc_geo_t *geo, const double stance[2],
                           const double *want, double grounded, const double *felt, double s0,
                           const double *qdd1_raw, double *ptau)
{
  const int    nu = p->nu0 + (3 * p->nc);
  const double w_t = p->w_turn * ((p->nturns > 0) ? 1.0 : 0.0);
  const double share = (1.0 - p->sat) * grounded;
  const bool   asked = (p->nturns > 1) && (w_t > 0.0) && (share > 0.0);
  double      *rt1 = ws->rest;
  double      *H2 = &rt1[3 * nu];
  double      *dc_g = &H2[nu * nu];
  double      *sc = &dc_g[nu];
  double      *u2 = &sc[3 * nu];
  double       dc[3];
  double       ac[3];
  int          bad = 0;

  if (asked)
  {
    trunk_null_laid(p, ws, w_t, share, dc, rt1, H2, dc_g, sc, ac);
    bad = wbc_within_com(p, geo, H2, dc_g, ws->whole, sc, ac, ws->S, ws->r, felt, u2, &u2[nu]);
  }
  if (asked && (bad == 0))
  {
    bad = step_trunk_apply(p, ws, stance, want, rt1, H2, dc[1], w_t, s0, qdd1_raw, u2, ptau, ws->rest);
  }
  return bad;
}

/** Write final soles, CoPs, drive loads/torques, and accelerations to `p`. */
static void step_write_out(wbc_step_t *p, const wbc_step_ws_t *ws, const double stance[2], const double *lo,
                           const double *hi, const double *ptau, double scale)
{
  const int nd = p->nd;
  double    pclamp[WBC_STEP_D];

  (void)memcpy(&p->soles[0][0], ws->u, (size_t)12 * sizeof(double));
  p->scale = scale;
  p->cop_n = 0;
  for (int k = 0; k < 2; k++)
  {
    double wk[6];
    double ml[3];

    for (int j = 0; j < 6; j++)
    {
      wk[j] = stance[k] * ws->u[(6 * k) + j];
    }
    p->bears[k] = wk[4];
    if (p->stance[k] != 0)
    {
      const int at_ = p->cop_n;

      p->cop_n++;
      wbc_matmul(&p->blas, VIEW(p->R[k], 1, 3), VIEW(wk, 1, 0), ml, 1, 0, 3, 3, 1);
      const bool   bears = wk[4] > 1e-6;
      const double fy = bears ? wk[4] : 1.0;

      p->cop_none[at_] = bears ? 0 : 1;
      p->cop[at_][0] = bears ? (ml[2] / fy) : 0.0;
      p->cop[at_][1] = bears ? ((-ml[0]) / fy) : 0.0;
    }
  }
  wbc_step_paired_limit(nd, p->npairs, p->pairs, p->kt, p->clamp, pclamp);
  for (int i = 0; i < nd; i++)
  {
    p->over[i] = ((fabs(ws->tau[i]) > (p->clamp[i] * (1.0 + 1e-6))) || (fabs(ptau[i]) > (pclamp[i] * (1.0 + 1e-6)))) ? 1 : 0;
    p->load[i] = npmax(fabs(ws->tau[i]) / p->clamp[i], fabs(ptau[i]) / pclamp[i]);
    p->tau[i] = clipped(ws->carried[i], lo[i], hi[i]);
  }
  for (int q = 0; q < p->npairs; q++)
  {
    const int a = p->pairs[q][0];
    const int b = p->pairs[q][1];
    const int either = ((p->over[a] != 0) || (p->over[b] != 0)) ? 1 : 0;

    p->over[b] = either;
    p->over[a] = either;
  }
  (void)memcpy(p->qacc, ws->qdd, (size_t)p->n * sizeof(double));
  for (int q = 0; q < p->nc; q++)
  {
    (void)memcpy(p->forces[q], &ws->u[p->nu0 + (3 * q)], 3U * sizeof(double));
  }
}

/** Check joint limits, shrink if overloaded, solve CoM-null trunk turn, and commit step outputs. */
static int step_finish(wbc_step_t *p, const wbc_step_ws_t *ws, wbc_geo_t *geo, const double stance[2],
                       const double *want, double grounded, const double *felt, int at)
{
  const int nd = p->nd;
  const int nu = p->nu0 + (3 * p->nc);
  double    lo[WBC_STEP_D];
  double    hi[WBC_STEP_D];
  double    nlimit[WBC_STEP_D];
  double    plim[WBC_STEP_D];
  double    nplim[WBC_STEP_D];
  double    ptau[WBC_STEP_D];
  double    qdd1_raw[WBC_STEP_N];
  double    scale = 1.0;
  double    s0 = 1.0;
  int       any_over = 0;
  int       bad = 0;

  for (int i = 0; i < nd; i++)
  {
    ws->limit[i] = ((p->wep != 0) ? p->wep_nm[i] : p->clamp[i]) * p->derate[i];
    nlimit[i] = -ws->limit[i];
    lo[i] = npmax(-ws->limit[i], p->lo[i]);
    hi[i] = npmin(ws->limit[i], p->hi[i]);
  }
  wbc_step_paired_limit(nd, p->npairs, p->pairs, p->kt, ws->limit, plim);
  torques(p, ws->full, ws->full0, stance, ws->whole, 1.0, nu, ws->tau, ws->qdd, ws->rest);
  (void)memcpy(qdd1_raw, ws->qdd, (size_t)p->n * sizeof(double));
  wbc_step_paired(nd, p->npairs, p->pairs, p->kt, ws->tau, ptau);
  for (int i = 0; i < nd; i++)
  {
    nplim[i] = -plim[i];
    any_over = ((any_over != 0) || (fabs(ws->tau[i]) > ws->limit[i]) || (fabs(ptau[i]) > plim[i])) ? 1 : 0;
  }
  if (any_over != 0)
  {
    bad = step_shrink(p, ws, geo, stance, felt, at, nlimit, plim, nplim, ptau, &scale, &s0);
  }
  else
  {
    (void)memcpy(ws->u, ws->whole, (size_t)nu * sizeof(double));
    (void)memcpy(ws->carried, ws->tau, (size_t)nd * sizeof(double));
  }
  if (bad == 0)
  {
    bad = step_trunk_null(p, ws, geo, stance, want, grounded, felt, s0, qdd1_raw, ptau);
  }
  if (bad == 0)
  {
    step_write_out(p, ws, stance, lo, hi, ptau, scale);
  }
  return bad;
}

/** The step on `p`'s laid, sensed and asked (wbc_step); 1 past WBC_STEP_C contacts or where a solve has none. */
static int stepped(wbc_step_t *p)
{
  const int     nu = p->nu0 + (3 * p->nc);
  wbc_step_ws_t ws;
  double        stance[2];
  double        asked[2];
  double        want[WBC_STEP_D] = {0};
  double        slips[3 * WBC_STEP_C];
  double        caps[WBC_STEP_C];
  double        borne[3] = {0};
  double        felt[WBC_STEP_C];
  double        grounded;
  wbc_geo_t     geo;
  int           mark[WBC_STEP_GROUPS + 1];
  int           bad;

  stance[0] = (p->stance[0] != 0) ? 1.0 : 0.0;
  stance[1] = (p->stance[1] != 0) ? 1.0 : 0.0;
  grounded = pymax(npmax(stance[0], stance[1]), (p->nc > 0) ? 1.0 : 0.0);
  for (int i = 0; i < p->nd; i++)
  {
    want[i] = (p->posture_kd[0] * (p->posture[i] - p->q[i])) - (p->posture_kd[1] * p->v[p->act[i]]);
  }
  carve_step_ws(p, &ws);
  bad = wbc_step_rows(p, &ws, stance, grounded, want, asked, felt, slips, caps, borne, mark);
  if (bad == 0)
  {
    geo_laid(p, &geo, nu, stance, ws.about, ws.sumf, ws.moment, ws.part, ws.row, ws.full, ws.swung, ws.spare,
             ws.kin, ws.FM, caps, slips, grounded);
    for (int j = 0; j < nu; j++)
    {
      ws.row[j] = ws.sumf[nu + j] / p->mass;
    }
    wbc_matmul(&p->blas, VIEW(ws.R0, 1, nu), VIEW(ws.rhs, 1, 0), ws.g0, 1, 0, nu, mark[WBC_STEP_GROUPS], 1);
    bad = wbc_within(p, &geo, ws.H0, ws.g0, ws.S, ws.r, felt, p->com_acc[1] - p->height_band,
                     p->com_acc[1] + p->height_band, ws.whole, ws.u, ws.rest);
  }
  if (bad == 0)
  {
    step_residuals(p, &ws, mark);
    bad = step_finish(p, &ws, &geo, stance, want, grounded, felt, mark[WBC_STEP_GROUPS]);
  }
  return bad;
}

int wbc_step(wbc_step_t *p)
{
  return stepped(p);
}
