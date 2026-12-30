/** wbc_shrunk.c - what the step without an active set (wbc_wrench.c) hands out: every
    acceleration and the drives' torques at its unknowns; an ask the drives cannot carry shrunk
    as one toward nothing asked, as far as brings every torque within its clamp
    (machine.stack.shrunk). */
#include "wbc.h"
#include "wbc_solve.h"

#include <math.h>
#include <string.h>

#define NU WBC_U

/** A single acceleration `dof` as a row over the unknowns, and what is left of it (`over` on e_dof). */
double wbc_wrench_dof(const wbc_wrench_t *restrict w, int dof, double row[restrict NU])
{
  const double *restrict td = w->t[dof];
  const double *restrict ed = w->e[dof];
  double                 rest = 0.0 + w->t0[dof];

  (void)memset(row, 0, (uint32_t)NU * sizeof(double));
  for (int c = w->reach[dof][0]; c < w->reach[dof][1]; c++)
  {
    row[c] = 0.0 + ed[c];
  }
  for (int i = 0; i < 6; i++)
  {
    const double rti = 0.0 + td[i];

    rest += rti * w->p0[i];
    if (rti != 0.0)
    {
      for (int c = 0; c < NU; c++)
      {
        row[c] += rti * w->p[i][c];
      }
    }
  }
  return rest;
}

/** Every acceleration at the unknowns x: the pelvis's six by p, then udot = t base + e x + t0. */
void wbc_wrench_motion(const wbc_wrench_t *w, const double x[NU], double udot[WBC_N])
{
  double d[6];

  for (int i = 0; i < 6; i++)
  {
    d[i] = w->p0[i];
    for (int c = 0; c < NU; c++)
    {
      d[i] += w->p[i][c] * x[c];
    }
  }
  for (int n = 0; n < WBC_N; n++)
  {
    double v = w->t0[n];

    for (int i = 0; i < 6; i++)
    {
      v += w->t[n][i] * d[i];
    }
    for (int c = w->reach[n][0]; c < w->reach[n][1]; c++)
    {
      v += w->e[n][c] * x[c];
    }
    udot[n] = v;
  }
}

/** The drives' torques at the unknowns x and the accelerations udot they give: M udot + h less
    what the floor gives through the standing soles. */
void wbc_wrench_torques(const wbc_body_t *b, const wbc_wrench_t *w, const double stance[2],
                        const double x[NU], const double udot[WBC_N], double tau[WBC_DRIVEN])
{
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int dof = 5 + wbc_driven[j];
    double    v = b->h[dof];

    for (int n = 0; n < WBC_N; n++)
    {
      v += b->m[dof][n] * udot[n];
    }
    for (int k = 0; k < 2; k++)
    {
      for (int i = 0; i < 6; i++)
      {
        v -= w->jsole[k][i][dof] * (stance[k] * x[(6 * k) + i]);
      }
    }
    tau[j] = v;
  }
}

/** How far from tau0, the torques with nothing asked, toward tau, the ask's, every drive stays
    within its bounds [lo, hi] (0 within them): the largest s in [0, 1] with every tau0 + s (tau -
    tau0) within them, each drive's in closed form, the least of them; 0 where none is. */
double wbc_shrunk(const double tau[WBC_DRIVEN], const double tau0[WBC_DRIVEN], const double lo[WBC_DRIVEN],
                  const double hi[WBC_DRIVEN])
{
  double s = 1.0;

  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const double t0 = ((tau0[j] >= lo[j]) && (tau0[j] <= hi[j])) ? tau0[j] : 0.0;
    const double d = tau[j] - t0;
    double       sj;

    if (d == 0.0)
    {
      sj = ((tau[j] >= lo[j]) && (tau[j] <= hi[j])) ? 1.0 : 0.0;
    }
    else
    {
      const double leaves = ((d > 0.0) ? (hi[j] - t0) : (lo[j] - t0)) / d;
      const double enters = ((d > 0.0) ? (lo[j] - t0) : (hi[j] - t0)) / d;

      sj = (leaves < 1.0) ? leaves : 1.0;
      sj = (sj >= ((enters > 0.0) ? enters : 0.0)) ? sj : 0.0;
    }
    s = (sj < s) ? sj : s;
  }
  return (s < 0.0) ? 0.0 : s;
}

static void drive_of_link(int map[WBC_LINKS])
{
  for (int i = 0; i < WBC_LINKS; i++)
  {
    map[i] = -1;
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    map[wbc_driven[j]] = j;
  }
}

/** Each drive's load as its boards carry it: a joint's own torque (N m), or a parallel pair's two
    motor currents (A) as common plus or less differential (machine.stack.shrunk.paired). */
static void paired_vec(const double tau[WBC_DRIVEN], const int map[WBC_LINKS], double out[WBC_DRIVEN])
{
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    out[j] = tau[j];
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int pair = wbc_pair[wbc_driven[j]];

    if (pair > 0)
    {
      const int o = map[pair - 1];

      if (o >= 0)
      {
        const double a = tau[j] / wbc_kt[wbc_driven[j]];
        const double c = tau[o] / wbc_kt[wbc_driven[o]];

        out[j] = a + c;
        out[o] = a - c;
      }
    }
  }
}

/** Each drive's ceiling matching paired_vec: its torque limit (N m), or a parallel pair's symmetric
    per-motor current ceiling (A) from its drives' limits (machine.stack.shrunk.paired_limit). */
static void paired_lim(const double limit[WBC_DRIVEN], const int map[WBC_LINKS], double out[WBC_DRIVEN])
{
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    out[j] = limit[j];
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int pair = wbc_pair[wbc_driven[j]];

    if (pair > 0)
    {
      const int o = map[pair - 1];

      if (o >= 0)
      {
        const double tp = limit[j] / wbc_kt[wbc_driven[j]];
        const double tr = limit[o] / wbc_kt[wbc_driven[o]];
        const double top = ((tp > 0.0) && (tr > 0.0)) ? ((tp > tr) ? tp : tr) : 0.0;

        out[o] = top;
        out[j] = top;
      }
    }
  }
}

/** Each drive's clamp, its limit as the ask derates it (its peak under war emergency power), the limit's
    negative, and its bounds: within its limit and the ask's own. */
static inline void limits_of(const wbc_ask_t *restrict ask, double *restrict clamps, double *restrict limit,
                             double *restrict nlimit, double *restrict lo, double *restrict hi)
{
  const int wep = ask->wep;

  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const double clamp = wbc_clamp[wbc_driven[j]];
    const double peak = wbc_peak[wbc_driven[j]];
    const double lim = (((wep != 0) && (peak > clamp)) ? peak : clamp) * ask->derate[j];

    clamps[j] = clamp;
    limit[j] = lim;
    nlimit[j] = -lim;
    lo[j] = ((-lim) > ask->lo[j]) ? (-lim) : ask->lo[j];
    hi[j] = (lim < ask->hi[j]) ? lim : ask->hi[j];
  }
}

/** Whether a drive is past its limit, or a pair past its current's, both with the ask and with nothing asked. */
static int both_past(const double tau[WBC_DRIVEN], const double ptau[WBC_DRIVEN], const double tau0[WBC_DRIVEN],
                     const double ptau0[WBC_DRIVEN], const double limit[WBC_DRIVEN], const double plim[WBC_DRIVEN])
{
  int past = 0;
  int past0 = 0;

  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    past |= ((fabs(tau[j]) > limit[j]) || (fabs(ptau[j]) > plim[j])) ? 1 : 0;
    past0 |= ((fabs(tau0[j]) > limit[j]) || (fabs(ptau0[j]) > plim[j])) ? 1 : 0;
  }
  return (past && past0) ? 1 : 0;
}

/** The drives' torques carried with the gravity and bias shrunk by `s0` too, where it is shrunk. */
static inline void unbiased(const wbc_body_t *restrict b, double s0, double *restrict carried)
{
  if (s0 < 1.0)
  {
    const double ds = s0 - 1.0;

    for (int j = 0; j < WBC_DRIVEN; j++)
    {
      carried[j] += ds * b->h[5 + wbc_driven[j]];
    }
  }
}

typedef struct
{
  double at[NU];
  double tau[WBC_DRIVEN];
  double tau0[WBC_DRIVEN];
  double carried[WBC_DRIVEN];
  double limit[WBC_DRIVEN];
  double nlimit[WBC_DRIVEN];
  double clamps[WBC_DRIVEN];
  double plim[WBC_DRIVEN];
  double nplim[WBC_DRIVEN];
  double pclamp[WBC_DRIVEN];
  double ptau[WBC_DRIVEN];
  double ptau0[WBC_DRIVEN];
  double lo[WBC_DRIVEN];
  double hi[WBC_DRIVEN];
  double t1[WBC_DRIVEN];
  double pt1[WBC_DRIVEN];
  double z0[WBC_DRIVEN];
  int    map[WBC_LINKS];
} shrunk_ws_t;

static void shrunk_prep(const wbc_body_t *restrict b, const wbc_wrench_t *restrict w, const wbc_ask_t *restrict ask,
                        const double *restrict stance, const double *restrict whole, const double *restrict stood,
                        wbc_out_t *restrict out, shrunk_ws_t *restrict ws)
{
  drive_of_link(ws->map);
  wbc_wrench_motion(w, whole, out->udot);
  wbc_wrench_torques(b, w, stance, whole, out->udot, ws->tau);
  wbc_wrench_motion(w, stood, out->udot);
  wbc_wrench_torques(b, w, stance, stood, out->udot, ws->tau0);
  limits_of(ask, ws->clamps, ws->limit, ws->nlimit, ws->lo, ws->hi);
  paired_lim(ws->limit, ws->map, ws->plim);
  paired_lim(ws->clamps, ws->map, ws->pclamp);
  paired_vec(ws->tau, ws->map, ws->ptau);
  paired_vec(ws->tau0, ws->map, ws->ptau0);
}

static void shrunk_share_over(wbc_out_t *out, const int map[WBC_LINKS])
{
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int pair = wbc_pair[wbc_driven[j]];

    if (pair > 0)
    {
      const int o = map[pair - 1];

      if (o >= 0)
      {
        const int both = ((out->over[j] != 0) || (out->over[o] != 0)) ? 1 : 0;

        out->over[o] = both;
        out->over[j] = both;
      }
    }
  }
}

static double shrunk_ratio(const double a[WBC_DRIVEN], const double b[WBC_DRIVEN],
                           const double lo[WBC_DRIVEN], const double hi[WBC_DRIVEN],
                           const double pa[WBC_DRIVEN], const double pb[WBC_DRIVEN],
                           const double plo[WBC_DRIVEN], const double phi[WBC_DRIVEN])
{
  const double s_j = wbc_shrunk(a, b, lo, hi);
  const double s_m = wbc_shrunk(pa, pb, plo, phi);

  return (s_m < s_j) ? s_m : s_j;
}

static inline void shrunk_carried(const wbc_body_t *restrict b, const wbc_wrench_t *restrict w,
                                  const double *restrict stance, double s0,
                                  shrunk_ws_t *restrict ws, wbc_out_t *restrict out)
{
  wbc_wrench_torques(b, w, stance, ws->at, out->udot, ws->carried);
  unbiased(b, s0, ws->carried);
}

/** The step's shrunk answer into `out`: the accelerations, the soles' wrenches, the drives'
    torques inside their clamps; the drives asked past their clamps and their loads the ask's,
    before it was shrunk. */
void wbc_wrench_out(const wbc_body_t *b, const wbc_wrench_t *w, const wbc_ask_t *ask,
                    const double stance[2], const double whole[NU], const double stood[NU],
                    wbc_out_t *out)
{
  shrunk_ws_t ws;
  double      s0 = 1.0;

  shrunk_prep(b, w, ask, stance, whole, stood, out, &ws);
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    ws.nplim[j] = -ws.plim[j];
  }
  double s = shrunk_ratio(ws.tau, ws.tau0, ws.nlimit, ws.limit, ws.ptau, ws.ptau0, ws.nplim, ws.plim);
  for (int c = 0; c < NU; c++)
  {
    ws.at[c] = whole[c] + (s - 1.0) * (whole[c] - stood[c]);
  }
  if (both_past(ws.tau, ws.ptau, ws.tau0, ws.ptau0, ws.limit, ws.plim) != 0)
  {
    for (int j = 0; j < WBC_DRIVEN; j++)
    {
      ws.t1[j] = ws.tau[j] + (s - 1.0) * (ws.tau[j] - ws.tau0[j]);
      ws.pt1[j] = ws.ptau[j] + (s - 1.0) * (ws.ptau[j] - ws.ptau0[j]);
      ws.z0[j] = 0.0;
    }
    s0 = shrunk_ratio(ws.t1, ws.z0, ws.nlimit, ws.limit, ws.pt1, ws.z0, ws.nplim, ws.plim);
    s *= s0;
    if (s0 < 1.0)
    {
      for (int c = 0; c < NU; c++)
      {
        ws.at[c] = s0 * ws.at[c];
      }
    }
  }
  out->alpha[0] = s;
  out->alpha[1] = s0;
  wbc_wrench_motion(w, ws.at, out->udot);
  if (s0 < 1.0)
  {
    for (int n = 0; n < WBC_N; n++)
    {
      out->udot[n] += (s0 - 1.0) * (w->t0[n] + (w->t[n][0] * w->p0[0]) + (w->t[n][1] * w->p0[1]) + (w->t[n][2] * w->p0[2])
                                    + (w->t[n][3] * w->p0[3]) + (w->t[n][4] * w->p0[4]) + (w->t[n][5] * w->p0[5]));
    }
  }
  shrunk_carried(b, w, stance, s0, &ws, out);
  for (int k = 0; k < 2; k++)
  {
    for (int i = 0; i < 6; i++)
    {
      out->wrench[k][i] = stance[k] * ws.at[(6 * k) + i];
    }
    out->bears[k] = out->wrench[k][4];
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    out->over[j] = (fabs(ws.tau[j]) > (ws.clamps[j] * (1.0 + 1e-6))) || (fabs(ws.ptau[j]) > (ws.pclamp[j] * (1.0 + 1e-6)));
    out->load[j] = ((fabs(ws.ptau[j]) / ws.pclamp[j]) > (fabs(ws.tau[j]) / ws.clamps[j]))
                   ? (fabs(ws.ptau[j]) / ws.pclamp[j]) : (fabs(ws.tau[j]) / ws.clamps[j]);
    out->tau[j] = (ws.carried[j] < ws.lo[j]) ? ws.lo[j] : ((ws.carried[j] > ws.hi[j]) ? ws.hi[j] : ws.carried[j]);
  }
  shrunk_share_over(out, ws.map);
}

/** Project `x = K^-1 gk` onto exact 3D CoM acceleration `ac` using `w->k` (factored `K`). */
int wbc_wrench_eq(wbc_wrench_t *w, const double stance[2], const double ac[3], double x[NU])
{
  const double sc0 = stance[0] / wbc_total_mass;
  const double sc1 = stance[1] / wbc_total_mass;
  double       sw[3][3];
  double       rhs[3];
  double       lam[3];
  int          ok;

  for (int a = 0; a < 3; a++)
  {
    (void)memset(w->eq_row, 0, sizeof(w->eq_row));
    w->eq_row[3 + a] = sc0;
    w->eq_row[9 + a] = sc1;
    wbc_chol_solve(NU, NU, &w->k[0][0], w->eq_row, w->wc[a]);
  }
  for (int a = 0; a < 3; a++)
  {
    for (int b = 0; b < 3; b++)
    {
      sw[a][b] = ((sc0 * w->wc[b][3 + a]) + (sc1 * w->wc[b][9 + a])) + ((a == b) ? 1e-15 : 0.0);
    }
    rhs[a] = ((sc0 * x[3 + a]) + (sc1 * x[9 + a])) - ac[a];
  }
  ok = wbc_cholesky(3, 3, &sw[0][0]);
  if (ok != 0)
  {
    wbc_chol_solve(3, 3, &sw[0][0], rhs, lam);
    for (int c = 0; c < NU; c++)
    {
      x[c] -= ((w->wc[0][c] * lam[0]) + (w->wc[1][c] * lam[1])) + (w->wc[2][c] * lam[2]);
    }
  }
  return ok;
}

/** Write final Stage 2 torques, loads, wrenches, and accelerations into `out` reusing `ws`. */
static inline void shrunk_write_com(const wbc_body_t *restrict b, const wbc_wrench_t *restrict w,
                                    const double *restrict stance, double s_rel, double s0,
                                    shrunk_ws_t *restrict ws, wbc_out_t *restrict out)
{
  for (int n = 0; n < WBC_N; n++)
  {
    out->udot[n] = w->ud1[n] + w->d_ud[n];
  }
  wbc_wrench_torques(b, w, stance, w->u2, out->udot, ws->tau);
  paired_vec(ws->tau, ws->map, ws->ptau);
  for (int n = 0; n < WBC_N; n++)
  {
    const double u_s = w->ud1[n] + ((s_rel - 1.0) * (w->ud1[n] - w->ud0[n]));

    out->udot[n] = ((s0 < 1.0) ? (s0 * u_s) : u_s) + w->d_ud[n];
  }
  shrunk_carried(b, w, stance, s0, ws, out);
  for (int k = 0; k < 2; k++)
  {
    for (int i = 0; i < 6; i++)
    {
      out->wrench[k][i] = stance[k] * ws->at[(6 * k) + i];
    }
    out->bears[k] = out->wrench[k][4];
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int    ov_j = (fabs(ws->tau[j]) > (ws->clamps[j] * (1.0 + 1e-6))) ? 1 : 0;
    const int    ov_m = (fabs(ws->ptau[j]) > (ws->pclamp[j] * (1.0 + 1e-6))) ? 1 : 0;
    const double ld_j = fabs(ws->tau[j]) / ws->clamps[j];
    const double ld_m = fabs(ws->ptau[j]) / ws->pclamp[j];

    out->over[j] = (ov_j != 0) ? 1 : ov_m;
    out->load[j] = (ld_m > ld_j) ? ld_m : ld_j;
    out->tau[j] = (ws->carried[j] < ws->lo[j]) ? ws->lo[j]
                  : ((ws->carried[j] > ws->hi[j]) ? ws->hi[j] : ws->carried[j]);
  }
  shrunk_share_over(out, ws->map);
}

void wbc_wrench_out_com(const wbc_body_t *b, const wbc_wrench_t *w, const wbc_ask_t *ask,
                        const double stance[2], const double whole[NU], const double stood[NU],
                        wbc_out_t *out)
{
  shrunk_ws_t ws;
  double      s_rel;
  double      s;
  double      s0 = 1.0;

  drive_of_link(ws.map);
  wbc_wrench_torques(b, w, stance, whole, w->ud1, ws.tau);
  wbc_wrench_torques(b, w, stance, stood, w->ud0, ws.tau0);
  limits_of(ask, ws.clamps, ws.limit, ws.nlimit, ws.lo, ws.hi);
  paired_lim(ws.limit, ws.map, ws.plim);
  paired_lim(ws.clamps, ws.map, ws.pclamp);
  paired_vec(ws.tau, ws.map, ws.ptau);
  paired_vec(ws.tau0, ws.map, ws.ptau0);
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    ws.nplim[j] = -ws.plim[j];
  }
  s_rel = shrunk_ratio(ws.tau, ws.tau0, ws.nlimit, ws.limit, ws.ptau, ws.ptau0, ws.nplim, ws.plim);
  s = s_rel;
  for (int c = 0; c < NU; c++)
  {
    ws.at[c] = whole[c] + ((s_rel - 1.0) * (whole[c] - stood[c]));
  }
  if (both_past(ws.tau, ws.ptau, ws.tau0, ws.ptau0, ws.limit, ws.plim) != 0)
  {
    for (int j = 0; j < WBC_DRIVEN; j++)
    {
      ws.t1[j] = ws.tau[j] + ((s_rel - 1.0) * (ws.tau[j] - ws.tau0[j]));
      ws.pt1[j] = ws.ptau[j] + ((s_rel - 1.0) * (ws.ptau[j] - ws.ptau0[j]));
      ws.z0[j] = 0.0;
    }
    s0 = shrunk_ratio(ws.t1, ws.z0, ws.nlimit, ws.limit, ws.pt1, ws.z0, ws.nplim, ws.plim);
    s *= s0;
    if (s0 < 1.0)
    {
      for (int c = 0; c < NU; c++)
      {
        ws.at[c] = s0 * ws.at[c];
      }
    }
  }
  for (int c = 0; c < NU; c++)
  {
    ws.at[c] += w->du[c];
  }
  out->alpha[0] = s;
  out->alpha[1] = s0;
  shrunk_write_com(b, w, stance, s_rel, s0, &ws, out);
}

/** One CoM-invariant clipping round (`machine.stack.clipped._round_com`). */
static int solve_round_com(const wbc_body_t *restrict b, wbc_wrench_t *restrict w, const wbc_ask_t *restrict ask,
                           const double *restrict stance, const double ac[3], const double *restrict g,
                           const double *restrict part, const double *restrict u1, int round,
                           double *restrict clipped_out, int *restrict ok)
{
  double x[NU];
  double clipped = 0.0;

  if (round == 0)
  {
    (void)memcpy(w->k, w->h_fac, sizeof(w->k));
    (void)memcpy(x, w->com_u0, sizeof(x));
    *ok = wbc_wrench_eq(w, stance, ac, x);
  }
  else
  {
    *ok = wbc_wrench_pinned(w, g, part, w->com_pin, w->u2, x);
    if (*ok != 0)
    {
      *ok = wbc_wrench_eq(w, stance, ac, x);
    }
  }
  if (*ok != 0)
  {
    const double alpha = wbc_cone_alpha(ask, stance, u1, x);

    (void)memcpy(w->u2, x, sizeof(x));
    if (alpha < 1.0)
    {
      for (int k = 0; k < 2; k++)
      {
        const int on = (stance[k] > 0.0) ? 1 : 0;

        for (int i = 0; i < 3; i++)
        {
          const int idx = (6 * k) + 3 + i;

          w->u2[idx] = (on != 0) ? (u1[idx] + (alpha * (w->u2[idx] - u1[idx]))) : w->u2[idx];
        }
      }
    }
    wbc_cone_moments(b, w, ask, stance, w->u2);
    for (int c = 0; c < NU; c++)
    {
      w->com_way[c] = (fabs(w->u2[c] - x[c]) > 1e-9) ? 1.0 : 0.0;
    }
    for (int c = 0; c < 12; c += 3)
    {
      const double pair = (w->com_way[c] > w->com_way[c + 2]) ? w->com_way[c] : w->com_way[c + 2];

      w->com_way[c] = pair;
      w->com_way[c + 2] = pair;
    }
    for (int c = 0; c < NU; c++)
    {
      w->com_pin[c] = (w->com_way[c] > w->com_pin[c]) ? w->com_way[c] : w->com_pin[c];
      clipped += w->com_pin[c];
    }
    *clipped_out = clipped;
  }
  return ((*ok == 0) || (clipped == 0.0)) ? 1 : 0;
}

/** Clipping rounds holding 3D CoM acceleration `ac` into `w->u2` (`machine.stack.clipped.solve_com`). */
static int solved_com(const wbc_body_t *restrict b, wbc_wrench_t *restrict w, const wbc_ask_t *restrict ask,
                      const double *restrict stance, const double ac[3], const double *restrict dc_g,
                      const double *restrict g, const double *restrict part, const double *restrict own,
                      const double mbt[6][6], const double *restrict u1)
{
  double clipped = 0.0;
  int    ok = 1;

  (void)memcpy(w->k, w->h_fac, sizeof(w->k));
  wbc_chol_solve(NU, NU, &w->k[0][0], dc_g, w->com_u0);
  for (int c = 0; c < NU; c++)
  {
    w->com_u0[c] += u1[c];
  }
  if (ask->strides >= 1.0)
  {
    ok = wbc_cone_taken_com(b, w, ask, stance, ac, mbt, own, w->com_u0, u1, w->u2);
  }
  else
  {
    (void)memset(w->com_pin, 0, sizeof(w->com_pin));
    (void)memcpy(w->u2, u1, sizeof(w->u2));
    for (int round = 0; (ok != 0) && (round < WBC_ROUNDS); round++)
    {
      if (solve_round_com(b, w, ask, stance, ac, g, part, u1, round, &clipped, &ok) != 0)
      {
        break;
      }
    }
    if ((ok != 0) && (ask->strides > 0.0) && (clipped > 0.0))
    {
      ok = wbc_cone_taken_com(b, w, ask, stance, ac, mbt, own, w->com_u0, u1, w->com_way);
      if (ok != 0)
      {
        for (int c = 0; c < NU; c++)
        {
          w->u2[c] += ask->strides * (w->com_way[c] - w->u2[c]);
        }
      }
    }
  }
  return ok;
}

int wbc_wrench_trunk(const wbc_body_t *b, wbc_wrench_t *w, const wbc_ask_t *ask,
                     const double stance[2], double wt1, const double part[NU],
                     const double own[NU], const double mbt[6][6], const double whole[NU])
{
  int done_com = 0;

  if (wt1 > 0.0)
  {
    const double ww = wt1 * wt1;
    const double mass = wbc_total_mass;
    const double kg = wbc_loop[WBC_LOOP_W_KEEP] * (-wbc_gravity[1]);
    const double kg2 = kg * kg;
    double       dc_g[NU];
    double       ac[3];

    for (int k = 0; k < 3; k++)
    {
      ac[k] = ((stance[0] * whole[3 + k]) + (stance[1] * whole[9 + k])) / mass;
    }
    for (int i = 0; i < NU; i++)
    {
      const double anchor = kg2 * (part[i] * part[i]);

      w->h[i][i] += anchor;
      dc_g[i] = (((ww * w->r_t1[0][i]) * w->dc_t1[0])
               + ((ww * w->r_t1[1][i]) * w->dc_t1[1]))
               + ((ww * w->r_t1[2][i]) * w->dc_t1[2]);
    }
    for (int i = 0; i < NU; i++)
    {
      double hv = dc_g[i];

      for (int j = 0; j < NU; j++)
      {
        const double hij = (j <= i) ? w->h[i][j] : w->h[j][i];

        hv += hij * whole[j];
      }
      w->g2[i] = hv;
    }
    (void)memcpy(w->h_fac, w->h, sizeof(w->h_fac));
    if ((wbc_cholesky(NU, NU, &w->h_fac[0][0]) != 0)
        && (solved_com(b, w, ask, stance, ac, dc_g, w->g2, part, own, mbt, whole) != 0))
    {
      const int    cc = WBC_CHEST_COL;
      const double ry_cc = wt1 * w->r_t1[1][cc];

      wbc_wrench_motion(w, whole, w->ud1);
      wbc_wrench_motion(w, w->stood, w->ud0);
      for (int j = 0; j < NU; j++)
      {
        w->du[j] = w->u2[j] - whole[j];
      }
      w->h_cc_base = w->h[cc][cc] - (ry_cc * ry_cc);
      done_com = 1;
    }
  }
  return done_com;
}

void wbc_wrench_trunk_polish(wbc_wrench_t *w, const double row2[NU], double wt1)
{
  const int    cc = WBC_CHEST_COL;
  const double ry2_cc = wt1 * row2[cc];
  const double dc_y = wt1 * w->dc_t1[1];
  double       ry2_du = 0.0;
  double       d[6];

  for (int j = 0; j < NU; j++)
  {
    ry2_du += (wt1 * row2[j]) * w->du[j];
  }
  w->du[cc] += (ry2_cc * (dc_y - ry2_du)) / (w->h_cc_base + (ry2_cc * ry2_cc));
  for (int c = 0; c < NU; c++)
  {
    w->u2[c] = w->whole[c] + w->du[c];
  }
  for (int i = 0; i < 6; i++)
  {
    double v = 0.0;

    for (int c = 0; c < NU; c++)
    {
      v += w->p[i][c] * w->du[c];
    }
    d[i] = v;
  }
  for (int n = 0; n < WBC_N; n++)
  {
    double v = 0.0;

    for (int i = 0; i < 6; i++)
    {
      v += w->t[n][i] * d[i];
    }
    for (int c = w->reach[n][0]; c < w->reach[n][1]; c++)
    {
      v += w->e[n][c] * w->du[c];
    }
    w->d_ud[n] = v;
  }
}
