/** wbc_solve_dual.c - a level's dual active set (Goldfarb and Idnani), its bounds in the reduced coordinates of the levels
    above (wbc_solve_level.c). */
#include "wbc_solve_dual.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

/** The active set: at most MAXIT steps a level a tick; a bound over by more than TOL is broken,
    a dual under TOL is spent. */
#define MAXIT 160
#define TOL   1e-7

/** What a primal-dual step comes to. */
typedef enum
{
  DUAL_STUCK, /**< the bound lies in the span of those held and no dual can be spent: it cannot be met */
  DUAL_ALONE, /**< in their span: the duals alone move, until one is spent and its bound leaves */
  DUAL_PART,  /**< a dual is spent before the bound is met: its bound leaves, the step goes on */
  DUAL_FULL   /**< the bound is met: held from here on */
} dual_move_t;

/** Bound i in the reduced coordinates, g y <= h with h what the variables so far (`sum`)
    leave; 0 where this level cannot move it (its reduced row all but zero). */
static int reduced(const wbc_stack_t *restrict s, int i, int m, const double *restrict sum, double *restrict g,
                   double *restrict h)
{
  double got = 0.0;
  double nrm = 0.0;

  (void)memset(g, 0, (size_t)m * sizeof(double));
  for (int w = 0; w < (WBC_V); w++)
  {
    const double gw = s->ga[i][w];

    if (gw != 0.0)
    {
      const double *restrict zw = s->zb[w];

      for (int c = 0; c < m; c++)
      {
        g[c] += gw * zw[c];
      }
    }
  }
  for (int c = 0; c < m; c++)
  {
    nrm += g[c] * g[c];
  }
  for (int w = 0; w < (WBC_V); w++)
  {
    got += s->ga[i][w] * sum[w];
  }
  *h = s->gh[i] - got;
  return (nrm >= 1e-12) ? 1 : 0;
}

/** The pending bound (gp, hp) into the set with v = K^-1 g and its dual; S grown by it. */
static void set_add(wbc_stack_t *s, int level, int i, int m, const double *vi, double dual)
{
  const int k = s->wn[level];

  s->gfixed[i] |= 1;
  s->wset[level][k] = i;
  (void)memcpy(s->vw[k], vi, sizeof(s->vw[k]));
  (void)memcpy(s->gs[k], s->gp, sizeof(s->gs[k]));
  s->hs[k] = s->hp;
  s->ud[k] = dual;
  for (int j = 0; j <= k; j++)
  {
    const double v = wbc_level_dot(s->gs[j], vi, m);

    s->sm[k][j] = v;
    s->sm[j][k] = v;
  }
  s->wn[level]++;
}

/** The bound at place drop_idx out of the set: the last takes its place. */
static void set_drop(wbc_stack_t *restrict s, int level, int drop_idx, int *restrict sfac_n)
{
  const int k = s->wn[level] - 1;

  s->gfixed[s->wset[level][drop_idx]] &= ~1;
  if (drop_idx != k)
  {
    s->wset[level][drop_idx] = s->wset[level][k];
    (void)memcpy(s->vw[drop_idx], s->vw[k], sizeof(s->vw[drop_idx]));
    (void)memcpy(s->gs[drop_idx], s->gs[k], sizeof(s->gs[drop_idx]));
    s->hs[drop_idx] = s->hs[k];
    s->ud[drop_idx] = s->ud[k];
    for (int j = 0; j <= k; j++)
    {
      s->sm[drop_idx][j] = s->sm[k][j];
    }
    for (int j = 0; j <= k; j++)
    {
      s->sm[j][drop_idx] = s->sm[j][k];
    }
    s->sm[drop_idx][drop_idx] = s->sm[k][k];
  }
  s->wn[level] = k;
  if (drop_idx < *sfac_n)
  {
    *sfac_n = drop_idx;
  }
}

/** r = S^-1 b over the k held, factoring rows from `*sfac_n` on; 0 where S is not positive. */
static int schur_solve(wbc_stack_t *s, int k, int *sfac_n, const double *b, double *r)
{
  int ok = 1;

  for (int i = *sfac_n; i < k; i++)
  {
    double *restrict row = s->sfac[i];
    double           d = s->sm[i][i] + (1e-12 * (1.0 + s->sm[i][i]));

    for (int j = 0; j < i; j++)
    {
      const double *restrict rj = s->sfac[j];
      double                 v = s->sm[i][j];

      for (int p = 0; p < j; p++)
      {
        v -= row[p] * rj[p];
      }
      row[j] = v / rj[j];
      d -= row[j] * row[j];
    }
    if (d <= 0.0)
    {
      *sfac_n = i;
      ok = 0;
      break;
    }
    row[i] = sqrt(d);
  }
  if (ok != 0)
  {
    *sfac_n = k;
    wbc_chol_solve(k, WBC_SMALL, &s->sfac[0][0], b, r);
  }
  return ok;
}

/** The set warm from the last tick where the bounds are as many (`ineq`): v_j and S again at this pose, the point
    and the duals on it; a dual turned negative frees its bound. */
static void warmed(wbc_stack_t *restrict s, int level, int ineq, int m, const double *sum, double *vp)
{
  if (s->wsized[level] != ineq)
  {
    s->wn[level] = 0;
    s->wsized[level] = ineq;
  }
  const int k0 = s->wn[level];
  int       warm[(WBC_V)];

  (void)memcpy(warm, s->wset[level], (size_t)k0 * sizeof(int));
  s->wn[level] = 0;
  for (int j = 0; j < k0; j++)
  {
    if (reduced(s, warm[j], m, sum, s->gp, &s->hp) == 0)
    {
      s->gfixed[warm[j]] |= 2;
      continue;
    }
    if (s->wn[level] < WBC_SMALL)
    {
      wbc_chol_solve(m, (WBC_V), &s->kk[0][0], s->gp, vp);
      set_add(s, level, warm[j], m, vp, 0.0);
    }
  }
}

/** Replay the warm working set, dropping negative duals until primal and dual feasibility hold. */
void wbc_dual_warm(wbc_stack_t *restrict s, int level, int ineq, int m, const double *restrict sum,
                   const double *restrict y0, double *restrict y, double *restrict nv, double *restrict r,
                   double *restrict vp, int *restrict sfac_n)
{
  bool settled = false;

  warmed(s, level, ineq, m, sum, vp);
  for (int it = 0; (it < MAXIT) && !settled; it++)
  {
    /* what leaves the set: its last where it has no factor, else its most negative dual; -1 where none has to */
    const int k = s->wn[level];
    int       leaves = k - 1;

    for (int j = 0; j < k; j++)
    {
      nv[j] = wbc_level_dot(s->gs[j], y0, m) - s->hs[j];
    }
    if ((k > 0) && (schur_solve(s, k, sfac_n, nv, r) != 0))
    {
      double least = -TOL;

      leaves = -1;
      for (int j = 0; j < k; j++)
      {
        s->ud[j] = r[j];
        leaves = (r[j] < least) ? j : leaves;
        least = (r[j] < least) ? r[j] : least;
      }
    }
    settled = leaves < 0;
    if (!settled)
    {
      set_drop(s, level, leaves, sfac_n);
    }
  }
  const int k = settled ? s->wn[level] : 0;

  for (int c = 0; (k > 0) && (c < m); c++)
  {
    double val = y0[c];

    for (int j = 0; j < k; j++)
    {
      val -= r[j] * s->vw[j][c];
    }
    y[c] = val;
  }
}

/** Find the most violated inactive inequality in `gp = sum + Z y`, or `-1` when none exceeds TOL. */
static int next_broken(const wbc_stack_t *restrict s, int ineq, int m, const double *restrict sum,
                       const double *restrict y, double *restrict gp)
{
  double most = TOL;
  int    best = -1;

  /* The most broken bound, each checked where it is: x = sum + Z y. */
  for (int ix = 0; ix < (WBC_V); ix++)
  {
    double x = sum[ix];

    for (int c = 0; c < m; c++)
    {
      x += s->zb[ix][c] * y[c];
    }
    gp[ix] = x;
  }
  for (int i = 0; i < ineq; i++)
  {
    double val;

    if (s->gfixed[i] != 0)
    {
      continue;
    }
    val = -s->gh[i];
    for (int w = 0; w < (WBC_V); w++)
    {
      val += s->ga[i][w] * gp[w];
    }
    if (val > most)
    {
      most = val;
      best = i;
    }
  }
  return best;
}

/** Compute primal step `z = v_p - sum r_j v_j`, dual direction `r`, and dual blocking step `t1`. */
static int dual_dir(wbc_stack_t *restrict s, int level, int k, int m, const double *restrict vp,
                    double *restrict nv, double *restrict r, double *restrict z, int *restrict sfac_n,
                    int *restrict drop_l, double *restrict t1_out)
{
  double t1 = 1e300;
  int    dl = -1;

  for (int j = 0; j < k; j++)
  {
    nv[j] = wbc_level_dot(s->gs[j], vp, m);
  }
  const int ok = ((k <= 0) || (schur_solve(s, k, sfac_n, nv, r) != 0)) ? 1 : 0;

  if (ok == 0)
  {
    set_drop(s, level, k - 1, sfac_n); /* the set has no factor: its last leaves */
  }
  else
  {
    for (int c = 0; c < m; c++)
    {
      double val = vp[c];

      for (int j = 0; j < k; j++)
      {
        val -= r[j] * s->vw[j][c];
      }
      z[c] = val;
    }
    for (int j = 0; j < k; j++)
    {
      const double spent = s->ud[j] / r[j];
      const bool   first = (r[j] > 1e-12) & (spent < t1);

      t1 = first ? spent : t1;
      dl = first ? j : dl;
    }
    *drop_l = dl;
    *t1_out = t1;
  }
  return ok;
}

/** The move of a step whose bound is `spanned` by those held or met at `t2`, a dual spent at `t1` (`drop_l`, -1 none). */
static dual_move_t dual_move(bool spanned, double t1, double t2, int drop_l)
{
  const dual_move_t within = (drop_l < 0) ? DUAL_STUCK : DUAL_ALONE;
  const dual_move_t past = (t2 <= t1) ? DUAL_FULL : DUAL_PART;

  return spanned ? within : past;
}

/** What the loop works on: a bound, by its index; none yet, the most broken is sought; or nothing more: all of them hold, or
    one cannot be met. */
#define DUAL_SEEKS (-1)
#define DUAL_DONE  (-2)

/** Take one primal-dual Goldfarb-Idnani step on bound `on` along `z` and `r`, adding or dropping a constraint: what the loop
    works on next. */
static int dual_step(wbc_stack_t *restrict s, int level, int k, int m, int on, double t1, int drop_l,
                     const double *restrict r, const double *restrict z, const double *restrict vp, double *restrict y,
                     int *restrict sfac_n)
{
  const double      nz = wbc_level_dot(s->gp, z, m);
  const double      viol = wbc_level_dot(s->gp, y, m) - s->hp;
  const bool        spanned = nz <= (1e-12 * wbc_level_dot(s->gp, s->gp, m));
  const double      t2 = viol / nz;
  const double      t = (spanned || (t1 < t2)) ? t1 : t2;
  const dual_move_t move = dual_move(spanned, t1, t2, drop_l);
  const int         moves = spanned ? 0 : m;

  for (int c = 0; c < moves; c++)
  {
    y[c] -= t * z[c];
  }
  if (move != DUAL_STUCK)
  {
    for (int j = 0; j < k; j++)
    {
      s->ud[j] -= t * r[j];
    }
    s->upend += t;
  }
  if ((move == DUAL_FULL) && (k < m) && (k < WBC_SMALL))
  {
    set_add(s, level, on, m, vp, s->upend);
  }
  if ((move == DUAL_ALONE) || (move == DUAL_PART))
  {
    set_drop(s, level, drop_l, sfac_n);
  }
  return (move == DUAL_FULL) ? DUAL_SEEKS : ((move == DUAL_STUCK) ? DUAL_DONE : on);
}

/** One turn of the loop on bound `on`, its way in reckoned where it is `fresh`: what the loop works on next. A bound with no
    way left to move it is fixed and another sought; without a factor the set's last has left it, and the turn is over; the
    `last` turn that leaves work undone is counted. */
static int dual_turn(wbc_stack_t *restrict s, int level, int m, const double *restrict sum, double *restrict y,
                     double *restrict vp, double *restrict nv, double *restrict r, double *restrict z,
                     int *restrict sfac_n, int on, bool fresh, bool last)
{
  const int  k = s->wn[level];
  double     t1 = 1e300;
  int        drop_l = -1;
  int        next = on;
  const bool barred = fresh ? (reduced(s, on, m, sum, s->gp, &s->hp) == 0) : false;

  if (barred)
  {
    s->gfixed[on] |= 2;
  }
  if (fresh && !barred)
  {
    wbc_chol_solve(m, (WBC_V), &s->kk[0][0], s->gp, vp);
    s->upend = 0.0;
  }
  const bool stepped = barred ? false : (dual_dir(s, level, k, m, vp, nv, r, z, sfac_n, &drop_l, &t1) != 0);

  if (stepped)
  {
    next = dual_step(s, level, k, m, on, t1, drop_l, r, z, vp, y, sfac_n);
    s->stuck += (last && (next != DUAL_DONE)) ? 1 : 0;
  }
  return barred ? DUAL_SEEKS : next;
}

/** Run the dual active-set loop until all bounds hold or MAXIT iterations complete. */
void wbc_dual_loop(wbc_stack_t *restrict s, int level, int ineq, int m, const double *restrict sum,
                   double *restrict y, double *restrict gp, double *restrict vp, double *restrict nv,
                   double *restrict r, double *restrict z, int *restrict sfac_n)
{
  int at = DUAL_SEEKS;

  /* Goldfarb and Idnani: the most broken bound in, by the largest step keeping every dual
     non-negative; a dual that would turn negative frees its bound and the step goes on; a
     bound in the span of those held moves the duals alone, and with no dual to spend it
     cannot be met at all (infeasible: the point stays). */
  for (int it = 0; (it < MAXIT) && (at != DUAL_DONE); it++)
  {
    const bool fresh = at == DUAL_SEEKS;
    const int  on = fresh ? next_broken(s, ineq, m, sum, y, gp) : at;

    s->iterations++;
    at = (on < 0) ? DUAL_DONE
                  : dual_turn(s, level, m, sum, y, vp, nv, r, z, sfac_n, on, fresh, it == (MAXIT - 1));
  }
}
