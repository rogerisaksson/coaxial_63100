/** wbc_solve_level.c - dual active-set level solve and null-space cut (wbc_solve.c). */
#include "wbc_solve.h"

#include <math.h>
#include <string.h>

/** A level's curvature damped by REG of its largest - level 0, the exact rows, by REG0 only. */
#define REG   1e-6
#define REG0  1e-10
/** The tie-break: the levels below weigh LOWER of a level's curvature over theirs in the
    directions its rows leave flat (machine.stack.qp.stack); not on level 0, the exact rows. */
#define LOWER 1e-3
/** A bound held with a dual over HOLD stays held below its level (machine.stack.qp.stack's rule):
    at 1e-7 a 38 N shove from behind felled the robot, at 1e-1 the walk fell; 1e-3 and 1e-2 hold
    both, 80 N too. */
#define HOLD  1e-2
/** The active set: at most MAXIT steps a level a tick; a bound over by more than TOL is broken,
    a dual under TOL is spent. */
#define MAXIT 160
#define TOL   1e-7

/** g . u over the first m coordinates. */
static double dot(const double *restrict g, const double *restrict u, int m)
{
  double d = 0.0;

  for (int c = 0; c < m; c++)
  {
    d += g[c] * u[c];
  }
  return d;
}

/** Project row `i` of `s->la` into `m` reduced coordinates `out`, and return `lr[i] - la[i] . sum`. */
static double project_la(const wbc_stack_t *restrict s, int i, int m, const double *restrict sum,
                         double *restrict out)
{
  double got = 0.0;

  (void)memset(out, 0, (size_t)m * sizeof(double));
  for (int w = 0; w < (WBC_V); w++)
  {
    const double lw = s->la[i][w];

    if (lw != 0.0)
    {
      const double *restrict zw = s->zb[w];

      for (int c = 0; c < m; c++)
      {
        out[c] += lw * zw[c];
      }
    }
  }
  for (int w = 0; w < (WBC_V); w++)
  {
    got += s->la[i][w] * sum[w];
  }
  return s->lr[i] - got;
}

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
    const double v = dot(s->gs[j], vi, m);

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

/** Project the current level's rows into reduced coordinates, normalizing bounds levels to unit norm. */
static void level_rows(wbc_stack_t *restrict s, int level, int rows, int m, const double *restrict sum)
{
  static const int LEVEL_UNIT[WBC_LEVELS] = {1, 1, 0, 0, 0};

  /* The rows in the reduced coordinates, ab = A Z, and their residual asks. */
  for (int i = 0; i < rows; i++)
  {
    double *restrict ab_i = s->ab[i];
    double           nrm = 0.0;

    s->rho[i] = project_la(s, i, m, sum, ab_i);
    if (LEVEL_UNIT[level] != 0)
    {
      for (int c = 0; c < m; c++)
      {
        nrm += ab_i[c] * ab_i[c];
      }
      nrm = sqrt(nrm);
      for (int c = 0; c < m; c++)
      {
        ab_i[c] = (nrm > 1e-12) ? (ab_i[c] / nrm) : 0.0;
      }
      s->rho[i] = (nrm > 1e-12) ? (s->rho[i] / nrm) : 0.0;
    }
  }
  /* A bound is reduced as it is tried (`reduced`): every bound reduced up front was the tick's
     largest cost and 89 KB of the state. One this level cannot move is the
     levels' above, found then. */
  (void)memset(s->gfixed, 0, (size_t)s->ineq * sizeof(int));
}

/** Accumulate symmetric normal matrix H = ab^T ab and linear term q = -ab^T rho; return max diagonal. */
static double level_hessian(wbc_stack_t *restrict s, int rows, int m, double *restrict q)
{
  double big = 0.0;

  for (int c = 0; c < m; c++)
  {
    q[c] = 0.0;
    for (int d = 0; d < m; d++)
    {
      s->kk[c][d] = 0.0;
    }
  }
  for (int i = 0; i < rows; i++)
  {
    const double *restrict r_ab = s->ab[i];
    const double           ri = s->rho[i];

    for (int c = 0; c < m; c++)
    {
      const double     a_ic = r_ab[c];
      double *restrict kc = s->kk[c];

      for (int d = c; d < m; d++)
      {
        kc[d] += a_ic * r_ab[d];
      }
    }
    for (int c = 0; c < m; c++)
    {
      q[c] -= r_ab[c] * ri;
    }
  }
  for (int c = 0; c < m; c++)
  {
    for (int d = 0; d < c; d++)
    {
      s->kk[c][d] = s->kk[d][c];
    }
    big = (s->kk[c][c] > big) ? s->kk[c][c] : big;
  }
  return (big > 1e-12) ? big : 1e-12;
}

/** A lower row's curvature summed into `qq`'s upper half and its ask `got` into `qlow`, over the `m` columns. */
static inline void tiebreak_row(double (*restrict qq)[(WBC_V)], double *restrict qlow, const double *restrict row,
                                double got, int m)
{
  for (int c = 0; c < m; c++)
  {
    const double rc = row[c];

    if (rc != 0.0)
    {
      double *restrict qc = qq[c];

      for (int d = c; d < m; d++)
      {
        qc[d] += rc * row[d];
      }
      qlow[c] -= rc * got;
    }
  }
}

/** Add lower-level curvature and gradient tie-break into `s->kk` and `q` (not on level 0):
    each lower row projected once and its curvature summed into qq (free till the basis is cut)
    and its ask into qlow; weighed low once their largest column is known. */
static void level_tiebreak(wbc_stack_t *restrict s, int level, int m, const double *restrict sum, double big,
                           double *restrict q)
{
  double top = 0.0;
  double qlow[(WBC_V)];

  for (int c = 0; c < m; c++)
  {
    qlow[c] = 0.0;
    s->lowcol[c] = 0.0;
    (void)memset(s->qq[c], 0, (size_t)m * sizeof(double));
  }
  for (int lv = level + 1; lv < WBC_LEVELS; lv++)
  {
    s->relay(s->ctx, lv);
    for (int i = 0; i < s->lrows; i++)
    {
      double       row[(WBC_V)];
      const double got = project_la(s, i, m, sum, row);

      for (int c = 0; c < m; c++)
      {
        s->lowcol[c] += row[c] * row[c];
      }
      tiebreak_row(s->qq, qlow, row, got, m);
    }
  }
  for (int c = 0; c < m; c++)
  {
    top = (s->lowcol[c] > top) ? s->lowcol[c] : top;
  }
  const double low = LOWER * ((big > 1.0) ? big : 1.0) / ((top > 1.0) ? top : 1.0);

  for (int c = 0; c < m; c++)
  {
    for (int d = 0; d < c; d++)
    {
      s->qq[c][d] = s->qq[d][c];
    }
    for (int d = 0; d < m; d++)
    {
      s->kk[c][d] += low * s->qq[c][d];
    }
    q[c] += low * qlow[c];
  }
}

/** Replay the warm working set, dropping negative duals until primal and dual feasibility hold. */
static void solve_warm(wbc_stack_t *restrict s, int level, int ineq, int m, const double *restrict sum,
                       const double *restrict y0, double *restrict y, double *restrict nv, double *restrict r,
                       double *restrict vp, int *restrict sfac_n)
{
  warmed(s, level, ineq, m, sum, vp);
  for (int it = 0; it < MAXIT; it++)
  {
    const int k = s->wn[level];
    int       worst = -1;

    for (int j = 0; j < k; j++)
    {
      nv[j] = dot(s->gs[j], y0, m) - s->hs[j];
    }
    if (k > 0)
    {
      if (schur_solve(s, k, sfac_n, nv, r) == 0)
      {
        set_drop(s, level, k - 1, sfac_n);
        continue;
      }
      for (int c = 0; c < m; c++)
      {
        double val = y0[c];

        for (int j = 0; j < k; j++)
        {
          val -= r[j] * s->vw[j][c];
        }
        y[c] = val;
      }
      for (int j = 0; j < k; j++)
      {
        s->ud[j] = r[j];
        if ((r[j] < -TOL) && ((worst < 0) || (r[j] < r[worst])))
        {
          worst = j;
        }
      }
      if (worst >= 0)
      {
        set_drop(s, level, worst, sfac_n);
        continue;
      }
    }
    break;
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
  int    ok = 1;
  double t1 = 1e300;
  int    dl = -1;

  if (k > 0)
  {
    for (int j = 0; j < k; j++)
    {
      nv[j] = dot(s->gs[j], vp, m);
    }
    if (schur_solve(s, k, sfac_n, nv, r) == 0)
    {
      set_drop(s, level, k - 1, sfac_n);
      ok = 0;
    }
  }
  if (ok != 0)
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
      if ((r[j] > 1e-12) && ((s->ud[j] / r[j]) < t1))
      {
        t1 = s->ud[j] / r[j];
        dl = j;
      }
    }
    *drop_l = dl;
    *t1_out = t1;
  }
  return ok;
}

/** Take one primal-dual Goldfarb-Idnani step along `z` and `r`, adding or dropping a constraint. */
static void dual_step(wbc_stack_t *restrict s, int level, int k, int m, int *restrict pending, double t1,
                      int drop_l, const double *restrict r, const double *restrict z, const double *restrict vp,
                      double *restrict y, int *restrict sfac_n, int *restrict open)
{
  const double nz = dot(s->gp, z, m);
  const double viol = dot(s->gp, y, m) - s->hp;

  if (nz <= (1e-12 * dot(s->gp, s->gp, m)))
  {
    /* In the span of those held: the duals alone. */
    if (drop_l < 0)
    {
      *open = 0;
    }
    else
    {
      for (int j = 0; j < k; j++)
      {
        s->ud[j] -= t1 * r[j];
      }
      s->upend += t1;
      set_drop(s, level, drop_l, sfac_n);
    }
  }
  else
  {
    const double t2 = viol / nz;
    const double t = (t1 < t2) ? t1 : t2;

    for (int c = 0; c < m; c++)
    {
      y[c] -= t * z[c];
    }
    for (int j = 0; j < k; j++)
    {
      s->ud[j] -= t * r[j];
    }
    s->upend += t;
    if (t2 <= t1)
    {
      if ((k < m) && (k < WBC_SMALL))
      {
        set_add(s, level, *pending, m, vp, s->upend);
      }
      *pending = -1;
    }
    else
    {
      set_drop(s, level, drop_l, sfac_n);
    }
  }
}

/** Run the dual active-set loop until all bounds hold or MAXIT iterations complete. */
static void active_loop(wbc_stack_t *restrict s, int level, int ineq, int m, const double *restrict sum,
                        double *restrict y, double *restrict gp, double *restrict vp, double *restrict nv,
                        double *restrict r, double *restrict z, int *restrict sfac_n)
{
  int pending = -1;
  int open = 1;

  /* Goldfarb and Idnani: the most broken bound in, by the largest step keeping every dual
     non-negative; a dual that would turn negative frees its bound and the step goes on; a
     bound in the span of those held moves the duals alone, and with no dual to spend it
     cannot be met at all (infeasible: the point stays). */
  for (int it = 0; (it < MAXIT) && (open != 0); it++)
  {
    const int k = s->wn[level];
    double    t1 = 1e300;
    int       drop_l = -1;

    s->iterations++;
    if (pending < 0)
    {
      pending = next_broken(s, ineq, m, sum, y, gp);
      if (pending < 0)
      {
        /* nothing broken: the level is solved */
        open = 0;
        continue;
      }
      if (reduced(s, pending, m, sum, s->gp, &s->hp) == 0)
      {
        s->gfixed[pending] |= 2;
        pending = -1;
        continue;
      }
      wbc_chol_solve(m, (WBC_V), &s->kk[0][0], s->gp, vp);
      s->upend = 0.0;
    }
    if (dual_dir(s, level, k, m, vp, nv, r, z, sfac_n, &drop_l, &t1) == 0)
    {
      continue;
    }
    dual_step(s, level, k, m, &pending, t1, drop_l, r, z, vp, y, sfac_n, &open);
    if ((open != 0) && (it == (MAXIT - 1)))
    {
      s->stuck++;
    }
  }
}

/** Orthonormalize level rows plus held pressing bounds (`ud > HOLD`) into `s->qq[0..kept-1]`. */
static int cut_span(wbc_stack_t *restrict s, int level, int rows, int m)
{
  int kept = 0;
  int all = rows;

  for (int j = 0; (j < s->wn[level]) && (all < WBC_ROWS); j++)
  {
    if (s->ud[j] > HOLD)
    {
      (void)memcpy(s->ab[all], s->gs[j], sizeof(s->ab[all]));
      all++;
    }
  }
  for (int i = 0; i < all; i++)
  {
    double nrm;

    (void)memcpy(s->qq[kept], s->ab[i], sizeof(s->qq[kept]));
    for (int pass = 0; pass < 2; pass++)
    {
      for (int j = 0; j < kept; j++)
      {
        const double d = dot(s->qq[kept], s->qq[j], m);

        for (int c = 0; c < m; c++)
        {
          s->qq[kept][c] -= d * s->qq[j][c];
        }
      }
    }
    nrm = sqrt(dot(s->qq[kept], s->qq[kept], m));
    if (nrm > 1e-9)
    {
      for (int c = 0; c < m; c++)
      {
        s->qq[kept][c] /= nrm;
      }
      kept++;
    }
  }
  return kept;
}

/** Find orthonormal complement `zn[0..found-1]` orthogonal to `s->qq[0..kept-1]`. */
static int cut_null(wbc_stack_t *restrict s, int m, int kept, double (*restrict zn)[(WBC_V)])
{
  int found = 0;

  for (int c = 0; (c < m) && (found < m); c++)
  {
    double col[(WBC_V)];

    for (int d = 0; d < m; d++)
    {
      col[d] = (d == c) ? 1.0 : 0.0;
    }
    for (int pass = 0; pass < 2; pass++)
    {
      for (int j = 0; j < kept; j++)
      {
        const double d = dot(col, s->qq[j], m);

        for (int e = 0; e < m; e++)
        {
          col[e] -= d * s->qq[j][e];
        }
      }
      for (int j = 0; j < found; j++)
      {
        const double d = dot(col, zn[j], m);

        for (int e = 0; e < m; e++)
        {
          col[e] -= d * zn[j][e];
        }
      }
    }
    const double nrm = sqrt(dot(col, col, m));

    if (nrm > 1e-6)
    {
      for (int d = 0; d < m; d++)
      {
        zn[found][d] = col[d] / nrm;
      }
      found++;
    }
  }
  return found;
}

/** Restrict `s->zb` to the null space of equality rows and pressing inequality bounds. */
static void cut_basis(wbc_stack_t *restrict s, int level, int rows, int m)
{
  /* Z cut to the null space of the rows, and of the bounds held pressing (a positive dual:
     leaving one would cost the level its optimum, machine.stack.qp.stack's rule): their span
     orthonormalised into s->qq, each old basis direction less that span orthonormalised
     again (Gram-Schmidt, twice for its accuracy). */
  double (*zn)[(WBC_V)] = s->ab;   /* the next basis, built where the rows were: they are in qq by then */
  const int kept = cut_span(s, level, rows, m);
  const int found = cut_null(s, m, kept, zn);

  for (int ix = 0; ix < (WBC_V); ix++)
  {
    double row[(WBC_V)];

    for (int j = 0; j < found; j++)
    {
      row[j] = dot(s->zb[ix], zn[j], m);
    }
    for (int j = 0; j < found; j++)
    {
      s->zb[ix][j] = row[j];
    }
  }
  s->zm = found;
}

/** The level being solved's working vectors in the loop's memory (`wbc_stack_t` work): the levels above's sum, the
    reduced solution, its unconstrained start, the right-hand side, the gradient, and the active set's step, residual,
    primal step, dual step and pending bound's row. */
enum
{
  LEVEL_SUM,
  LEVEL_Y,
  LEVEL_Y0,
  LEVEL_RHS,
  LEVEL_Q,
  LEVEL_NV,
  LEVEL_R,
  LEVEL_VP,
  LEVEL_Z,
  LEVEL_GP,
  LEVEL_WORKS
};
_Static_assert(LEVEL_WORKS == WBC_LEVEL_WORK, "a level's working vectors, each one row of the loop's memory");

/** Solve one active level given projected `rows` and reduced dimension `m`, then cut `s->zb`. */
static void solve_level(wbc_stack_t *restrict s, int level, int last, int rows, int m, const double *restrict sum,
                        double *restrict y, double *restrict y0, double *restrict rhs, double *restrict q,
                        double *restrict nv, double *restrict r, double *restrict vp, double *restrict z,
                        double *restrict gp)
{
  int          sfac_n = 0;
  double       big;
  double       mu;

  level_rows(s, level, rows, m, sum);
  /* H = ab^T ab, q = -ab^T rho; K = H + mu I, factored; y0 = -K^-1 q. */
  big = level_hessian(s, rows, m, q);
  if ((level > 0) && ((level + 1) < WBC_LEVELS))
  {
    level_tiebreak(s, level, m, sum, big, q);
  }
  mu = ((level == 0) ? REG0 : REG) * big;
  for (int c = 0; c < m; c++)
  {
    s->kk[c][c] += mu;
    rhs[c] = -q[c];
  }
  if (wbc_cholesky(m, (WBC_V), &s->kk[0][0]) != 0)
  {
    wbc_chol_solve(m, (WBC_V), &s->kk[0][0], rhs, y0);
    (void)memcpy(y, y0, (size_t)m * sizeof(double));
    solve_warm(s, level, s->ineq, m, sum, y0, y, nv, r, vp, &sfac_n);
    active_loop(s, level, s->ineq, m, sum, y, gp, vp, nv, r, z, &sfac_n);
    /* The variables, x = Z y. */
    for (int ix = 0; ix < (WBC_V); ix++)
    {
      double x = 0.0;

      for (int c = 0; c < m; c++)
      {
        x += s->zb[ix][c] * y[c];
      }
      s->tau[level][ix] = x;
    }
    if (last == 0)
    {
      cut_basis(s, level, rows, m);
    }
  }
}

/** A level's dual active set (Goldfarb and Idnani) in the null space of the levels above; the levels whose rows are
    bounds (LEVEL_UNIT) each scaled to unit norm before the solve. */
void wbc_level_solve(wbc_stack_t *restrict s, int level, int last)
{
  const int m = s->zm;
  int       rows;
  double   *sum = s->work[LEVEL_SUM];
  double   *y = s->work[LEVEL_Y];
  double   *y0 = s->work[LEVEL_Y0];
  double   *rhs = s->work[LEVEL_RHS];
  double   *q = s->work[LEVEL_Q];
  double   *nv = s->work[LEVEL_NV];
  double   *r = s->work[LEVEL_R];
  double   *vp = s->work[LEVEL_VP];
  double   *z = s->work[LEVEL_Z];
  double   *gp = s->work[LEVEL_GP];

  for (int ix = 0; ix < (WBC_V); ix++)
  {
    sum[ix] = 0.0;
    for (int j = 0; j < level; j++)
    {
      sum[ix] += s->tau[j][ix];
    }
    s->tau[level][ix] = 0.0;
  }
  s->relay(s->ctx, level);
  rows = s->lrows;
  if ((rows > 0) && (m > 0) && (m <= (WBC_V)))
  {
    solve_level(s, level, last, rows, m, sum, y, y0, rhs, q, nv, r, vp, z, gp);
  }
}
