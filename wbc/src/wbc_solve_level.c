/** wbc_solve_level.c - a level of the stack solved (wbc_solve.h): its rows and their curvature in the null space of the
    levels above, its dual active set (wbc_solve_dual.c), and the null space cut for the levels below. */
#include "wbc_solve_dual.h"

#include <stdbool.h>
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
  for (int i = 0; (i < all) && (kept < m); i++)
  {
    double nrm;

    (void)memcpy(s->qq[kept], s->ab[i], sizeof(s->qq[kept]));
    for (int pass = 0; pass < 2; pass++)
    {
      for (int j = 0; j < kept; j++)
      {
        const double d = wbc_level_dot(s->qq[kept], s->qq[j], m);

        for (int c = 0; c < m; c++)
        {
          s->qq[kept][c] -= d * s->qq[j][c];
        }
      }
    }
    nrm = sqrt(wbc_level_dot(s->qq[kept], s->qq[kept], m));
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
        const double d = wbc_level_dot(col, s->qq[j], m);

        for (int e = 0; e < m; e++)
        {
          col[e] -= d * s->qq[j][e];
        }
      }
      for (int j = 0; j < found; j++)
      {
        const double d = wbc_level_dot(col, zn[j], m);

        for (int e = 0; e < m; e++)
        {
          col[e] -= d * zn[j][e];
        }
      }
    }
    const double nrm = sqrt(wbc_level_dot(col, col, m));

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
      row[j] = wbc_level_dot(s->zb[ix], zn[j], m);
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
  const bool factored = wbc_cholesky(m, (WBC_V), &s->kk[0][0]) != 0;

  if (factored)
  {
    wbc_chol_solve(m, (WBC_V), &s->kk[0][0], rhs, y0);
    (void)memcpy(y, y0, (size_t)m * sizeof(double));
    wbc_dual_warm(s, level, s->ineq, m, sum, y0, y, nv, r, vp, &sfac_n);
    wbc_dual_loop(s, level, s->ineq, m, sum, y, gp, vp, nv, r, z, &sfac_n);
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
  }
  if (factored && (last == 0))
  {
    cut_basis(s, level, rows, m);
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
