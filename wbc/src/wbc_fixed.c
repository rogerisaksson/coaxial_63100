/** wbc_fixed.c - the robot's own products and solves in one fixed order (wbc_fixed.h).

    A product of TILED terms and more is laid in tiles of MR rows and NR columns, their sums in a vector unit's
    registers (eight of AVX2's sixteen, the columns a vector's lanes), b's NR columns packed a panel of KC terms at a
    time - past KC a tile's sums carried on in its outputs; a smaller one an output at a time, four rows at once down
    a column so that four sums are in the pipeline together. Either way each output is the sum from zero of its terms
    in their index's order: the tiles are speed alone. Portable C11, no allocation. */
#include "wbc_fixed.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

#if defined(__GNUC__)
#define FX_ROWS _Pragma("GCC unroll 4")
#define FX_COLS _Pragma("GCC unroll 8")
#else
#define FX_ROWS
#define FX_COLS
#endif

/** A tile's rows and columns, the terms a packed panel holds and the least product tiled (rows times terms times
    columns): under it a tile's laying costs more than it saves. */
#define MR    4
#define NR    8
#define KC    256
#define TILED 512

const wbc_blas_t wbc_blas_own = {.gemm = NULL, .syrk = NULL, .gemv = NULL, .dot = NULL, .gesv = NULL, .potrf = NULL,
                                 .einsum = {0, 0}, .fused = 0, .own = 1};

double wbc_fx_dot(const double *a, ptrdiff_t sa, const double *b, ptrdiff_t sb, int n)
{
  double acc = 0.0;

  for (int k = 0; k < n; k++)
  {
    acc = acc + (a[(ptrdiff_t)k * sa] * b[(ptrdiff_t)k * sb]);
  }
  return acc;
}

/** Column j of o, its rows four at once: four sums down the column, each from zero in turn. */
static void column(wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t o_m, ptrdiff_t o_p, int m, int n, int j)
{
  const double *bj = &b.at[(ptrdiff_t)j * b.s1];
  double       *oj = &o[(ptrdiff_t)j * o_p];
  int           i = 0;

  for (; (i + 4) <= m; i += 4)
  {
    const double *a0 = &a.at[(ptrdiff_t)i * a.s0];
    const double *a1 = &a0[a.s0];
    const double *a2 = &a1[a.s0];
    const double *a3 = &a2[a.s0];
    double        c0 = 0.0;
    double        c1 = 0.0;
    double        c2 = 0.0;
    double        c3 = 0.0;

    for (int k = 0; k < n; k++)
    {
      const double    bk = bj[(ptrdiff_t)k * b.s0];
      const ptrdiff_t at = (ptrdiff_t)k * a.s1;

      c0 = c0 + (a0[at] * bk);
      c1 = c1 + (a1[at] * bk);
      c2 = c2 + (a2[at] * bk);
      c3 = c3 + (a3[at] * bk);
    }
    oj[(ptrdiff_t)i * o_m] = c0;
    oj[((ptrdiff_t)i + 1) * o_m] = c1;
    oj[((ptrdiff_t)i + 2) * o_m] = c2;
    oj[((ptrdiff_t)i + 3) * o_m] = c3;
  }
  for (; i < m; i++)
  {
    oj[(ptrdiff_t)i * o_m] = wbc_fx_dot(&a.at[(ptrdiff_t)i * a.s0], a.s1, bj, b.s0, n);
  }
}

/** b's terms k0.. (kn of them) of its NR columns from j0 into `panel` (kn, NR) C-ordered, the columns past its `cols`
    zero. */
static void packed(wbc_view_t b, double *restrict panel, int k0, int kn, int j0, int cols)
{
  const double *from = &b.at[((ptrdiff_t)k0 * b.s0) + ((ptrdiff_t)j0 * b.s1)];

  if (cols < NR)
  {
    (void)memset(panel, 0, (size_t)kn * (size_t)NR * sizeof(double));
    for (int k = 0; k < kn; k++)
    {
      for (int c = 0; c < cols; c++)
      {
        panel[(k * NR) + c] = from[((ptrdiff_t)k * b.s0) + ((ptrdiff_t)c * b.s1)];
      }
    }
  }
  else if (b.s1 == 1)
  {
    for (int k = 0; k < kn; k++)
    {
      (void)memcpy(&panel[k * NR], &from[(ptrdiff_t)k * b.s0], (size_t)NR * sizeof(double));
    }
  }
  else
  {
    for (int k = 0; k < kn; k++)
    {
      FX_COLS
      for (int c = 0; c < NR; c++)
      {
        panel[(k * NR) + c] = from[((ptrdiff_t)k * b.s0) + ((ptrdiff_t)c * b.s1)];
      }
    }
  }
}

/** The tile of o at rows i0.. (`rows` of its MR) and the panel's columns from j0 (`cols` of its NR): its sums over
    the panel's kn terms from k0 - from o's own where `on` (the terms before k0 summed there), else from zero - laid
    back into o. A row past `rows` reads row i0 and a column past `cols` the panel's zeros, their sums never laid. */
static void tile(wbc_view_t a, const double *restrict panel, double *o, ptrdiff_t o_m, ptrdiff_t o_p, int i0, int rows,
                 int j0, int cols, int k0, int kn, int on)
{
  double        acc[MR][NR];
  const double *ar[MR];

  for (int r = 0; r < MR; r++)
  {
    const int at = (r < rows) ? r : 0;

    ar[r] = &a.at[(((ptrdiff_t)i0 + at) * a.s0) + ((ptrdiff_t)k0 * a.s1)];
    for (int c = 0; c < NR; c++)
    {
      acc[r][c] = 0.0;
    }
    if ((on != 0) && (r < rows))
    {
      for (int c = 0; c < cols; c++)
      {
        acc[r][c] = o[(((ptrdiff_t)i0 + r) * o_m) + (((ptrdiff_t)j0 + c) * o_p)];
      }
    }
  }
  for (int k = 0; k < kn; k++)
  {
    const double *bp = &panel[k * NR];

    FX_ROWS
    for (int r = 0; r < MR; r++)
    {
      const double x = ar[r][(ptrdiff_t)k * a.s1];

      FX_COLS
      for (int c = 0; c < NR; c++)
      {
        acc[r][c] = acc[r][c] + (x * bp[c]);
      }
    }
  }
  for (int r = 0; r < rows; r++)
  {
    for (int c = 0; c < cols; c++)
    {
      o[(((ptrdiff_t)i0 + r) * o_m) + (((ptrdiff_t)j0 + c) * o_p)] = acc[r][c];
    }
  }
}

/** The product in tiles (`tile`), panel by panel. */
static void tiled(wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t o_m, ptrdiff_t o_p, int m, int n, int p)
{
  double panel[KC * NR];

  for (int j0 = 0; j0 < p; j0 += NR)
  {
    const int cols = ((p - j0) < NR) ? (p - j0) : NR;

    for (int k0 = 0; k0 < n; k0 += KC)
    {
      const int kn = ((n - k0) < KC) ? (n - k0) : KC;

      packed(b, panel, k0, kn, j0, cols);
      for (int i0 = 0; i0 < m; i0 += MR)
      {
        tile(a, panel, o, o_m, o_p, i0, ((m - i0) < MR) ? (m - i0) : MR, j0, cols, k0, kn, (k0 > 0) ? 1 : 0);
      }
    }
  }
}

void wbc_fx_matmul(wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t o_m, ptrdiff_t o_p, int m, int n, int p)
{
  if ((m >= MR) && (p >= NR) && ((((int64_t)m * n) * p) >= TILED))
  {
    tiled(a, b, o, o_m, o_p, m, n, p);
  }
  else
  {
    for (int j = 0; j < p; j++)
    {
      column(a, b, o, o_m, o_p, m, n, j);
    }
  }
}

/** Rows k and q of `rows` (each `width` long, C-ordered) swapped. */
static void swapped(double *rows, int width, int k, int q)
{
  double *rk = &rows[(ptrdiff_t)k * width];
  double *rq = &rows[(ptrdiff_t)q * width];

  for (int j = 0; j < width; j++)
  {
    const double t = rk[j];

    rk[j] = rq[j];
    rq[j] = t;
  }
}

/** Column k of `lu` (n, n) eliminated below its pivot - the first largest magnitude at or under row k, rows swapped
    whole in `lu` and in x (n, nrhs) -, each row less its multiplier (a quotient) times the pivot's row, x's rows so:
    0, or 1 where the pivot is exactly zero. */
static int eliminated(double *restrict lu, double *restrict x, int n, int nrhs, int k)
{
  int    q = k;
  double big = fabs(lu[((ptrdiff_t)k * n) + k]);

  for (int i = k + 1; i < n; i++)
  {
    const double v = fabs(lu[((ptrdiff_t)i * n) + k]);

    q = (v > big) ? i : q;
    big = (v > big) ? v : big;
  }
  const bool    pivots = big != 0.0;
  const int     rows = pivots ? n : 0;
  const double *lk = &lu[(ptrdiff_t)k * n];
  const double *xk = &x[(ptrdiff_t)k * nrhs];

  if (pivots && (q != k))
  {
    swapped(lu, n, k, q);
    swapped(x, nrhs, k, q);
  }
  for (int i = k + 1; i < rows; i++)
  {
    double      *li = &lu[(ptrdiff_t)i * n];
    double      *xi = &x[(ptrdiff_t)i * nrhs];
    const double f = li[k] / lk[k];

    for (int j = k + 1; j < n; j++)
    {
      li[j] = li[j] - (f * lk[j]);
    }
    for (int c = 0; c < nrhs; c++)
    {
      xi[c] = xi[c] - (f * xk[c]);
    }
  }
  return pivots ? 0 : 1;
}

/** x (n, nrhs) through the upper factor in `lu`, the last row first: a row divided by its pivot, then taken from
    each row above it times that row's own entry in its column. */
static void substituted(const double *restrict lu, double *restrict x, int n, int nrhs)
{
  for (int k = n - 1; k >= 0; k--)
  {
    const double d = lu[((ptrdiff_t)k * n) + k];
    double      *xk = &x[(ptrdiff_t)k * nrhs];

    for (int c = 0; c < nrhs; c++)
    {
      xk[c] = xk[c] / d;
    }
    for (int i = 0; i < k; i++)
    {
      const double u = lu[((ptrdiff_t)i * n) + k];
      double      *xi = &x[(ptrdiff_t)i * nrhs];

      for (int c = 0; c < nrhs; c++)
      {
        xi[c] = xi[c] - (u * xk[c]);
      }
    }
  }
}

/** b (n, nrhs) into x C-ordered, the identity where b is none. */
static void sided(wbc_view_t b, int n, int nrhs, double *x)
{
  if (b.at == NULL)
  {
    (void)memset(x, 0, (size_t)n * (size_t)nrhs * sizeof(double));
    for (int i = 0; (i < n) && (i < nrhs); i++)
    {
      x[((ptrdiff_t)i * nrhs) + i] = 1.0;
    }
  }
  else
  {
    for (int i = 0; i < n; i++)
    {
      for (int c = 0; c < nrhs; c++)
      {
        x[((ptrdiff_t)i * nrhs) + c] = b.at[((ptrdiff_t)i * b.s0) + ((ptrdiff_t)c * b.s1)];
      }
    }
  }
}

/** `count` doubles of x nan: what a solve numpy would raise at leaves. */
static void unsolved(double *x, int64_t count)
{
  for (int64_t i = 0; i < count; i++)
  {
    x[i] = NAN;
  }
}

int wbc_fx_solve(wbc_view_t a, wbc_view_t b, int n, int nrhs, double *x, double *work)
{
  double *restrict lu = work;
  int              bad = ((n < 0) || (nrhs < 0)) ? 1 : 0;
  const bool       asked = (bad == 0) && (n > 0);
  const int        rows = asked ? n : 0;

  for (int i = 0; i < rows; i++)
  {
    for (int j = 0; j < n; j++)
    {
      lu[((ptrdiff_t)i * n) + j] = a.at[((ptrdiff_t)i * a.s0) + ((ptrdiff_t)j * a.s1)];
    }
  }
  if (asked)
  {
    sided(b, n, nrhs, x);
  }
  for (int k = 0; (k < rows) && (bad == 0); k++)
  {
    bad = eliminated(lu, x, n, nrhs, k);
  }
  if (!asked)
  {
    /* nothing to solve, or a size that is none */
  }
  else if (bad == 0)
  {
    substituted(lu, x, n, nrhs);
  }
  else
  {
    unsolved(x, (int64_t)n * nrhs);
  }
  return bad;
}

int wbc_fx_potrf(wbc_view_t a, int n, double *x, double *work)
{
  int bad = (n < 0) ? 1 : 0;

  for (int i = 0; i < n; i++)
  {
    for (int j = 0; j <= i; j++)
    {
      x[((ptrdiff_t)i * n) + j] = a.at[((ptrdiff_t)i * a.s0) + ((ptrdiff_t)j * a.s1)];
    }
    for (int j = i + 1; j < n; j++)
    {
      x[((ptrdiff_t)i * n) + j] = 0.0;
    }
  }
  for (int k = 0; (k < n) && (bad == 0); k++)
  {
    double      *xk = &x[(ptrdiff_t)k * n];
    const double d = xk[k];

    if (d > 0.0)
    {
      const double s = sqrt(d);

      xk[k] = s;
      for (int i = k + 1; i < n; i++)
      {
        double *xi = &x[(ptrdiff_t)i * n];

        xi[k] = xi[k] / s;
        work[i] = xi[k];
      }
      for (int i = k + 1; i < n; i++)
      {
        double      *xi = &x[(ptrdiff_t)i * n];
        const double f = work[i];

        for (int j = k + 1; j <= i; j++)
        {
          xi[j] = xi[j] - (f * work[j]);
        }
      }
    }
    else
    {
      bad = 1;
    }
  }
  if ((bad != 0) && (n > 0))
  {
    unsolved(x, (int64_t)n * n);
  }
  return bad;
}
