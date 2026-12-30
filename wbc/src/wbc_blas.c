/** wbc_blas.c - numpy's own OpenBLAS as numpy calls it (wbc_blas.h): its matmul's dispatch, its
    dot, its linalg's solve and inv, transcribed from numpy 2.5's umath/matmul.c.src, arraytypes'
    DOUBLE_dot and umath_linalg.cpp; a wbc_blas_t laid `own` routed to the robot's own kernels (wbc_fixed.c).
    Portable C11, the host's alone. */
#include "wbc_blas.h"
#include "wbc_fixed.h"
#include "wbc_np.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>

/** cblas's enums, known(CBLAS's own numbers, cblas.h): the order, the transpose, the half. */
enum
{
  ROW = 101,     /* known(CBLAS CblasRowMajor) */
  COL = 102,     /* known(CBLAS CblasColMajor) */
  NOTRANS = 111, /* known(CBLAS CblasNoTrans) */
  TRANS = 112,   /* known(CBLAS CblasTrans) */
  UPPER = 121    /* known(CBLAS CblasUpper) */
};

/** The largest solve laid on the stack, and the element cap for stack matmul copies. */
#define MOST       128
#define COPY_STACK 4096U

/** numpy's is_blasable2d, element strides: unit inner, outer at least the row. */
static bool blasable(ptrdiff_t s1, ptrdiff_t s2, int d2)
{
  return (s2 == 1) && (s1 >= d2);
}

/** numpy's matmul_inner_noblas: each entry summed from zero, n in order - each product fused into its sum where
    numpy's own loop fuses it here (wbc_blas_t's fused). */
static void noblas(const wbc_blas_t *l, wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t o_m, ptrdiff_t o_p, int m,
                   int n, int p)
{
  const bool fused = (l->fused != 0);

  for (int i = 0; i < m; i++)
  {
    for (int j = 0; j < p; j++)
    {
      double *at = &o[(i * o_m) + (j * o_p)];

      *at = 0.0;
      if (fused)
      {
        for (int k = 0; k < n; k++)
        {
          *at = fma(a.at[(i * a.s0) + (k * a.s1)], b.at[(k * b.s0) + (j * b.s1)], *at);
        }
      }
      else
      {
        for (int k = 0; k < n; k++)
        {
          *at += a.at[(i * a.s0) + (k * a.s1)] * b.at[(k * b.s0) + (j * b.s1)];
        }
      }
    }
  }
}

/** numpy's gemv: a (m, n) at strides s_m, s_n times x, into y. */
static void gemv(const wbc_blas_t *l, const double *a, ptrdiff_t s_m, ptrdiff_t s_n, const double *x, ptrdiff_t incx,
                 double *y, ptrdiff_t incy, int m, int n)
{
  if (blasable(s_m, s_n, n))
  {
    l->gemv(COL, TRANS, n, m, 1.0, a, s_m, x, incx, 0.0, y, incy);
  }
  else
  {
    l->gemv(ROW, TRANS, n, m, 1.0, a, s_n, x, incx, 0.0, y, incy);
  }
}

/** numpy's matmul_matrixmatrix: gemm, or syrk for a matrix times its own transpose. */
static void matrixmatrix(const wbc_blas_t *l, wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t ldc, int m, int n,
                         int p)
{
  const int       ta = blasable(a.s0, a.s1, n) ? NOTRANS : TRANS;
  const int       tb = blasable(b.s0, b.s1, p) ? NOTRANS : TRANS;
  const ptrdiff_t lda = (ta == NOTRANS) ? a.s0 : a.s1;
  const ptrdiff_t ldb = (tb == NOTRANS) ? b.s0 : b.s1;

  if ((a.at == b.at) && (m == p) && (a.s0 == b.s1) && (a.s1 == b.s0) && (ta != tb))
  {
    l->syrk(ROW, UPPER, ta, p, n, 1.0, a.at, (ta == NOTRANS) ? lda : ldb, 0.0, o, ldc);
    for (int i = 0; i < p; i++)
    {
      for (int j = i + 1; j < p; j++)
      {
        o[(j * ldc) + i] = o[(i * ldc) + j];
      }
    }
  }
  else
  {
    l->gemm(ROW, ta, tb, m, p, n, 1.0, a.at, lda, b.at, ldb, 0.0, o, ldc);
  }
}

void wbc_mv(const wbc_blas_t *l, const double *m, int r, int c, const double *v, double *o)
{
  const wbc_view_t mv = {m, c, 1};
  const wbc_view_t vv = {v, 1, 1};

  wbc_matmul(l, mv, vv, o, 1, 1, r, c, 1);
}

void wbc_mm3(const wbc_blas_t *l, const double *a, int r, const double *b, int bt, double *o)
{
  const wbc_view_t av = {a, 3, 1};
  const wbc_view_t bv = {b, (bt != 0) ? 1 : 3, (bt != 0) ? 3 : 1};

  wbc_matmul(l, av, bv, o, 3, 1, r, 3, 3);
}

double wbc_dot(const wbc_blas_t *l, const double *a, ptrdiff_t sa, const double *b, ptrdiff_t sb, int n)
{
  double sum = 0.0;

  if (l->own != 0)
  {
    sum = wbc_fx_dot(a, sa, b, sb, n);
  }
  else if ((sa <= 0) || (sb <= 0))
  {
    for (int i = 0; i < n; i++)
    {
      sum += a[i * sa] * b[i * sb];
    }
  }
  else if (n > 0)
  {
    sum += l->dot(n, a, sa, b, sb);
  }
  else
  {
    /* Of nothing: zero. */
  }
  return sum;
}

/** Copy an (r, c) strided view into C-ordered `dst`. */
static void pack2d(wbc_view_t v, int r, int c, double *restrict dst)
{
  const double *restrict src = v.at;

  for (int i = 0; i < r; i++)
  {
    for (int j = 0; j < c; j++)
    {
      dst[(i * c) + j] = src[(i * v.s0) + (j * v.s1)];
    }
  }
}

/** numpy 2.5's 2-d matmul on views BLAS cannot take directly: copy non-blasable operands into C
    order for gemm/syrk, and copy out when the destination is not blasable either. */
static void copied_mm(const wbc_blas_t *l, wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t o_m, ptrdiff_t o_p,
                      int m, int n, int p, int i1, int i2)
{
  const bool   oc = blasable(o_m, o_p, p);
  const bool   of = blasable(o_p, o_m, m);
  const size_t na = (i1 != 0) ? 0U : ((size_t)m * (size_t)n);
  const size_t nb = (i2 != 0) ? 0U : ((size_t)n * (size_t)p);
  const size_t no = (oc || of) ? 0U : ((size_t)m * (size_t)p);
  const size_t need = na + nb + no;
  double       stack[COPY_STACK];
  double      *heap = (need > COPY_STACK) ? (double *)malloc(need * sizeof(double)) : NULL; /* misra-deviation(21.3): arbitrary strided matmul buffer beyond COPY_STACK */
  double      *buf = (need > COPY_STACK) ? heap : stack;
  wbc_view_t   ca = a;
  wbc_view_t   cb = b;

  const bool   room = (need <= COPY_STACK) || (heap != NULL);

  if (room && (i1 == 0))
  {
    pack2d(a, m, n, buf);
    ca = (wbc_view_t){buf, n, 1};
  }
  if (room && (i2 == 0))
  {
    double *bb = &buf[na];

    pack2d(b, n, p, bb);
    cb = (wbc_view_t){bb, p, 1};
  }
  if (!room)
  {
    noblas(l, a, b, o, o_m, o_p, m, n, p);
  }
  else if (oc)
  {
    matrixmatrix(l, ca, cb, o, o_m, m, n, p);
  }
  else if (of)
  {
    const wbc_view_t bt = {cb.at, cb.s1, cb.s0};
    const wbc_view_t at = {ca.at, ca.s1, ca.s0};

    matrixmatrix(l, bt, at, o, o_p, p, n, m);
  }
  else
  {
    double *ob = &buf[na + nb];

    matrixmatrix(l, ca, cb, ob, p, m, n, p);
    for (int i = 0; i < m; i++)
    {
      for (int j = 0; j < p; j++)
      {
        o[(i * o_m) + (j * o_p)] = ob[(i * p) + j];
      }
    }
  }
  free(heap); /* misra-deviation(21.3): release optional strided matmul heap buffer */
}

/** A product one of whose sides is a vector, as numpy lays it: a dot of two vectors, a matrix by a vector through
    BLAS where the matrix (`i1` a's, `i2` b's) and the strides allow, the plain loop else. */
static void vectored(const wbc_blas_t *l, wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t o_m, ptrdiff_t o_p, int m,
                     int n, int p, int i1, int i2)
{
  if ((m == 1) && (p == 1))
  {
    *o = wbc_dot(l, a.at, a.s1, b.at, b.s0, n);
  }
  else if ((n == 1) && ((p == 1) || (m == 1)))
  {
    noblas(l, a, b, o, o_m, o_p, m, n, p);
  }
  else if ((m == 1) && (i2 != 0) && blasable(a.s1, 1, 1) && (o_p != 0))
  {
    gemv(l, b.at, b.s1, b.s0, a.at, a.s1, (o_p > 0) ? o : &o[((ptrdiff_t)p - 1) * o_p], o_p, p, n);
  }
  else if ((p == 1) && (i1 != 0) && blasable(b.s0, 1, 1) && (o_m != 0))
  {
    gemv(l, a.at, a.s0, a.s1, b.at, b.s0, (o_m > 0) ? o : &o[((ptrdiff_t)m - 1) * o_m], o_m, m, n);
  }
  else
  {
    noblas(l, a, b, o, o_m, o_p, m, n, p);
  }
}

void wbc_matmul(const wbc_blas_t *l, wbc_view_t a, wbc_view_t b, double *o, ptrdiff_t o_m, ptrdiff_t o_p, int m,
                int n, int p)
{
  const int i1 = (blasable(a.s0, a.s1, n) || blasable(a.s1, a.s0, m)) ? 1 : 0;
  const int i2 = (blasable(b.s0, b.s1, p) || blasable(b.s1, b.s0, n)) ? 1 : 0;

  if (l->own != 0)
  {
    wbc_fx_matmul(a, b, o, o_m, o_p, m, n, p);
  }
  else if ((m == 0) || (n == 0) || (p == 0))
  {
    noblas(l, a, b, o, o_m, o_p, m, n, p);
  }
  else if ((m == 1) || (n == 1) || (p == 1))
  {
    vectored(l, a, b, o, o_m, o_p, m, n, p, i1, i2);
  }
  else if ((i1 != 0) && (i2 != 0) && blasable(o_m, o_p, p))
  {
    matrixmatrix(l, a, b, o, o_m, m, n, p);
  }
  else if ((i1 != 0) && (i2 != 0) && blasable(o_p, o_m, m))
  {
    const wbc_view_t bt = {b.at, b.s1, b.s0};
    const wbc_view_t at = {a.at, a.s1, a.s0};

    matrixmatrix(l, bt, at, o, o_p, p, n, m);
  }
  else
  {
    copied_mm(l, a, b, o, o_m, o_p, m, n, p, i1, i2);
  }
}

/** dgesv on Fortran-ordered copies of a and b, as umath_linalg's linearize lays them. */
static int gesv(const wbc_blas_t *l, wbc_view_t a, wbc_view_t b, int n, int nrhs, double *restrict x, double *work)
{
  int out = 0;

  if ((n > 0) && (n <= MOST) && (nrhs > 0))
  {
    double *restrict       af = work;
    double *restrict       bf = &work[n * n];
    const double *restrict a_at = a.at;
    const double *restrict b_at = b.at;
    int64_t                nn = n;
    int64_t                nr = nrhs;
    int64_t                info = 0;
    int64_t                ipiv[MOST];

    for (int j = 0; j < n; j++)
    {
      for (int i = 0; i < n; i++)
      {
        af[i + (j * n)] = a_at[(i * a.s0) + (j * a.s1)];
      }
    }
    for (int j = 0; j < nrhs; j++)
    {
      for (int i = 0; i < n; i++)
      {
        bf[i + (j * n)] = (b_at == NULL) ? ((i == j) ? 1.0 : 0.0) : b_at[(i * b.s0) + (j * b.s1)];
      }
    }
    l->gesv(&nn, &nr, af, &nn, ipiv, bf, &nn, &info);
    for (int i = 0; i < n; i++)
    {
      for (int j = 0; j < nrhs; j++)
      {
        x[(i * nrhs) + j] = (info == 0) ? bf[i + (j * n)] : NAN;
      }
    }
    out = (info != 0) ? 1 : 0;
  }
  else
  {
    /* out of its bounds, 1; no right side, nothing solved and nothing to fail */
    out = ((n < 0) || (n > MOST) || (nrhs < 0)) ? 1 : 0;
  }
  return out;
}

int wbc_solve(const wbc_blas_t *l, wbc_view_t a, wbc_view_t b, int n, int nrhs, double *x, double *work)
{
  return (l->own != 0) ? wbc_fx_solve(a, b, n, nrhs, x, work) : gesv(l, a, b, n, nrhs, x, work);
}

int wbc_inv(const wbc_blas_t *l, wbc_view_t a, int n, double *x, double *work)
{
  const wbc_view_t eye = {NULL, 0, 0};

  return (l->own != 0) ? wbc_fx_solve(a, eye, n, n, x, work) : gesv(l, a, eye, n, n, x, work);
}

/** a (m, q) view into Fortran order at `af`, m rows a column. */
static void fortran(wbc_view_t a, int m, int q, double *restrict af)
{
  const double *restrict a_at = a.at;

  for (int j = 0; j < q; j++)
  {
    for (int i = 0; i < m; i++)
    {
      af[i + (j * m)] = a_at[(i * a.s0) + (j * a.s1)];
    }
  }
}

int wbc_potrf(const wbc_blas_t *l, wbc_view_t a, int n, double *restrict x, double *restrict work)
{
  /* umath_linalg's cholesky_lo: dpotrf on the Fortran-ordered copy, its upper triangle zeroed */
  const char uplo = 'L';
  int64_t    nn = n;
  int64_t    info = 0;
  int        out = (n < 0) ? 1 : 0;

  if (l->own != 0)
  {
    out = wbc_fx_potrf(a, n, x, work);
  }
  else if (n > 0)
  {
    fortran(a, n, n, work);
    l->potrf(&uplo, &nn, work, &nn, &info);
    for (int i = 0; i < n; i++)
    {
      for (int j = 0; j < n; j++)
      {
        x[(i * n) + j] = (info != 0) ? NAN : ((j > i) ? 0.0 : work[i + (j * n)]);
      }
    }
    out = (info != 0) ? 1 : 0;
  }
  else
  {
    /* nothing to factor: none, or a bound under it (out 1) */
  }
  return out;
}

/** The columns a reflector takes at once (`block`). */
#define BLOCK 8

/** Apply scaled reflector sum `c` down `len` rows and `w` columns of `xj`. */
static void block_apply(const double *restrict af, int len, int q, int k, double tau, double *restrict xj, int cols,
                        int w, double *restrict c)
{
  for (int b = 0; b < w; b++)
  {
    c[b] = tau * (xj[(k * cols) + b] + c[b]);
    xj[(k * cols) + b] -= c[b];
  }
  for (int i = 0; i < len; i++)
  {
    const double  v = af[((k + 1 + i) * q) + k];
    double       *xr = &xj[(k + 1 + i) * cols];

    for (int b = 0; b < w; b++)
    {
      xr[b] -= v * c[b];
    }
  }
}

/** Reflector k of `af` (m, q) on `w` (at most BLOCK) columns of an (m, cols) x from the one `xj` opens, rows along
    each column's row: each column's npsum of its products along the reflector op for op - its eight partial sums from 8 rows on,
    its first rows' running sum under 8 -, its row k beside it, times tau, taken down the reflector. */
static void block(const double *restrict af, int len, int q, int k, double tau, double *restrict xj, int cols, int w)
{
  const int whole = len - (len % 8);
  double    r[8][BLOCK];
  double    c[BLOCK];
  int       i = 0;

  for (int b = 0; b < w; b++)
  {
    c[b] = 0.0;
  }
  if (len >= 8)
  {
    for (int u = 0; u < 8; u++)
    {
      const double  v  = af[((k + 1 + u) * q) + k];
      const double *xr = &xj[(k + 1 + u) * cols];

      for (int b = 0; b < w; b++)
      {
        r[u][b] = v * xr[b];
      }
    }
    for (i = 8; i < whole; i += 8)
    {
      for (int u = 0; u < 8; u++)
      {
        const double  v  = af[((k + 1 + i + u) * q) + k];
        const double *xr = &xj[(k + 1 + i + u) * cols];

        for (int b = 0; b < w; b++)
        {
          r[u][b] += v * xr[b];
        }
      }
    }
    for (int b = 0; b < w; b++)
    {
      c[b] = ((r[0][b] + r[1][b]) + (r[2][b] + r[3][b])) + ((r[4][b] + r[5][b]) + (r[6][b] + r[7][b]));
    }
  }
  for (; i < len; i++)
  {
    const double  v  = af[((k + 1 + i) * q) + k];
    const double *xr = &xj[(k + 1 + i) * cols];

    for (int b = 0; b < w; b++)
    {
      c[b] += v * xr[b];
    }
  }
  block_apply(af, len, q, k, tau, xj, cols, w, c);
}

/** Reflector k of `af` on columns j0..cols-1 of `x`, BLOCK at once along their rows: its rest, `len` long, one block of
    npsum's. */
static void reflected_blocks(const double *af, int len, int q, int k, double tau, double *x, int cols, int j0)
{
  int j = j0;

  for (; (j + BLOCK) <= cols; j += BLOCK)
  {
    block(af, len, q, k, tau, &x[j], cols, BLOCK);
  }
  if (j < cols)
  {
    block(af, len, q, k, tau, &x[j], cols, cols - j);
  }
}

/** The same a column at a time, each sum npsum's of `t` (len doubles): any length. */
static void reflected_columns(const double *af, int len, int q, int k, double tau, double *x, int cols, int j0, double *t)
{
  for (int j = j0; j < cols; j++)
  {
    for (int i = 0; i < len; i++)
    {
      t[i] = af[((k + 1 + i) * q) + k] * x[((k + 1 + i) * cols) + j];
    }
    const double c = tau * (x[(k * cols) + j] + npsum(t, len));

    x[(k * cols) + j] -= c;
    for (int i = 0; i < len; i++)
    {
      x[((k + 1 + i) * cols) + j] -= af[((k + 1 + i) * q) + k] * c;
    }
  }
}

/** Reflector k of `af` (m, q, C-ordered) on columns j0..cols-1 of `x` (m, cols): each column's sum along the
    reflector - its row k and numpy's pairwise sum of the rest (`t` m doubles) - times tau, taken down the reflector;
    BLOCK columns at once along their rows where npsum sums in one block (NP_BLOCK or fewer), its bits a column's alone. */
static void reflected(const double *af, int m, int q, int k, double tau, double *x, int cols, int j0, double *t)
{
  const int len = m - k - 1;

  if (len <= NP_BLOCK)
  {
    reflected_blocks(af, len, q, k, tau, x, cols, j0);
  }
  else
  {
    reflected_columns(af, len, q, k, tau, x, cols, j0, t);
  }
}

/** Extract upper factor `R` and accumulate orthogonal `Q` from Householder factors `af`, `tau`. */
static void qr_extract(const double *restrict af, const double *restrict tau, double *restrict Q, double *restrict R,
                       double *restrict t, int m, int q)
{
  for (int i = 0; i < m; i++)
  {
    for (int j = 0; j < q; j++)
    {
      R[(i * q) + j] = (j >= i) ? af[(i * q) + j] : 0.0;
    }
    for (int j = 0; j < m; j++)
    {
      Q[(i * m) + j] = (i == j) ? 1.0 : 0.0;
    }
  }
  for (int k = q - 1; k >= 0; k--)
  {
    if (tau[k] != 0.0)
    {
      reflected(af, m, q, k, tau[k], Q, m, k, t);
    }
  }
}

/** Reflector k of `af` (m, q) laid as dlarfg lays it - its tau, 0 with nothing under the diagonal - and taken down the
    columns right of it; `t` m doubles. */
static double qr_reflector(double *restrict af, int m, int q, int k, double *restrict t)
{
  const int    len = m - k - 1;
  const double alpha = af[(k * q) + k];
  double       tau = 0.0;

  for (int i = 0; i < len; i++)
  {
    t[i] = af[((k + 1 + i) * q) + k] * af[((k + 1 + i) * q) + k];
  }
  const double xnorm2 = npsum(t, len);

  if (xnorm2 != 0.0)
  {
    const double beta = -copysign(sqrt((alpha * alpha) + xnorm2), alpha);
    const double s = 1.0 / (alpha - beta);

    tau = (beta - alpha) / beta;
    af[(k * q) + k] = beta;
    for (int i = 0; i < len; i++)
    {
      af[((k + 1 + i) * q) + k] *= s;
    }
    reflected(af, m, q, k, tau, af, q, k + 1, t);
  }
  return tau;
}

/** The robot's own Householder QR in numpy's qr's shapes: LAPACK's dgeqr2 and dorg2r step for step - a reflector as
    dlarfg lays it, beta -sign(alpha) times the column's norm, tau (beta - alpha) / beta, the reflector the column
    times 1 / (alpha - beta) - each sum numpy's pairwise (npsum), so that its numpy twin (machine.stack.qp.householder)
    agrees to the bit; no LAPACK, whose Fortran auxiliaries part dgeqrf's bits between Windows and Linux. */
int wbc_qr(const wbc_blas_t *l, wbc_view_t a, int m, int q, double *restrict Q, double *restrict R,
           double *restrict work, int nwork)
{
  const double *restrict a_at = a.at;
  const int              bad = ((m < 0) || (q < 0) || (q > m) || ((int64_t)nwork < (((int64_t)m * q) + m + q))) ? 1 : 0;

  (void)l;
  if (bad == 0)
  {
    double *restrict af = work;
    double *restrict t = &af[m * q];
    double *restrict tau = &t[m];
    for (int i = 0; i < m; i++)
    {
      for (int j = 0; j < q; j++)
      {
        af[(i * q) + j] = a_at[(i * a.s0) + (j * a.s1)];
      }
    }
    for (int k = 0; k < q; k++)
    {
      tau[k] = qr_reflector(af, m, q, k, t);
    }
    qr_extract(af, tau, Q, R, t, m, q);
  }
  return bad;
}
