/** wbc_np.h - numpy's arithmetic from C, operation for operation, as numpy 2.5 and this host's
    libm give it: maximum, minimum, clip and sign; the pairwise sum; the orders its einsums add in
    here (its products are wbc_blas.h's: the robot's own, wbc_fixed.h). ISO C contracts nothing: an fma is
    asked by name. Portable C11, the host's alone. */
#ifndef WBC_NP_H
#define WBC_NP_H

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>

/** Python's max and min: the first unless the second is past it. */
static inline double pymax(double a, double b)
{
  return (b > a) ? b : a;
}

static inline double pymin(double a, double b)
{
  return (b < a) ? b : a;
}

/** The first where it wins, ties too, or is nan: Python's max and min; numpy's but at a tie of
    zeros (npmaximum, npminimum). Pure floating comparisons (a != a in isnan's place: no library
    call) so vector loops keep to floating registers on every target, AVX1 included. */
static inline double npmax(double a, double b)
{
  return (a != a) ? a : ((a >= b) ? a : b);
}

static inline double npmin(double a, double b)
{
  return (a != a) ? a : ((a <= b) ? a : b);
}

/** numpy's maximum and minimum: the first where it wins outright or is nan, else the second -
    at a tie of zeros x86 maxpd/minpd take the second while Arm64 NEON/SVE2 fmax/fmin take +0.0
    for maximum and -0.0 for minimum. */
static inline double npmaximum(double a, double b)
{
#if defined(__aarch64__)
  return (a != a) ? a : ((a > b) ? a : (((a == 0.0) && (b == 0.0)) ? (a + b) : b));
#else
  return (a != a) ? a : ((a > b) ? a : b);
#endif
}

static inline double npminimum(double a, double b)
{
#if defined(__aarch64__)
  return (a != a) ? a : ((a < b) ? a : (((a == 0.0) && (b == 0.0)) ? -((-a) + (-b)) : b));
#else
  return (a != a) ? a : ((a < b) ? a : b);
#endif
}

/** numpy's nan_to_num: nan 0, an infinity the largest finite of its sign. */
static inline double npnan_to_num(double x)
{
  const double clamped = (x > DBL_MAX) ? DBL_MAX : ((x < -DBL_MAX) ? -DBL_MAX : x);

  return (x != x) ? 0.0 : clamped;
}

/** numpy's clip: x below lo lo, above hi hi, else x - a zero kept its sign. */
static inline double npclip(double x, double lo, double hi)
{
  return npmin(npmax(x, lo), hi);
}

/** numpy's remainder (np.mod, npy_divmod): fmod's, moved to the divisor's sign, a zero carrying it. */
static inline double npmod(double a, double b)
{
  const double m = fmod(a, b);

  return (m != 0.0) ? (m + (b * (((b < 0.0) != (m < 0.0)) ? 1.0 : 0.0))) : copysign(0.0, b);
}

/** numpy's power where its loop sees the exponent at stride 0 (DOUBLE_power): 1 / x at -1, 1 at 0,
    sqrt at 0.5, x at 1, x * x at 2, else pow - numpy's npy_pow, the CRT's both. */
static inline double nppow(double x, double y)
{
  return (y == -1.0) ? (1.0 / x)
                    : ((y == 0.0) ? 1.0 : ((y == 0.5) ? sqrt(x) : ((y == 1.0) ? x : ((y == 2.0) ? (x * x) : pow(x, y)))));
}

/** numpy's sign: 1, -1, 0 at either zero, nan at nan. */
static inline double npsign(double x)
{
  return (x != x) ? x : (((x > 0.0) ? 1.0 : 0.0) - ((x < 0.0) ? 1.0 : 0.0));
}

/** Python's sum of floats from its int zero, as CPython 3.12 sums them: the first added to 0, each after by
    Neumaier's compensation, the compensation added at the end where it is non-zero and finite. */
typedef struct
{
  double sum;
  double c;
  int    n;
} pysum_t;

static inline void pysum_add(pysum_t *s, double x)
{
  if (s->n == 0)
  {
    s->sum = 0.0 + x;
  }
  else
  {
    const double t = s->sum + x;

    s->c += (fabs(s->sum) >= fabs(x)) ? ((s->sum - t) + x) : ((x - t) + s->sum);
    s->sum = t;
  }
  s->n++;
}

static inline double pysum_of(const pysum_t *s)
{
  return ((s->c != 0.0) && (isfinite(s->c) != 0)) ? (s->sum + s->c) : s->sum;
}

/** The most numpy's pairwise sum adds as one row: eight running sums up to it, halves over it. */
#define NP_BLOCK 128L
/** The most halvings a pairwise sum holds open: a long's bits. */
#define NP_FRAMES ((size_t)CHAR_BIT * sizeof(long))

/** numpy's pairwise sum of a row of n at stride s, n at most NP_BLOCK: in turn under eight, else eight
    running sums, the tail in turn after them. */
static inline double npblock(const double *a, long n, long s)
{
  double r[8];
  double res;
  long   i;

  if (n < 8)
  {
    res = 0.0;
    for (i = 0; i < n; i++)
    {
      res += a[i * s];
    }
  }
  else
  {
    for (i = 0; i < 8; i++)
    {
      r[i] = a[i * s];
    }
    for (i = 8; i < (n - (n % 8)); i += 8)
    {
      for (long j = 0; j < 8; j++)
      {
        r[j] += a[(i + j) * s];
      }
    }
    res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; i++)
    {
      res += a[i * s];
    }
  }
  return res;
}

/** numpy's pairwise sum of n over NP_BLOCK at stride s: the row halved - its left half a multiple of eight -
    and the halves' sums added, left + right, down to rows of NP_BLOCK at most (npblock). numpy recurses;
    here the same halving is walked with a frame for each half begun on the left, which keeps that half's
    sum till its right one is summed. A half over NP_BLOCK is under half its row and eight more, so fewer
    halvings stand open at once than a long has bits. */
static inline double npsum_halved(const double *a, long n, long s)
{
  double held[NP_FRAMES];  /* a frame's left half's sum, once summed */
  long   rest[NP_FRAMES];  /* its right half's length; 0 once that half is begun */
  long   off = 0;          /* where the next row begins, in elements */
  long   len = n;          /* the row now begun's length */
  int    top = 0;
  double v;

  do
  {
    while (len > NP_BLOCK)
    {
      long n2 = len / 2;

      n2 -= n2 % 8;
      rest[top] = len - n2;
      top++;
      len = n2;
    }
    v = npblock(&a[off * s], len, s);
    off += len;
    while ((top > 0) && (rest[top - 1] == 0))
    {
      top--;
      v = held[top] + v;
    }
    if (top > 0)
    {
      held[top - 1] = v;
      len = rest[top - 1];
      rest[top - 1] = 0;
    }
  } while (top > 0);
  return v;
}

/** numpy's pairwise sum of n at stride s: a row of NP_BLOCK at most as it lies, a longer one by halves. Every row
    walked by halves, GCC read past the end of rows of 12 and 64 where none is read, and setup takes no warning. */
static inline double npsum_s(const double *a, long n, long s)
{
  return (n <= NP_BLOCK) ? npblock(a, n, s) : npsum_halved(a, n, s);
}

/** numpy's sum of a contiguous row, as npsum_s. */
static inline double npsum(const double *a, int n)
{
  return npsum_s(a, n, 1);
}

/** pyhypot's sum of the `m` magnitudes `vec`, `top` the largest and neither 0 nor alone: scaled, squared and summed
    losslessly, a differential correction. */
static inline double pyhypot_of(const double *vec, int m, double top)
{
  double csum = 1.0;
  double frac1 = 0.0;
  double frac2 = 0.0;
  double s;
  double pr_hi;
  double pr_lo;
  double sm_hi;
  double h;
  double scale;
  int    top_e;

  (void)frexp(top, &top_e);
  scale = ldexp(1.0, -top_e);
  for (int i = 0; i < m; i++)
  {
    s = vec[i] * scale;
    pr_hi = s * s;
    pr_lo = fma(s, s, -pr_hi);
    sm_hi = csum + pr_hi;
    frac2 += (csum - sm_hi) + pr_hi;
    csum = sm_hi;
    frac1 += pr_lo;
  }
  h = sqrt(csum - 1.0 + (frac1 + frac2));
  pr_hi = (-h) * h;
  pr_lo = fma(-h, h, -pr_hi);
  sm_hi = csum + pr_hi;
  frac2 += (csum - sm_hi) + pr_hi;
  csum = sm_hi;
  frac1 += pr_lo;
  s = csum - 1.0 + (frac1 + frac2);
  h += s / (2.0 * h);
  return h / scale;
}

/** Python's math.hypot of `n` finite, normal coordinates, eight at most (CPython's vector_norm): an infinity and a
    nan answered as CPython answers them, the rest summed by pyhypot_of. numpy's hypot is C's. */
static inline double pyhypot(const double *x, int n)
{
  double    vec[8];
  double    top = 0.0;
  double    h;
  int       any_nan = 0;
  int       i = 0;
  const int m = (n > 8) ? 8 : n;

  while ((i < m) && (isinf(fabs(x[i])) == 0))
  {
    const double ax = fabs(x[i]);

    if (isnan(ax) != 0)
    {
      any_nan = 1;
    }
    vec[i] = ax;
    top = (ax > top) ? ax : top;
    i++;
  }
  if (i < m)
  {
    h = INFINITY;
  }
  else if (any_nan != 0)
  {
    h = NAN;
  }
  else if ((top == 0.0) || (m == 1))
  {
    h = top;
  }
  else
  {
    h = pyhypot_of(vec, m, top);
  }
  return h;
}

/** A term of a run, a b, added to `acc` - rounded then added, or fused into its add. */
static inline double npterm(double a, double b, double acc, int fused)
{
  return (fused != 0) ? fma(a, b, acc) : (acc + (a * b));
}

/** The orders of a sum as tools.cores.orders.ORDERS has them: in turn, in two SIMD lanes, in four; then the two an Arm fuses
    its products into. */
#define NP_ORDER_TWO       1
#define NP_ORDER_FOUR      2
#define NP_ORDER_FUSED     3
#define NP_ORDER_TWO_FUSED 4
/** Two lanes: how many a pair of doubles fills. */
#define NP_PAIR 2

/** An einsum's run of n terms a[k sa] b[k sb] summed as numpy's sum_of_products sums it here (`order`, an index of
    tools.cores.orders.ORDERS): from zero in turn; or in 2 or 4 SIMD lanes, four vectors a step - the last first -,
    then one at a time, the lanes past its end adding zero, summed across from zero; each product rounded then
    added, or (an Arm's NEON, from index 3) fused into its add. */
static inline double npsumof(const double *a, int sa, const double *b, int sb, int n, int order)
{
  const int fused = (order >= NP_ORDER_FUSED) ? 1 : 0;
  const int v = ((order == NP_ORDER_TWO) || (order == NP_ORDER_TWO_FUSED)) ? NP_PAIR : ((order == NP_ORDER_FOUR) ? 4 : 1);
  const int blocks = n / (4 * v);      /* the runs of four vectors whole */
  double    lanes[4] = {0.0, 0.0, 0.0, 0.0};
  double    acc = 0.0;
  int       t = 0;

  if (v == 1)
  {
    for (int k = 0; k < n; k++)
    {
      acc = npterm(a[k * sa], b[k * sb], acc, fused);
    }
  }
  else
  {
    for (int block = 0; block < blocks; block++)
    {
      for (int k = 0; k < v; k++)
      {
        for (int u = 3; u >= 0; u--)
        {
          lanes[k] = npterm(a[(t + (u * v) + k) * sa], b[(t + (u * v) + k) * sb], lanes[k], fused);
        }
      }
      t += 4 * v;
    }
    for (; t < n; t += v)
    {
      for (int k = 0; k < v; k++)
      {
        lanes[k] = ((t + k) < n) ? npterm(a[(t + k) * sa], b[(t + k) * sb], lanes[k], fused) : (lanes[k] + 0.0);
      }
    }
    acc = 0.0 + ((v == NP_PAIR) ? (lanes[0] + lanes[1]) : ((lanes[0] + lanes[2]) + (lanes[1] + lanes[3])));
  }
  return acc;
}

/** einsum 'nia,ia->n' of six, contiguous: one run of six in numpy's `order` here (wbc_blas_t's einsum[0]). */
static inline double npein6(const double *h, const double *p, int order)
{
  return npsumof(h, 1, p, 1, 6, order);
}

/** numpy's eye: 1 at mode `m`, else 0. */
static inline double npeye(int n, int m)
{
  return (n == m) ? 1.0 : 0.0;
}

/** einsum 'nia,n->ia' of `h` (n, 2, 3) and `w`: each of its six a run down n in numpy's `order` here (wbc_blas_t's
    einsum[1]). */
static inline void npein(int n, const double *h, const double *w, double got[6], int order)
{
  for (int i = 0; i < 6; i++)
  {
    got[i] = npsumof(&h[i], 6, w, 1, n, order);
  }
}

#endif
