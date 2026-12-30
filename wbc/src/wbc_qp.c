/** wbc_qp.c - machine.stack.qp.solve (wbc_qp.h): Goldfarb and Idnani's dual active set on the rows scaled to unit
    norm, the interior point (wbc_qp_interior.c) where it gives up - numpy's arithmetic and the robot's own products
    and solves (wbc_fixed.h) operation for operation, every product in python's order and layout, whoever calls it.
    Portable C11, the host's alone. */
#include "wbc_fixed.h"
#include "wbc_np.h"
#include "wbc_qp.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})
/** A row over by more than TOL (unit-norm) is added; a direction or a multiplier under TINY is none; a row in the span
    of the held ones over by less than LOOSE is met (machine.stack.qp's TOL, TINY, LOOSE). */
#define TOL 1e-9
#define TINY 1e-12
#define LOOSE 1e-5
#define QR_WORK_LIN 65

/** The dual's state: J0 = inv(L)' the Fortran view of inv(L) (Li), N = -A' the view of -A (NA, m by n), d = -b; the
    rows held in order (act, q of them) and their columns of N gathered as python lays them, F-ordered (Nq: row act[j]
    of NA); J0'N (X), its Q (Qb), J = J0 Q (Jb) and R (Rf, n by q, its first q rows the factor); J the view python
    holds, J0 itself with none held; the qr's workspace (qw, nwork). */
typedef struct
{
  const wbc_blas_t *l;
  int               n;
  int               m;
  int               q;
  int               nwork;
  const double     *Li;
  const double     *NA;
  const double     *d;
  double           *Nq;
  double           *X;
  double           *Qb;
  double           *Jb;
  double           *Rf;
  double           *qw;
  int              *act;
  wbc_view_t        J;
} dual_t;

typedef struct
{
  double *restrict As;
  double *restrict NA;
  double *restrict bs;
  double *restrict d;
  double *restrict norm;
  double *restrict met;
  double *restrict sv;
  double          *Lc;
  double          *Li;
  double          *Nq;
  double          *X;
  double          *Qb;
  double          *Jb;
  double          *Rf;
  double *restrict x0;
  double *restrict dv;
  double *restrict z;
  double *restrict r;
  double *restrict t;
  double *restrict ratio;
  double *restrict dg;
  double *restrict gw;
  double *restrict qw;
} qp_ws_t;

/** `count` doubles from `*at` on, the next carve 64-byte aligned. */
static double *carve(double **at, int count)
{
  double *out = *at;

  *at = &out[(count + 7) & ~7];
  return out;
}

/** numpy's argmin of `a` (n): the first least, the first nan before any. */
static int argmin(const double *a, int n)
{
  int best = 0;
  int done = 0;

  for (int i = 1; (i < n) && (done == 0); i++)
  {
    if (a[best] != a[best])
    {
      done = 1;
    }
    else if ((a[i] != a[i]) || (a[i] < a[best]))
    {
      best = i;
    }
    else
    {
      /* keep current best */
    }
  }
  return best;
}

/** numpy's .min() and .max() of `a` (n). */
static double least(const double *a, int n)
{
  double r = a[0];

  for (int i = 1; i < n; i++)
  {
    r = npminimum(r, a[i]);
  }
  return r;
}

static double most_of(const double *a, int n)
{
  double r = a[0];

  for (int i = 1; i < n; i++)
  {
    r = npmaximum(r, a[i]);
  }
  return r;
}

/** machine.stack.qp._factor: J0'N = Q [R; 0], J = J0 Q - J0 itself with none held. 0, or 2 where numpy raises. */
static int factor(dual_t *s)
{
  const int n = s->n;
  const int q = s->q;
  int       err = WBC_QP_MET;

  if (q == 0)
  {
    s->J = VIEW(s->Li, 1, n);
  }
  else
  {
    for (int j = 0; j < q; j++)
    {
      (void)memcpy(&s->Nq[j * n], &s->NA[s->act[j] * n], (size_t)n * sizeof(double));
    }
    wbc_matmul(s->l, VIEW(s->Li, n, 1), VIEW(s->Nq, 1, n), s->X, q, 1, n, n, q);
    err = (wbc_qr(s->l, VIEW(s->X, q, 1), n, q, s->Qb, s->Rf, s->qw, s->nwork) != 0) ? WBC_QP_FAILED : WBC_QP_MET;
  }
  if ((q != 0) && (err == WBC_QP_MET))
  {
    wbc_matmul(s->l, VIEW(s->Li, 1, n), VIEW(s->Qb, n, 1), s->Jb, n, 1, n, n, n);
    s->J = VIEW(s->Jb, n, 1);
  }
  return err;
}

/** The k-th row held let go. */
static void drop(dual_t *s, int k)
{
  for (int j = k; (j + 1) < s->q; j++)
  {
    s->act[j] = s->act[j + 1];
  }
  s->q = s->q - 1;
}

/** Which of the rows held hangs on those before it, by their factor's diagonal (`dg` scratch): -1 none. */
static int dependent(const dual_t *s, double *restrict dg)
{
  const int q = s->q;
  int       loose = -1;

  for (int i = 0; i < q; i++)
  {
    dg[i] = fabs(s->Rf[(i * q) + i]);
  }
  if (q > 0)
  {
    const double hi = most_of(dg, q);

    loose = (least(dg, q) > (1e-9 * ((hi > 1.0) ? hi : 1.0))) ? -1 : argmin(dg, q);
  }
  return loose;
}

/** The rows held factored, each that hangs on those before it let go in turn, until none does. */
static int pair_drop_dep(dual_t *s, double *restrict dg)
{
  int err = WBC_QP_MET;
  int loose = 0;

  while ((err == WBC_QP_MET) && (loose >= 0))
  {
    err = factor(s);
    loose = (err == WBC_QP_MET) ? dependent(s, dg) : -1;
    if (loose >= 0)
    {
      drop(s, loose);
    }
  }
  return err;
}

/** What a solve goes on at, none of the ends of wbc_qp.h (WBC_QP_MET, WBC_QP_UNMET, WBC_QP_FAILED). */
#define GOES_ON (-1)

/** A try of the rows held as equalities: WBC_QP_MET with x and u the minimiser on them, no multiplier negative; GOES_ON
    with the row of the most negative let go; WBC_QP_FAILED where numpy raises. w, t scratch (n). */
static int pair_tried(dual_t *s, const double *restrict x0, double *restrict x, double *restrict u, double *restrict w,
                      double *restrict t, double *restrict gw)
{
  const wbc_blas_t *l = s->l;
  const int         n = s->n;
  const int         q = s->q;
  int               got = GOES_ON;

  wbc_matmul(l, VIEW(s->Nq, n, 1), VIEW(x0, 1, 0), t, 1, 0, q, n, 1);
  for (int j = 0; j < q; j++)
  {
    t[j] = s->d[s->act[j]] - t[j];
  }
  if ((wbc_solve(l, VIEW(s->Rf, 1, q), VIEW(t, 1, 0), q, 1, w, gw) != 0)
      || (wbc_solve(l, VIEW(s->Rf, q, 1), VIEW(w, 1, 0), q, 1, u, gw) != 0))
  {
    got = WBC_QP_FAILED;
  }
  else if (least(u, q) >= 0.0)
  {
    wbc_matmul(l, VIEW(s->Jb, n, 1), VIEW(w, 1, 0), t, 1, 0, n, q, 1);
    for (int i = 0; i < n; i++)
    {
      x[i] = x0[i] + t[i];
    }
    got = WBC_QP_MET;
  }
  else
  {
    drop(s, argmin(u, q));
    got = (factor(s) == WBC_QP_MET) ? GOES_ON : WBC_QP_FAILED;
  }
  return got;
}

/** machine.stack.qp._pair: x and u the minimiser on the rows held as equalities, rows dependent on those before
    them and rows whose multipliers come out negative dropped. 0, or 2 where numpy raises; w, t, dg scratch (n). */
static int pair(dual_t *s, const double *restrict x0, double *restrict x, double *restrict u, double *restrict w,
                double *restrict t, double *restrict dg, double *restrict gw)
{
  const int n = s->n;
  int       got;

  s->q = (s->q > n) ? n : s->q;
  got = (pair_drop_dep(s, dg) == WBC_QP_MET) ? GOES_ON : WBC_QP_FAILED;
  while ((got == GOES_ON) && (s->q != 0))
  {
    got = pair_tried(s, x0, x, u, w, t, gw);
  }
  if (got == GOES_ON)
  {
    (void)memcpy(x, x0, (size_t)n * sizeof(double));     /* no row is held */
    got = WBC_QP_MET;
  }
  return got;
}

static int dual_pick(const dual_t *s, const double *restrict x, double *restrict sv, const double *restrict met)
{
  const int n = s->n;
  const int m = s->m;

  wbc_matmul(s->l, VIEW(s->NA, n, 1), VIEW(x, 1, 0), sv, 1, 0, m, n, 1);
  for (int i = 0; i < m; i++)
  {
    sv[i] = sv[i] - s->d[i];
  }
  for (int j = 0; j < s->q; j++)
  {
    sv[s->act[j]] = INFINITY;
  }
  for (int i = 0; i < m; i++)
  {
    sv[i] = ((met[i] != 0.0) && (sv[i] > -LOOSE)) ? INFINITY : sv[i];
  }
  return argmin(sv, m);
}

static int dual_dir(dual_t *s, int p, const double *restrict x, const double *restrict u, const double *nv,
                    double *restrict dv, double *restrict z, double *restrict r, double *restrict ratio,
                    double *restrict gw, double *t1_out, double *t2_out, int *k_out, double *nx_out)
{
  const wbc_blas_t *l = s->l;
  const int         n = s->n;
  const int         q = s->q;
  int               err;
  int               any = 0;

  wbc_matmul(l, VIEW(s->J.at, s->J.s1, s->J.s0), VIEW(nv, 1, 0), dv, 1, 0, n, n, 1);
  wbc_matmul(l, VIEW(&s->J.at[q * s->J.s1], s->J.s0, s->J.s1), VIEW(&dv[q], 1, 0), z, 1, 0, n, n - q, 1);
  err = ((q != 0) && (wbc_solve(l, VIEW(s->Rf, q, 1), VIEW(dv, 1, 0), q, 1, r, gw) != 0)) ? WBC_QP_FAILED : WBC_QP_MET;
  if (err == WBC_QP_MET)
  {
    const double zn = wbc_dot(l, z, 1, nv, 1, n);

    *nx_out = wbc_dot(l, nv, 1, x, 1, n);

    const double dd = wbc_dot(l, dv, 1, dv, 1, n);

    *t2_out = (zn > (TINY * ((dd > 1.0) ? dd : 1.0))) ? -((*nx_out - s->d[p]) / zn) : INFINITY;
    for (int j = 0; j < q; j++)
    {
      any = ((any != 0) || (r[j] > TINY)) ? 1 : 0;
    }
    *k_out = -1;
    *t1_out = INFINITY;
  }
  if (any != 0)
  {
    for (int j = 0; j < q; j++)
    {
      ratio[j] = (r[j] > TINY) ? (u[j] / r[j]) : INFINITY;
    }
    *k_out = argmin(ratio, q);
    *t1_out = ratio[*k_out];
  }
  return err;
}

/** The step to row `p` taken: WBC_QP_MET with it held, GOES_ON with row `k` let go on the way, WBC_QP_UNMET where none is
    long enough, WBC_QP_FAILED where numpy raises. */
static int dual_take_step(dual_t *s, int p, double t1, double t2, int k, double *up, double *restrict x,
                          double *restrict u, const double *restrict z, const double *restrict r)
{
  const int    n = s->n;
  const int    q = s->q;
  const double tt = (t2 < t1) ? t2 : t1;
  const bool   ends = tt != INFINITY;
  int          res = WBC_QP_MET;

  if (ends && (t2 < INFINITY))
  {
    for (int i = 0; i < n; i++)
    {
      x[i] = x[i] + (tt * z[i]);
    }
  }
  if (ends)
  {
    for (int j = 0; j < q; j++)
    {
      u[j] = u[j] - (tt * r[j]);
    }
    *up = *up + tt;
  }
  if (!ends)
  {
    res = WBC_QP_UNMET;
  }
  else if (t2 <= t1)
  {
    s->act[q] = p;
    s->q = q + 1;
    u[q] = *up;
    res = factor(s);
  }
  else
  {
    drop(s, k);
    for (int j = k; j < (q - 1); j++)
    {
      u[j] = u[j + 1];
    }
    res = (factor(s) == WBC_QP_MET) ? GOES_ON : WBC_QP_FAILED;
  }
  return res;
}

/** Row `p` brought in, step after step, `limit` of them in all (`steps`): WBC_QP_MET with it held or, no way there, let be
    (`met`); WBC_QP_UNMET past them or where it cannot be; WBC_QP_FAILED where numpy raises. */
static int dual_advance(dual_t *s, const double *restrict x0, int limit, int *steps, int p,
                        double *restrict x, double *restrict u, double *restrict dv, double *restrict z,
                        double *restrict r, double *restrict t, double *restrict ratio, double *restrict dg,
                        double *restrict met, double *restrict gw)
{
  const double *nv = &s->NA[p * s->n];
  double        up = 0.0;
  int           res = GOES_ON;

  while (res == GOES_ON)
  {
    double t1 = INFINITY;
    double t2 = INFINITY;
    double nx = 0.0;
    int    k = -1;

    *steps = *steps + 1;
    res = (*steps > limit) ? WBC_QP_UNMET : dual_dir(s, p, x, u, nv, dv, z, r, ratio, gw, &t1, &t2, &k, &nx);
    if (res != WBC_QP_MET)
    {
      /* Ended already. */
    }
    else if ((t2 == INFINITY) && (-(nx - s->d[p]) < LOOSE))
    {
      met[p] = 1.0;
      res = pair(s, x0, x, u, ratio, t, dg, gw);
    }
    else
    {
      res = dual_take_step(s, p, t1, t2, k, &up, x, u, z, r);
    }
  }
  return res;
}

/** machine.stack.qp._dual on the rows kept: 0 with x, the rows held (s->act, s->q) and their multipliers u, 1 where it
    gives up (python's None), 2 where numpy raises; sv (m), met (m) and the rest (n) scratch. */
static int dual(dual_t *s, const double *restrict x0, int most, double *restrict x, double *restrict u,
                double *restrict sv, double *restrict dv, double *restrict z, double *restrict r, double *restrict t,
                double *restrict ratio, double *restrict dg, double *restrict met, double *restrict gw)
{
  const int n = s->n;
  const int m = s->m;
  const int limit = (most > 0) ? most : (10 * (n + m));
  int       steps = 0;
  int       got;
  int       done = 0;

  for (int i = 0; i < m; i++)
  {
    met[i] = 0.0;
  }
  got = pair(s, x0, x, u, ratio, t, dg, gw);
  while ((got == 0) && (done == 0))
  {
    const int p = dual_pick(s, x, sv, met);

    if (sv[p] >= -TOL)
    {
      done = 1;
    }
    else
    {
      got = dual_advance(s, x0, limit, &steps, p, x, u, dv, z, r, t, ratio, dg, met, gw);
    }
  }
  return got;
}

static void qp_carve(int n, int m, double *work, double **w_out, qp_ws_t *ws)
{
  double *w = work;

  ws->As = carve(&w, m * n);
  ws->NA = carve(&w, m * n);
  ws->bs = carve(&w, m + 1);
  ws->d = carve(&w, m + 1);
  ws->norm = carve(&w, m + 1);
  ws->met = carve(&w, m + 1);
  ws->sv = carve(&w, m + 1);
  ws->Lc = carve(&w, n * n);
  ws->Li = carve(&w, n * n);
  ws->Nq = carve(&w, n * n);
  ws->X = carve(&w, n * n);
  ws->Qb = carve(&w, n * n);
  ws->Jb = carve(&w, n * n);
  ws->Rf = carve(&w, n * n);
  ws->x0 = carve(&w, n);
  ws->dv = carve(&w, n);
  ws->z = carve(&w, n);
  ws->r = carve(&w, n);
  ws->t = carve(&w, n);
  ws->ratio = carve(&w, n);
  ws->dg = carve(&w, n);
  ws->gw = carve(&w, (4 * (n * n)) + 8);
  ws->qw = carve(&w, ((2 * (n * n)) + (QR_WORK_LIN * n)) + 64);
  *w_out = w;
}

static int qp_scale_rows(const double *restrict A, const double *restrict b, int n, int m, qp_ws_t *ws, int *mk_out)
{
  int err = WBC_QP_MET;
  int mk = 0;

  for (int i = 0; (i < m) && (err == WBC_QP_MET); i++)
  {
    for (int j = 0; j < n; j++)
    {
      ws->dv[j] = A[(i * n) + j] * A[(i * n) + j];
    }
    ws->norm[i] = sqrt(npsum(ws->dv, n));
    if ((ws->norm[i] < TINY) && (b[i] < -TOL))
    {
      err = WBC_QP_UNMET; /* no row, and asked past nothing */
    }
  }
  const int rows = (err == WBC_QP_MET) ? m : 0;

  for (int i = 0; i < rows; i++)
  {
    if (ws->norm[i] >= TINY)
    {
      for (int j = 0; j < n; j++)
      {
        ws->As[(mk * n) + j] = A[(i * n) + j] / ws->norm[i];
        ws->NA[(mk * n) + j] = -ws->As[(mk * n) + j];
      }
      ws->bs[mk] = b[i] / ws->norm[i];
      ws->d[mk] = -ws->bs[mk];
      mk++;
    }
  }
  *mk_out = mk;
  return err;
}

static void qp_warm_start(int n, int m, const int *restrict warm, int nwarm, const double *restrict norm,
                          dual_t *s, int *restrict act)
{
  s->q = 0;
  for (int k = 0; k < nwarm; k++)
  {
    const int wi = warm[k];
    int       fi = 0;
    int       seen = 0;

    if ((wi < 0) || (wi >= m) || !(norm[wi] >= TINY))
    {
      continue; /* no row of these */
    }
    for (int i = 0; i < wi; i++)
    {
      fi += (norm[i] >= TINY) ? 1 : 0;
    }
    for (int j = 0; j < s->q; j++)
    {
      seen = ((seen != 0) || (act[j] == fi)) ? 1 : 0;
    }
    if ((seen == 0) && (s->q < n))
    {
      act[s->q] = fi;
      s->q++;
    }
  }
}

static void qp_init_dual(dual_t *s, const wbc_blas_t *l, int n, int mk, const qp_ws_t *ws, int *restrict act)
{
  s->l = l;
  s->n = n;
  s->m = mk;
  s->nwork = ((2 * (n * n)) + (QR_WORK_LIN * n)) + 64;
  s->Li = ws->Li;
  s->NA = ws->NA;
  s->d = ws->d;
  s->Nq = ws->Nq;
  s->X = ws->X;
  s->Qb = ws->Qb;
  s->Jb = ws->Jb;
  s->Rf = ws->Rf;
  s->qw = ws->qw;
  s->act = act;
}

static void qp_unscale(int m, int nact, const double *restrict norm, int *restrict act, double *restrict u)
{
  for (int k = 0; k < nact; k++)
  {
    int fi = -1;
    int orig = 0;

    for (int i = 0; (i < m) && (fi < act[k]); i++)
    {
      if (norm[i] >= TINY)
      {
        fi++;
        orig = i;
      }
    }
    act[k] = orig;
    u[k] = u[k] / norm[orig];
  }
}

static int qp_run(const wbc_blas_t *l, const double *restrict H, const double *restrict g, int n, int m,
                  int mk, const int *restrict warm, int nwarm, int most, qp_ws_t *ws, double *w,
                  double *restrict x, int *restrict act, int *restrict nact, double *restrict u)
{
  const bool rows = mk != 0;
  dual_t     s;
  int        got = WBC_QP_MET;

  qp_warm_start(n, m, warm, nwarm, ws->norm, &s, act);
  wbc_matmul(l, VIEW(ws->Li, n, 1), VIEW(g, 1, 0), ws->t, 1, 0, n, n, 1);
  wbc_matmul(l, VIEW(ws->Li, 1, n), VIEW(ws->t, 1, 0), ws->x0, 1, 0, n, n, 1);
  for (int i = 0; i < n; i++)
  {
    ws->x0[i] = -ws->x0[i];
  }
  if (rows)
  {
    qp_init_dual(&s, l, n, mk, ws, act);
    got = dual(&s, ws->x0, most, x, u, ws->sv, ws->dv, ws->z, ws->r, ws->t, ws->ratio, ws->dg, ws->met, ws->gw);
  }
  else
  {
    (void)memcpy(x, ws->x0, (size_t)n * sizeof(double));
  }
  /* the dual's answer held to every row; where it gives up or leaves one, the interior point's */
  if (rows && (got == WBC_QP_MET))
  {
    wbc_matmul(l, VIEW(ws->As, n, 1), VIEW(x, 1, 0), ws->sv, 1, 0, mk, n, 1);
    for (int i = 0; i < mk; i++)
    {
      ws->sv[i] = ws->sv[i] - ws->bs[i];
    }
    got = (most_of(ws->sv, mk) > LOOSE) ? WBC_QP_UNMET : WBC_QP_MET;
    *nact = s.q;
  }
  if ((got != WBC_QP_MET) && (got != WBC_QP_FAILED))
  {
    got = wbc_qp_interior(l, H, g, ws->As, ws->bs, n, mk, x, act, nact, u, w);
  }
  if (!rows)
  {
    /* none to hold */
  }
  else if (got == WBC_QP_MET)
  {
    qp_unscale(m, *nact, ws->norm, act, u);
  }
  else
  {
    *nact = 0;
  }
  return got;
}

int wbc_qp_solve(const wbc_blas_t *given, const double *restrict H, const double *restrict g,
                 const double *restrict A, const double *restrict b, int n, int m, const int *restrict warm, int nwarm,
                 int most, double *restrict x, int *restrict act, int *restrict nact, double *restrict u, double *work)
{
  /* the robot's own kernels on every caller's step, as its twin machine.stack.qp computes */
  const wbc_blas_t *l = &wbc_blas_own;
  const bool        laid = (n >= 1) && (n <= WBC_QP_N) && (m >= 0) && (m <= WBC_QP_M);
  double           *w = work;
  qp_ws_t           ws;
  int               mk = 0;
  int               ret;

  (void)given;

  *nact = 0;
  if (laid)
  {
    qp_carve(n, m, work, &w, &ws);
  }
  if (!laid)
  {
    ret = WBC_QP_FAILED;
  }
  else if (m == 0)
  {
    for (int i = 0; i < n; i++)
    {
      ws.t[i] = -g[i];
    }
    ret = (wbc_solve(l, VIEW(H, n, 1), VIEW(ws.t, 1, 0), n, 1, x, ws.gw) != 0) ? WBC_QP_FAILED : WBC_QP_MET;
  }
  else if (qp_scale_rows(A, b, n, m, &ws, &mk) != WBC_QP_MET)
  {
    ret = WBC_QP_UNMET;
  }
  else if ((wbc_potrf(l, VIEW(H, n, 1), n, ws.Lc, ws.gw) != 0) || (wbc_inv(l, VIEW(ws.Lc, n, 1), n, ws.Li, ws.gw) != 0))
  {
    ret = WBC_QP_FAILED;
  }
  else
  {
    ret = qp_run(l, H, g, n, m, mk, warm, nwarm, most, &ws, w, x, act, nact, u);
  }
  return ret;
}
