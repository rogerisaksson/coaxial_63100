/** wbc_qp_interior.c - machine.stack.qp.interior (wbc_qp.h): Mehrotra's predictor-corrector where the dual active
    set gives up - numpy's arithmetic and the robot's own products and solves (wbc_fixed.h) operation for operation,
    every product in python's order and layout, whoever calls it. Portable C11, the host's alone. */
#include "wbc_fixed.h"
#include "wbc_np.h"
#include "wbc_qp.h"
#include "wbc_libm.h"

#include <math.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})
/** The predictor-corrector's steps at most (machine.stack.qp.interior's `most`). */
#define STEPS 60
/** Mehrotra fraction-to-the-boundary step damping (`qp.STEP_BACK`). */
#define WBC_QP_STEP_BACK 0.99

/** What the Newton step reads: A (m by n, the rows scaled), the residuals rd (n) and rp (m), the slacks s and
    multipliers lam (m), D = lam / s, the Cholesky factor C (n by n); w1 (m), w2 (n), t (n) and gw scratch. */
typedef struct
{
  const wbc_blas_t      *l;
  int                    n;
  int                    m;
  const double *restrict A;
  const double *restrict rd;
  const double *restrict rp;
  const double *restrict s;
  const double *restrict lam;
  const double *restrict D;
  const double *restrict C;
  double *restrict       w1;
  double *restrict       w2;
  double *restrict       t;
  double *restrict       gw;
} newton_t;

typedef struct
{
  double *restrict rd;
  double *restrict rp;
  double *restrict s;
  double *restrict lam;
  double *restrict D;
  double *restrict Ad;
  double *restrict K;
  double *restrict Kt;
  double *restrict C;
  double *restrict dx;
  double *restrict dl;
  double *restrict ds;
  double *restrict w1;
  double *restrict w2;
  double *restrict t;
  double *restrict rc;
  double *restrict la;
  double *restrict gw;
} qp_int_ws_t;

/** `count` doubles from `*at` on, the next carve 64-byte aligned. */
static double *carve(double **at, int count)
{
  double *out = *at;

  *at = &out[(count + 7) & ~7];
  return out;
}

static void int_carve(int n, int m, double *work, double **w_out, qp_int_ws_t *ws)
{
  double *w = work;

  ws->rd = carve(&w, n);
  ws->rp = carve(&w, m + 1);
  ws->s = carve(&w, m + 1);
  ws->lam = carve(&w, m + 1);
  ws->D = carve(&w, m + 1);
  ws->Ad = carve(&w, (m * n) + 1);
  ws->K = carve(&w, n * n);
  ws->Kt = carve(&w, n * n);
  ws->C = carve(&w, n * n);
  ws->dx = carve(&w, n);
  ws->dl = carve(&w, m + 1);
  ws->ds = carve(&w, m + 1);
  ws->w1 = carve(&w, m + 1);
  ws->w2 = carve(&w, n);
  ws->t = carve(&w, n);
  ws->rc = carve(&w, m + 1);
  ws->la = carve(&w, m + 1);
  ws->gw = carve(&w, (4 * (n * n)) + 8);
  *w_out = w;
}

/** numpy's .max() of `a` (n). */
static double most_of(const double *a, int n)
{
  double r = a[0];

  for (int i = 1; i < n; i++)
  {
    r = npmaximum(r, a[i]);
  }
  return r;
}

/** machine.stack.qp.interior's newton: the step dx (n), dl and ds (m) for the complementarity residual rc (m). 0, or
    2 where numpy raises. */
static int newton(const newton_t *k, const double *restrict rc, double *restrict dx, double *restrict dl,
                  double *restrict ds)
{
  const int              n = k->n;
  const int              m = k->m;
  const double *restrict rd = k->rd;
  const double *restrict rp = k->rp;
  const double *restrict s = k->s;
  const double *restrict lam = k->lam;
  const double *restrict D = k->D;
  double *restrict       w1 = k->w1;
  double *restrict       w2 = k->w2;
  int                    err = 0;

  for (int i = 0; i < m; i++)
  {
    w1[i] = (D[i] * rp[i]) - (rc[i] / s[i]);
  }
  wbc_matmul(k->l, VIEW(k->A, 1, n), VIEW(w1, 1, 0), w2, 1, 0, n, m, 1);
  for (int i = 0; i < n; i++)
  {
    w2[i] = -rd[i] - w2[i];
  }
  if ((wbc_solve(k->l, VIEW(k->C, n, 1), VIEW(w2, 1, 0), n, 1, k->t, k->gw) != 0)
      || (wbc_solve(k->l, VIEW(k->C, 1, n), VIEW(k->t, 1, 0), n, 1, dx, k->gw) != 0))
  {
    err = 2;
  }
  else
  {
    wbc_matmul(k->l, VIEW(k->A, n, 1), VIEW(dx, 1, 0), dl, 1, 0, m, n, 1);
    for (int i = 0; i < m; i++)
    {
      dl[i] = (D[i] * (dl[i] + rp[i])) - (rc[i] / s[i]);
      ds[i] = -(rc[i] + (s[i] * dl[i])) / lam[i];
    }
  }
  return err;
}

/** machine.stack.qp.interior's reach: how far along dv keeps v (m) positive, 1 at most. */
static double reach(const double *v, const double *dv, int m)
{
  double r = INFINITY;
  int    any = 0;

  for (int i = 0; i < m; i++)
  {
    if (dv[i] < 0.0)
    {
      const double val = -v[i] / dv[i];

      r = (any != 0) ? npminimum(r, val) : val;
      any = 1;
    }
  }
  return (any != 0) ? ((r < 1.0) ? r : 1.0) : 1.0;
}

static int int_done(const wbc_blas_t *l, const double *restrict H, const double *restrict g,
                    const double *restrict A, const double *restrict b, int n, int m, double scale,
                    const double *restrict x, qp_int_ws_t *ws, int *restrict act, int *restrict nact,
                    double *restrict u, double *mu_out)
{
  double mu;

  wbc_matmul(l, VIEW(H, n, 1), VIEW(x, 1, 0), ws->rd, 1, 0, n, n, 1);
  wbc_matmul(l, VIEW(A, 1, n), VIEW(ws->lam, 1, 0), ws->w2, 1, 0, n, m, 1);
  for (int i = 0; i < n; i++)
  {
    ws->rd[i] = (ws->rd[i] + g[i]) + ws->w2[i];
    ws->t[i] = fabs(ws->rd[i]);
  }
  wbc_matmul(l, VIEW(A, n, 1), VIEW(x, 1, 0), ws->rp, 1, 0, m, n, 1);
  for (int i = 0; i < m; i++)
  {
    ws->rp[i] = (ws->rp[i] + ws->s[i]) - b[i];
    ws->w1[i] = fabs(ws->rp[i]);
  }
  mu = wbc_dot(l, ws->s, 1, ws->lam, 1, m) / (double)m;
  *mu_out = mu;
  const int done = ((most_of(ws->t, n) < (1e-8 * scale)) && (most_of(ws->w1, m) < (1e-8 * scale)) && (mu < (1e-10 * scale)))
                     ? 1
                     : 0;
  const int rows = (done != 0) ? m : 0;

  for (int i = 0; i < rows; i++)
  {
    if (ws->s[i] < (1e-6 * scale))
    {
      act[*nact] = i;
      u[*nact] = ws->lam[i];
      *nact = *nact + 1;
    }
  }
  return done;
}

static int int_kkt_chol(const wbc_blas_t *l, const double *restrict H, const double *restrict A, int n, int m,
                        qp_int_ws_t *ws)
{
  static const double ties[4] = {0.0, 1e-12, 1e-9, 1e-6};
  int                 found = 0;
  double              dmax;

  for (int i = 0; i < m; i++)
  {
    ws->D[i] = ws->lam[i] / ws->s[i];
    for (int j = 0; j < n; j++)
    {
      ws->Ad[(i * n) + j] = A[(i * n) + j] * ws->D[i];
    }
  }
  wbc_matmul(l, VIEW(A, 1, n), VIEW(ws->Ad, n, 1), ws->K, n, 1, n, m, n);
  for (int i = 0; i < n; i++)
  {
    for (int j = 0; j < n; j++)
    {
      ws->K[(i * n) + j] = H[(i * n) + j] + ws->K[(i * n) + j];
    }
    ws->t[i] = ws->K[(i * n) + i];
  }
  dmax = most_of(ws->t, n);
  for (int c = 0; (c < 4) && (found == 0); c++)
  {
    const double tie = ties[c] * dmax;

    for (int i = 0; i < n; i++)
    {
      for (int j = 0; j < n; j++)
      {
        ws->Kt[(i * n) + j] = ws->K[(i * n) + j] + (tie * ((i == j) ? 1.0 : 0.0));
      }
    }
    found = (wbc_potrf(l, VIEW(ws->Kt, n, 1), n, ws->C, ws->gw) == 0) ? 1 : 0;
  }
  return found;
}

static int int_step(const newton_t *k, int n, int m, double mu, qp_int_ws_t *ws, double *restrict x)
{
  int err;

  for (int i = 0; i < m; i++)
  {
    ws->rc[i] = ws->s[i] * ws->lam[i];
  }
  /* the predictor, then the corrector, then the step: a solve through C numpy refuses, none, as where Cholesky refuses K
     (machine.stack.qp.interior) */
  err = (newton(k, ws->rc, ws->dx, ws->dl, ws->ds) != 0) ? 1 : 0;
  if (err == 0)
  {
    const double as = reach(ws->s, ws->ds, m);
    const double al = reach(ws->lam, ws->dl, m);
    const double a = (al < as) ? al : as;

    for (int i = 0; i < m; i++)
    {
      ws->w1[i] = ws->s[i] + (a * ws->ds[i]);
      ws->la[i] = ws->lam[i] + (a * ws->dl[i]);
    }
    const double sigma = wbc_cube((wbc_dot(k->l, ws->w1, 1, ws->la, 1, m) / (double)m) / mu);

    for (int i = 0; i < m; i++)
    {
      ws->rc[i] = ((ws->s[i] * ws->lam[i]) + (ws->ds[i] * ws->dl[i])) - (sigma * mu);
    }
    err = (newton(k, ws->rc, ws->dx, ws->dl, ws->ds) != 0) ? 1 : 0;
  }
  if (err == 0)
  {
    const double as = reach(ws->s, ws->ds, m);
    const double al = reach(ws->lam, ws->dl, m);
    const double a = WBC_QP_STEP_BACK * ((al < as) ? al : as);

    for (int i = 0; i < n; i++)
    {
      x[i] = x[i] + (a * ws->dx[i]);
    }
    for (int i = 0; i < m; i++)
    {
      ws->lam[i] = ws->lam[i] + (a * ws->dl[i]);
      ws->s[i] = ws->s[i] + (a * ws->ds[i]);
    }
  }
  return err;
}

static double int_init(const wbc_blas_t *l, const double *restrict A, const double *restrict b, int n, int m,
                       const double *restrict x, qp_int_ws_t *ws)
{
  const double ga = most_of(ws->t, n);
  double       ba;

  for (int i = 0; i < m; i++)
  {
    ws->rp[i] = fabs(b[i]);
  }
  ba = most_of(ws->rp, m);
  wbc_matmul(l, VIEW(A, n, 1), VIEW(x, 1, 0), ws->rp, 1, 0, m, n, 1);
  for (int i = 0; i < m; i++)
  {
    ws->s[i] = npmaximum(b[i] - ws->rp[i], 1.0);
    ws->lam[i] = 1.0;
  }
  return 1.0 + ((ba > ga) ? ba : ga);
}

int wbc_qp_interior(const wbc_blas_t *given, const double *restrict H, const double *restrict g,
                    const double *restrict A, const double *restrict b, int n, int m, double *restrict x,
                    int *restrict act, int *restrict nact, double *restrict u, double *work)
{
  /* the robot's own kernels on every caller's step, as its twin machine.stack.qp computes */
  const wbc_blas_t *l = &wbc_blas_own;
  double           *w = work;
  qp_int_ws_t       ws;
  const int         steps = (m == 0) ? 0 : STEPS;
  int               ret = WBC_QP_UNMET;
  int               done = 0;

  (void)given;
  int_carve(n, m, work, &w, &ws);
  *nact = 0;
  for (int i = 0; i < n; i++)
  {
    x[i] = 0.0;
    ws.t[i] = fabs(g[i]);
  }
  if (m == 0)
  {
    for (int i = 0; i < n; i++)
    {
      ws.t[i] = -g[i];
    }
    ret = (wbc_solve(l, VIEW(H, n, 1), VIEW(ws.t, 1, 0), n, 1, x, ws.gw) != 0) ? WBC_QP_FAILED : WBC_QP_MET;
  }
  const newton_t k = {l, n, m, A, ws.rd, ws.rp, ws.s, ws.lam, ws.D, ws.C, ws.w1, ws.w2, ws.t, ws.gw};
  const double   scale = (m == 0) ? 0.0 : int_init(l, A, b, n, m, x, &ws);

  for (int it = 0; (it < steps) && (done == 0); it++)
  {
    double mu = 0.0;

    if (int_done(l, H, g, A, b, n, m, scale, x, &ws, act, nact, u, &mu) != 0)
    {
      ret = WBC_QP_MET;
      done = 1;
    }
    else if ((int_kkt_chol(l, H, A, n, m, &ws) == 0) || (int_step(&k, n, m, mu, &ws, x) != 0))
    {
      done = 1;
    }
    else
    {
      /* continue predictor-corrector loop */
    }
  }
  return ret;
}
