/** wbc_rounds.c - the step's solve (wbc_step.h): machine.stack.wrench's _bounds and _within, numpy's arithmetic
    and numpy's own OpenBLAS (wbc_blas.h) operation for operation. Portable C11, the host's alone. */
#include "wbc_np.h"
#include "wbc_qp.h"
#include "wbc_rounds.h"
#include "wbc_libm_arc.h"

#include <stdbool.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

typedef struct
{
  double *Hr;
  double *gr;
  double *K;
  double *A;
  double *b;
  double *ng;
  double *ones;
  double *mult;
  double *T;
  double *ht;
  double *pS;
  double *sumH;
  double *sumg;
  double *rest;
  double *own;
} within_ws_t;

/** Sole horizontal floor frame `Rh` (row-major 3x3: right, world up, forward on floor) from sole rotation `R`. */
static void floor_frame(const double *R, double Rh[9])
{
  const double ax = R[2];
  const double az = R[8];
  const double dn = sqrt((ax * ax) + (az * az));
  const double ok = (dn > 1e-12) ? 1.0 : 0.0;
  const double safe = dn + (1.0 - ok);
  const double cz = (ok * (az / safe)) + (1.0 - ok);
  const double sz = ok * (ax / safe);

  Rh[0] = cz;
  Rh[1] = 0.0;
  Rh[2] = sz;
  Rh[3] = 0.0;
  Rh[4] = 1.0;
  Rh[5] = 0.0;
  Rh[6] = -sz;
  Rh[7] = 0.0;
  Rh[8] = cz;
}

/** machine.stack.wrench._solved: K^-1 rhs (rhs a view, nu by m), K ridged on its `free` unknowns where
    it has no inverse; 1 where even that raises. `K` is changed by a ridge. */
static int solved(const wbc_step_t *p, double *K, int nu, wbc_view_t rhs, int m, const double *free_w, double *x,
                  double *work)
{
  int got = wbc_solve(&p->blas, VIEW(K, nu, 1), rhs, nu, m, x, work);

  if (got != 0)
  {
    double most = K[0];

    for (int i = 1; i < nu; i++)
    {
      most = npmax(most, K[(i * nu) + i]);
    }
    for (int i = 0; i < nu; i++)
    {
      for (int j = 0; j < nu; j++)
      {
        K[(i * nu) + j] = K[(i * nu) + j] + ((i == j) ? ((free_w[i] * p->ridge) * most) : 0.0);
      }
    }
    got = wbc_solve(&p->blas, VIEW(K, nu, 1), rhs, nu, m, x, work);
  }
  return got;
}

/** One row of A u <= b laid zeroed, its right-hand side `c`: the row. */
static double *row(double *A, double *b, int *m, int nu, double c)
{
  double *a = &A[(*m) * nu];

  (void)memset(a, 0, (size_t)nu * sizeof(double));
  b[*m] = c;
  *m += 1;
  return a;
}

/** Lay standing sole `k`'s bounds into A u <= b. */
static void bounds_sole(const wbc_step_t *p, const wbc_geo_t *g, int k, const double cone[16][2], double *A,
                        double *b, int *m)
{
  const int     nu = g->nu;
  const int     fy = (6 * k) + 4;
  const double  e = g->edges[k];
  const double  muk = g->mu[k];
  const double *R = g->frames[k];
  const double  hi0 = p->room[1] * (1.0 - (2.0 * pymax(e, 0.0)));
  const double  lo0 = (-p->room[1]) * (1.0 - (2.0 * pymax(-e, 0.0)));
  const double  cj[3] = {0.0, muk * p->yaw_m, p->room[0]};
  double        Rh[9];
  double       *a;

  floor_frame(R, Rh);
  a = row(A, b, m, nu, 0.0);
  a[fy] = -1.0;
  for (int q = 0; q < 16; q++)
  {
    a = row(A, b, m, nu, 0.0);
    a[(6 * k) + 3] = (cone[q][0] * Rh[0]) + (cone[q][1] * Rh[2]);
    a[(6 * k) + 5] = (cone[q][0] * Rh[6]) + (cone[q][1] * Rh[8]);
    a[fy] = -muk;
  }
  a = row(A, b, m, nu, 0.0);
  for (int i = 0; i < 3; i++)
  {
    a[(6 * k) + i] = R[3 * i];
  }
  a[fy] = -hi0;
  a = row(A, b, m, nu, 0.0);
  for (int i = 0; i < 3; i++)
  {
    a[(6 * k) + i] = -R[3 * i];
  }
  a[fy] = lo0;
  for (int j = 1; j < 3; j++)
  {
    a = row(A, b, m, nu, 0.0);
    for (int i = 0; i < 3; i++)
    {
      a[(6 * k) + i] = R[(3 * i) + j];
    }
    a[fy] = -cj[j];
    a = row(A, b, m, nu, 0.0);
    for (int i = 0; i < 3; i++)
    {
      a[(6 * k) + i] = -R[(3 * i) + j];
    }
    a[fy] = -cj[j];
  }
}

/** Lay contact `i`'s push and friction bounds into A u <= b. */
static void bounds_contact(const wbc_step_t *p, const wbc_geo_t *g, int i, double bear, double pressed_i,
                           const double cone[16][2], double *A, double *b, int *m)
{
  const int    nu = g->nu;
  const int    fy = p->nu0 + (3 * i) + 1;
  const int    f[2] = {p->nu0 + (3 * i), p->nu0 + (3 * i) + 2};
  const double sliding = g->slips[3 * i];
  const double sv[2] = {g->slips[(3 * i) + 1], g->slips[(3 * i) + 2]};
  const double den = pymax(wbc_hypot(sv[0], sv[1]), 1e-12);
  const double top = (pressed_i != 0.0) ? pymax(pymin(bear + p->grow_n, g->caps[i]) * g->give, 0.0) : 0.0;
  const double low = ((pressed_i != 0.0) && (sliding > 0.0)) ? pymax(pymin(bear - p->grow_n, g->caps[i]) * g->give, 0.0) : 0.0;
  double      *a;

  a = row(A, b, m, nu, -low);
  a[fy] = -1.0;
  a = row(A, b, m, nu, top);
  a[fy] = 1.0;
  if (sliding > 0.0)
  {
    for (int t = 0; t < 2; t++)
    {
      const double c = (p->mu * sv[t]) / den;

      a = row(A, b, m, nu, 0.0);
      a[f[t]] = 1.0;
      a[fy] = c;
      a = row(A, b, m, nu, 0.0);
      a[f[t]] = -1.0;
      a[fy] = -c;
    }
  }
  else
  {
    const double rh = sqrt(0.5);
    const double c8 = sqrt(0.5 + (0.5 * rh));
    const double cos16 = sqrt(0.5 + (0.5 * c8));

    for (int q = 0; q < 16; q++)
    {
      a = row(A, b, m, nu, 0.0);
      a[f[0]] = cone[q][0];
      a[f[1]] = cone[q][1];
      a[fy] = -(p->mu * cos16);
    }
  }
}

/** machine.stack.wrench._bounds: each standing sole's bounds and each contact's as rows A u <= b, in its order; their
    count. */
static int bounds(const wbc_step_t *p, const wbc_geo_t *g, const double *bears, const double *pressed, double *A,
                  double *b)
{
  const int    nc = g->k3 / 3;
  const double rh = sqrt(0.5);
  const double c8 = sqrt(0.5 + (0.5 * rh));
  const double s8 = sqrt(0.5 - (0.5 * rh));
  const double cone[16][2] = {{1.0, 0.0}, {c8, s8},     {rh, rh},     {s8, c8},     {0.0, 1.0},  {-s8, c8},
                              {-rh, rh},  {-c8, s8},    {-1.0, 0.0},  {-c8, -s8},   {-rh, -rh},  {-s8, -c8},
                              {0.0, -1.0}, {s8, -c8},   {rh, -rh},    {c8, -s8}};
  int          m = 0;

  for (int k = 0; k < 2; k++)
  {
    if (g->stance[k] > 0.0)
    {
      bounds_sole(p, g, k, cone, A, b, &m);
    }
  }
  for (int i = 0; i < nc; i++)
  {
    bounds_contact(p, g, i, bears[i], pressed[i], cone, A, b, &m);
  }
  return m;
}

/** The least squares within the rows (m of them, A u <= b) by the stack's dual active set, the height's band - the
    last two - let go where nothing meets them: 0, 1 where none meets it, 2 where numpy would raise. */
static int answered(wbc_step_t *p, const double *H, const double *ng, const double *A, const double *b, int nu, int m,
                    int banded, double *at, int *act, double *mult, double *work)
{
  int nact = 0;
  int got;

  act[0] = 0;
  got = wbc_qp_solve(&p->blas, H, ng, A, b, nu, m, NULL, 0, 0, at, act, &nact, mult, work);
  if ((got == 1) && (banded != 0))
  {
    got = wbc_qp_solve(&p->blas, H, ng, A, b, nu, m - 2, NULL, 0, 0, at, act, &nact, mult, work);
  }
  return ((got == 0) && (nact > 0)) ? -1 : got;
}

/** Partition `work` into `within_ws_t`. */
static void carve_within(int nu, double *first, double *work, within_ws_t *ws)
{
  ws->Hr = work;
  ws->gr = &ws->Hr[nu * nu];
  ws->K = &ws->gr[nu];
  ws->A = &ws->K[nu * nu];
  ws->b = &ws->A[WBC_QP_M * nu];
  ws->ng = &ws->b[WBC_QP_M];
  ws->ones = &ws->ng[nu];
  ws->mult = &ws->ones[nu];
  ws->T = &ws->mult[nu + WBC_QP_M + 1];
  ws->ht = &ws->T[nu * nu];
  ws->pS = &ws->ht[nu];
  ws->sumH = &ws->pS[4 * nu];
  ws->sumg = &ws->sumH[nu * nu];
  ws->rest = &ws->sumg[nu];
  ws->own = (first != NULL) ? first : ws->sumg;
}

/** Fold contact patch rows (S, r) into Hr, gr. */
static void within_patches(const wbc_step_t *p, const wbc_geo_t *g, const double *restrict H0,
                           const double *restrict g0, const double *restrict S, const double *restrict r,
                           const double *pressed, const within_ws_t *ws)
{
  const int nu = g->nu;
  const int nc = g->k3 / 3;

  if (nc != 0)
  {
    for (int c = 0; c < nc; c++)
    {
      const double *Sc = &S[4 * nu * c];

      for (int j = 0; j < (4 * nu); j++)
      {
        ws->pS[j] = pressed[c] * Sc[j];
      }
      wbc_matmul(&p->blas, VIEW(ws->pS, 1, nu), VIEW(Sc, nu, 1), ws->T, nu, 1, nu, 4, nu);
      wbc_matmul(&p->blas, VIEW(ws->pS, 1, nu), VIEW(&r[4 * c], 1, 0), ws->ht, 1, 0, nu, 4, 1);
      for (int j = 0; j < (nu * nu); j++)
      {
        ws->sumH[j] = ((c != 0) ? ws->sumH[j] : 0.0) + ws->T[j];
      }
      for (int j = 0; j < nu; j++)
      {
        ws->sumg[j] = ((c != 0) ? ws->sumg[j] : 0.0) + ws->ht[j];
      }
    }
    for (int j = 0; j < (nu * nu); j++)
    {
      ws->Hr[j] = H0[j] + ws->sumH[j];
    }
    for (int j = 0; j < nu; j++)
    {
      ws->gr[j] = g0[j] + ws->sumg[j];
    }
  }
  else
  {
    (void)memcpy(ws->Hr, H0, (size_t)nu * (size_t)nu * sizeof(double));
    (void)memcpy(ws->gr, g0, (size_t)nu * sizeof(double));
  }
}

/** Add two-sole inner-wrench regularization onto Hk. */
static int within_inner(const wbc_step_t *p, const wbc_geo_t *g, double *Hk, double *rest)
{
  const int nu = g->nu;
  double   *net = rest;
  double   *wide = &net[6 * 12];
  double   *M = &wide[6 * 12];
  double   *X = &M[36];
  double   *least = &X[6 * 12];
  double   *in = &least[12 * 12];
  double   *inner = &in[12 * 12];
  double   *more = &inner[12 * 12];
  double    w2[12];
  int       bad;

  for (int j = 0; j < 12; j++)
  {
    w2[j] = g->part[j] * g->part[j];
  }
  for (int i = 0; i < 3; i++)
  {
    for (int j = 0; j < 12; j++)
    {
      net[(i * 12) + j] = g->about[(i * nu) + j];
      net[((3 + i) * 12) + j] = g->sumf[(i * nu) + j];
    }
  }
  for (int i = 0; i < 6; i++)
  {
    for (int j = 0; j < 12; j++)
    {
      wide[(i * 12) + j] = net[(i * 12) + j] / w2[j];
    }
  }
  wbc_matmul(&p->blas, VIEW(wide, 12, 1), VIEW(net, 1, 12), M, 6, 1, 6, 12, 6);
  bad = wbc_solve(&p->blas, VIEW(M, 6, 1), VIEW(net, 12, 1), 6, 12, X, more);
  if (bad == 0)
  {
    wbc_matmul(&p->blas, VIEW(wide, 1, 12), VIEW(X, 12, 1), least, 12, 1, 12, 6, 12);
    for (int i = 0; i < 12; i++)
    {
      for (int j = 0; j < 12; j++)
      {
        in[(i * 12) + j] = (p->w_keep * p->g) * (g->part[i] * (((i == j) ? 1.0 : 0.0) - least[(i * 12) + j]));
      }
    }
    wbc_matmul(&p->blas, VIEW(in, 1, 12), VIEW(in, 12, 1), inner, 12, 1, 12, 12, 12);
    for (int i = 0; i < 12; i++)
    {
      for (int j = 0; j < 12; j++)
      {
        Hk[(i * nu) + j] = Hk[(i * nu) + j] + inner[(i * 12) + j];
      }
    }
  }
  return bad;
}

/** Solve unbounded first answer (`own`) and add sliding/inner keep weights to `Hk`, `ng`. */
static int within_keep(const wbc_step_t *p, const wbc_geo_t *g, const double *bears, const within_ws_t *ws)
{
  const int nu = g->nu;
  double   *kk = ws->ht;
  double   *Hk = ws->sumH;
  int       bad;

  (void)memcpy(ws->K, ws->Hr, (size_t)nu * (size_t)nu * sizeof(double));
  bad = solved(p, ws->K, nu, VIEW(ws->gr, 1, 0), 1, ws->ones, ws->own, ws->rest);
  if (bad == 0)
  {
    for (int j = 0; j < nu; j++)
    {
      const int    c = (j - (nu - g->k3)) / 3;
      const int    axis = (j - (nu - g->k3)) - (3 * c);
      const double each = (j < (nu - g->k3)) ? 0.0 : (((axis == 1) ? 1.0 : 0.0) * ((g->slips[3 * c] > 0.0) ? 1.0 : 0.0));
      const double kp = ((p->w_keep * p->g) * each) * g->part[j];
      const double to = (j < (nu - g->k3)) ? 0.0 : (((axis == 1) ? 1.0 : 0.0) * bears[c]);

      kk[j] = kp * kp;
      ws->ng[j] = -(ws->gr[j] + (kk[j] * to));
    }
    for (int i = 0; i < nu; i++)
    {
      for (int j = 0; j < nu; j++)
      {
        Hk[(i * nu) + j] = ws->Hr[(i * nu) + j] + ((i == j) ? kk[i] : 0.0);
      }
    }
  }
  if ((bad == 0) && (g->inner != 0))
  {
    bad = within_inner(p, g, Hk, ws->rest);
  }
  return bad;
}

/** `H` (n, n) into `K` with a ridge on its diagonal: `ridge` of its greatest there. */
static void ridged(const wbc_step_t *p, const double *restrict H, int n, double *restrict K)
{
  double most = H[0];

  (void)memcpy(K, H, (size_t)n * (size_t)n * sizeof(double));
  for (int i = 1; i < n; i++)
  {
    most = npmax(most, K[(i * n) + i]);
  }
  const double up = p->ridge * most;

  for (int i = 0; i < n; i++)
  {
    K[(i * n) + i] = K[(i * n) + i] + up;
  }
}

/** Run dual QP (with ridge retry) and blend with `wbc_rounds_taken` when striding. */
static int within_qp_stride(wbc_step_t *p, wbc_geo_t *g, const within_ws_t *ws, int m, double lo, double hi,
                            double *restrict at)
{
  const int nu = g->nu;
  int       act[WBC_QP_M];
  int       got = answered(p, ws->sumH, ws->ng, ws->A, ws->b, nu, m, (g->grounded > 0.0) ? 1 : 0, at, act,
                           ws->mult, ws->rest);
  double   *tk = ws->rest;

  if (got > 0)
  {
    ridged(p, ws->sumH, nu, ws->K);
    got = answered(p, ws->K, ws->ng, ws->A, ws->b, nu, m, (g->grounded > 0.0) ? 1 : 0, at, act, ws->mult, ws->rest);
  }
  /* striding, what the floor cannot give is taken, as far as the robot strides */
  const bool strides = (got < 0) && (g->strides > 0.0);
  int        bad = (got > 0) ? 1 : 0;

  if (strides)
  {
    bad = wbc_rounds_taken(p, g, ws->own, lo, hi, tk, &tk[nu]);
  }
  const int taken = (strides && (bad == 0)) ? nu : 0;

  for (int j = 0; j < taken; j++)
  {
    at[j] = at[j] + (g->strides * (tk[j] - at[j]));
  }
  return bad;
}

int wbc_within(wbc_step_t *p, wbc_geo_t *g, const double *restrict H0, const double *restrict g0,
               const double *restrict S, const double *restrict r, const double *restrict bears, double lo, double hi,
               double *restrict at, double *restrict first, double *work)
{
  const int   nu = g->nu;
  const int   nc = g->k3 / 3;
  double      pressed[WBC_STEP_C] = {0};
  within_ws_t ws;
  int         bad;
  int         m = 0;

  carve_within(nu, first, work, &ws);
  for (int i = 0; i < nc; i++)
  {
    pressed[i] = (g->caps[i] > 0.0) ? 1.0 : 0.0;
  }
  within_patches(p, g, H0, g0, S, r, pressed, &ws);
  for (int j = 0; j < nu; j++)
  {
    ws.ones[j] = 1.0;
  }
  bad = within_keep(p, g, bears, &ws);
  if (bad == 0)
  {
    m = bounds(p, g, bears, pressed, ws.A, ws.b);
  }
  if ((bad == 0) && (g->grounded > 0.0))
  {
    double *up = row(ws.A, ws.b, &m, nu, hi + p->g);
    double *down = row(ws.A, ws.b, &m, nu, -(lo + p->g));

    for (int j = 0; j < nu; j++)
    {
      up[j] = g->lift[j] / g->mass;
      down[j] = (-g->lift[j]) / g->mass;
    }
  }
  if (bad == 0)
  {
    bad = within_qp_stride(p, g, &ws, m, lo, hi, at);
  }
  return bad;
}

/** Populate `Hk` (`ws->sumH`) with sliding and two-sole inner keep terms. */
static int within_com_keep(const wbc_step_t *p, const wbc_geo_t *g, const within_ws_t *ws)
{
  const int nu = g->nu;
  double   *kk = ws->ht;
  double   *Hk = ws->sumH;
  int       bad = 0;

  for (int j = 0; j < nu; j++)
  {
    const int    c = (j - (nu - g->k3)) / 3;
    const int    axis = (j - (nu - g->k3)) - (3 * c);
    const double each = (j < (nu - g->k3)) ? 0.0 : (((axis == 1) ? 1.0 : 0.0) * ((g->slips[3 * c] > 0.0) ? 1.0 : 0.0));
    const double kp = ((p->w_keep * p->g) * each) * g->part[j];

    kk[j] = kp * kp;
  }
  for (int i = 0; i < nu; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      Hk[(i * nu) + j] = ws->Hr[(i * nu) + j] + ((i == j) ? kk[i] : 0.0);
    }
  }
  if (g->inner != 0)
  {
    bad = within_inner(p, g, Hk, ws->rest);
  }
  return bad;
}

/** The reduced QP solved, once more on a ridge where it has no answer: what it comes to (WBC_QP_...). */
static int com_qp_solved(const wbc_step_t *p, const double *Hz, double *Hz_r, const double *gz, const double *Az,
                         const double *bz, int nz, int m, double *z, int *act, int *nact, double *mult, double *work)
{
  int got = wbc_qp_solve(&p->blas, Hz, gz, Az, bz, nz, m, NULL, 0, 0, z, act, nact, mult, work);

  if (got != WBC_QP_MET)
  {
    ridged(p, Hz, nz, Hz_r);
    got = wbc_qp_solve(&p->blas, Hz_r, gz, Az, bz, nz, m, NULL, 0, 0, z, act, nact, mult, work);
  }
  return got;
}

/** Reduced null-space QP minimising `1/2 du'Hk du - dc_g'du` under `A (u1 + du) <= b` and `sc @ du = 0`. */
static int within_com_qp(wbc_step_t *p, const wbc_geo_t *g, const double *sc, const double *u1,
                         const within_ws_t *ws, int m, double *at, int *hit)
{
  const int nu = g->nu;
  const int nz = nu - 3;
  const int nqw = (4 * nu) + 3;
  double   *Q = ws->rest;
  double   *R_qr = &Q[nu * nu];
  double   *ZH = &R_qr[3 * nu];
  double   *Hz = &ZH[nz * nu];
  double   *Hz_r = &Hz[nz * nz];
  double   *hup = &Hz_r[nz * nz];
  double   *gz = &hup[nu];
  double   *Az = &gz[nz];
  double   *aup = &Az[m * nz];
  double   *bz = &aup[m];
  double   *z = &bz[m];
  double   *zz = &z[nz];
  double   *qwork = &zz[nu];
  int       act[WBC_QP_M];
  int       nact = 0;
  int       got = WBC_QP_FAILED;

  if (wbc_qr(&p->blas, VIEW(sc, 1, nu), nu, 3, Q, R_qr, qwork, nqw) == 0)
  {
    wbc_matmul(&p->blas, VIEW(&Q[3], 1, nu), VIEW(ws->sumH, nu, 1), ZH, nu, 1, nz, nu, nu);
    wbc_matmul(&p->blas, VIEW(ZH, nu, 1), VIEW(&Q[3], nu, 1), Hz, nz, 1, nz, nu, nz);
    for (int j = 0; j < nu; j++)
    {
      hup[j] = -ws->gr[j];
    }
    wbc_matmul(&p->blas, VIEW(&Q[3], 1, nu), VIEW(hup, 1, 0), gz, 1, 0, nz, nu, 1);
    wbc_matmul(&p->blas, VIEW(ws->A, nu, 1), VIEW(&Q[3], nu, 1), Az, nz, 1, m, nu, nz);
    wbc_matmul(&p->blas, VIEW(ws->A, nu, 1), VIEW(u1, 1, 0), aup, 1, 0, m, nu, 1);
    for (int i = 0; i < m; i++)
    {
      bz[i] = npmax(ws->b[i] - aup[i], 0.0);
    }
    got = com_qp_solved(p, Hz, Hz_r, gz, Az, bz, nz, m, z, act, &nact, ws->mult, qwork);
  }
  if (got == WBC_QP_MET)
  {
    wbc_matmul(&p->blas, VIEW(&Q[3], nu, 1), VIEW(z, 1, 0), zz, 1, 0, nu, nz, 1);
    for (int j = 0; j < nu; j++)
    {
      at[j] = u1[j] + zz[j];
    }
    *hit = (nact > 0) ? 1 : 0;
  }
  else if (got != WBC_QP_FAILED)
  {
    (void)memcpy(at, u1, (size_t)nu * sizeof(double));
    *hit = 1;
  }
  else
  {
    /* numpy would raise: the step fails */
  }
  return (got == WBC_QP_FAILED) ? 1 : 0;
}

/** Solve reduced CoM-null QP and blend with `wbc_rounds_taken_com` when striding. */
static int within_com_bounded(wbc_step_t *p, wbc_geo_t *g, const double *sc, const double ac[3],
                              const double *u0_eq, const double *u1, const double *bears,
                              const double *pressed, const within_ws_t *ws, double *at)
{
  const int nu = g->nu;
  int       hit = 0;
  int       m;
  int       bad = within_com_keep(p, g, ws);

  if (bad == 0)
  {
    m = bounds(p, g, bears, pressed, ws->A, ws->b);
    bad = within_com_qp(p, g, sc, u1, ws, m, at, &hit);
  }
  /* striding, what the floor cannot give is taken, as far as the robot strides */
  const bool strides = (bad == 0) && (g->strides > 0.0) && (hit != 0);
  double    *tk = ws->rest;

  if (strides)
  {
    bad = wbc_rounds_taken_com(p, g, u0_eq, u1, sc, ac, tk, &tk[nu]);
  }
  const int taken = (strides && (bad == 0)) ? nu : 0;

  for (int j = 0; j < taken; j++)
  {
    at[j] = at[j] + (g->strides * (tk[j] - at[j]));
  }
  return bad;
}

int wbc_within_com(wbc_step_t *p, wbc_geo_t *g, const double *restrict H0, const double *restrict g0,
                   const double *restrict u1, const double *restrict sc, const double ac[3],
                   const double *restrict S, const double *restrict r, const double *restrict bears,
                   double *restrict at, double *work)
{
  const int   nu = g->nu;
  const int   nc = g->k3 / 3;
  double      pressed[WBC_STEP_C] = {0};
  double      u0_free[WBC_STEP_U];
  within_ws_t ws;
  int         bad;

  carve_within(nu, u0_free, work, &ws);
  for (int i = 0; i < nc; i++)
  {
    pressed[i] = (g->caps[i] > 0.0) ? 1.0 : 0.0;
  }
  within_patches(p, g, H0, g0, S, r, pressed, &ws);
  (void)memcpy(ws.gr, g0, (size_t)nu * sizeof(double));
  for (int j = 0; j < nu; j++)
  {
    ws.ones[j] = 1.0;
  }
  (void)memcpy(ws.K, ws.Hr, (size_t)nu * (size_t)nu * sizeof(double));
  bad = solved(p, ws.K, nu, VIEW(ws.gr, 1, 0), 1, ws.ones, u0_free, ws.rest);
  if (bad == 0)
  {
    for (int j = 0; j < nu; j++)
    {
      u0_free[j] = u1[j] + u0_free[j];
    }
  }
  if ((bad == 0) && (g->strides >= 1.0) && (g->k3 == 0))
  {
    bad = wbc_rounds_taken_com(p, g, u0_free, u1, sc, ac, at, ws.rest);
  }
  else if (bad == 0)
  {
    bad = within_com_bounded(p, g, sc, ac, u0_free, u1, bears, pressed, &ws, at);
  }
  else
  {
    /* unbounded solve failed */
  }
  return bad;
}
