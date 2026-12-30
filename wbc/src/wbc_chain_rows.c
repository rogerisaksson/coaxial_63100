/** wbc_chain_rows.c - machine.stack.chain_qp.level1 and solved (wbc_step.h): level 1's least squares and laws over
    u = (x, zeta) and the two levels by the dual active set (wbc_qp.c), the robot's posture projected off the
    robot's held hands; numpy's arithmetic and the robot's own products (wbc_fixed.h) operation for operation, every product
    in python's order and layout; carved 64-byte aligned from the step's workspace. Portable C11, the host's
    alone. */
#include "wbc_chain_maps.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

/** machine.stack.chain_qp.framed of a vector (3k): each contact's three into its frame. */
static void framed1(const double *restrict Q, int k, const double *restrict v, double *restrict out)
{
  for (int i = 0; i < k; i++)
  {
    for (int a = 0; a < 3; a++)
    {
      out[(3 * i) + a] = ((Q[(9 * i) + (3 * a)] * v[3 * i]) + (Q[(9 * i) + (3 * a) + 1] * v[(3 * i) + 1])) + (Q[(9 * i) + (3 * a) + 2] * v[(3 * i) + 2]);
    }
  }
}

/** H1: G1 with the robot's tasks ridged at chain_task_lam and each contact's columns at `normal`'s. */
static void ridged(const wbc_step_t *p, const double *G1, const double *normal, int nd, int nu, double *H1)
{
  for (int i = 0; i < nu; i++)
  {
    for (int c = 0; c < nu; c++)
    {
      H1[(i * nu) + c] = G1[(i * nu) + c] + ((i == c) ? ((i < nd) ? (p->chain_task_lam * p->chain_task_lam) : normal[i]) : 0.0);
    }
  }
}

/** What contact `i` takes off the static sleds' brake at its unknown `z`: a static sled along its way's tangent `st`, one
    that sticks its friction's share of its normal, one that slides or hangs loose nothing. */
static double braked(const double *S, int nz, const double *mu, const int *stick, const int *mode, const double *st, int i,
                     int z)
{
  const double normal = S[((3 * i) * nz) + z];
  const double along = (st[2 * i] * S[(((3 * i) + 1) * nz) + z]) + (st[(2 * i) + 1] * S[(((3 * i) + 2) * nz) + z]);
  const double stuck = (stick[i] != 0) ? (mu[i] * normal) : 0.0;

  return (mode[i] == WBC_SLED_STATIC) ? along : stuck;
}

/** The robot's torques' rows from row `ma`, within [lo, hi], and the static sleds' brake, a row where any is static:
    the rows past them. */
static int bounded(const wbc_maps_t *m, const double *S, const double *mu, const int *stick, const int *mode,
                   const double *st, const double *lo, const double *hi, double *A, double *b, int ma)
{
  const int nd = m->nd;
  const int nz = m->nz;
  const int nu = nd + nz;
  const int k = m->k3 / 3;
  int       any_static = 0;
  int       at = ma + (2 * nd);

  for (int i = 0; i < nd; i++)
  {
    for (int c = 0; c < nu; c++)
    {
      const double t = (c < nd) ? m->Tx[(i * nd) + c] : m->Tz[(i * nz) + (c - nd)];

      A[((ma + i) * nu) + c] = t;
      A[((ma + nd + i) * nu) + c] = -t;
    }
    b[ma + i] = hi[i] - m->t0[i];
    b[ma + nd + i] = m->t0[i] - lo[i];
  }

  for (int i = 0; i < k; i++)
  {
    any_static = ((any_static != 0) || (mode[i] == WBC_SLED_STATIC)) ? 1 : 0;
  }
  if (any_static != 0)
  {
    for (int c = 0; c < nd; c++)
    {
      A[(at * nu) + c] = 0.0;
    }
    for (int z = 0; z < nz; z++)
    {
      double cap = 0.0;

      for (int i = 0; i < k; i++)
      {
        cap -= braked(S, nz, mu, stick, mode, st, i, z);
      }
      A[(at * nu) + nd + z] = cap;
    }
    b[at] = 0.0;
    at++;
  }
  return at;
}

/** Contact `i`'s row across its way where its sled is spun (machine.stack.chain_qp._rows_of): it slides along its way
    round the seat's middle alone and sticks across it; returns updated `ml`. */
static int row_contact_across(const wbc_maps_t *m, int i, double bleed, double w_stick, const double *st,
                              const double *vl, double *L, double *e, int ml)
{
  const int    nd = m->nd;
  const int    nz = m->nz;
  const int    nu = nd + nz;
  const double a1 = -st[(2 * i) + 1];
  const double a2 = st[2 * i];
  const int    t1 = (3 * i) + 1;
  const int    t2 = (3 * i) + 2;

  for (int c = 0; c < nd; c++)
  {
    L[(ml * nu) + c] = w_stick * ((a1 * m->Ax[(t1 * nd) + c]) + (a2 * m->Ax[(t2 * nd) + c]));
  }
  for (int c = 0; c < nz; c++)
  {
    L[(ml * nu) + nd + c] = w_stick * ((a1 * m->Az[(t1 * nz) + c]) + (a2 * m->Az[(t2 * nz) + c]));
  }
  e[ml] = w_stick * (((-bleed) * ((a1 * vl[t1]) + (a2 * vl[t2]))) - ((a1 * m->a0[t1]) + (a2 * m->a0[t2])));
  return ml + 1;
}

/** Contact `i` stick and static-sled pin rows into `L`, `e`, and its row across its way where its sled is spun; returns
    updated `ml`. */
static int row_contact_stick(const wbc_step_t *p, const wbc_maps_t *m, int i, double w_pin, double right,
                             const double *S, const double *mu, const int *width, const int *held, const int *stick,
                             const int *mode, const double *st, const double *vl, const double *normal,
                             const double *along, double *L, double *e, int ml)
{
  const int    nd = m->nd;
  const int    nz = m->nz;
  const int    nu = nd + nz;
  const double bleed = p->chain_bleed;
  const double w_stick = p->chain_w_stick;
  int          at = ml;

  if (held[i] != 0)
  {
    for (int c = 0; c < nu; c++)
    {
      L[(at * nu) + c] = w_stick * normal[c];
    }
    e[at] = w_stick * right;
    at++;
    for (int a = 1; (a < 3) && (width[i] == WBC_CONTACT_FREE) && stick[i]; a++)
    {
      for (int c = 0; c < nd; c++)
      {
        L[(at * nu) + c] = w_stick * m->Ax[(((3 * i) + a) * nd) + c];
      }
      for (int c = 0; c < nz; c++)
      {
        L[(at * nu) + nd + c] = w_stick * m->Az[(((3 * i) + a) * nz) + c];
      }
      e[at] = w_stick * (((-bleed) * vl[(3 * i) + a]) - m->a0[(3 * i) + a]);
      at++;
    }
  }
  if (mode[i] == WBC_SLED_STATIC)
  {
    for (int c = 0; c < nu; c++)
    {
      const double zn = (c < nd) ? 0.0 : S[((3 * i) * nz) + (c - nd)];

      L[(at * nu) + c] = w_pin * (along[c] + (mu[i] * zn));
    }
    e[at] = 0.0;
    at++;
  }
  return ((p->chain_wz != 0.0) && (mode[i] != WBC_SLED_NONE)) ? row_contact_across(m, i, bleed, w_stick, st, vl, L, e, at) : at;
}

/** Contact `i` inequality laws (normal, friction pyramid, static sled) into `A`, `b`; returns updated `ma`. */
static int row_contact_laws(const wbc_maps_t *m, int i, double right, const double *S, const double *mu,
                            const int *width, const int *held, const int *mode, const double *st, const double *fl,
                            const double *normal, const double *along, double *A, double *b, int ma)
{
  const int    nd = m->nd;
  const int    nz = m->nz;
  const int    nu = nd + nz;
  const double rh = sqrt(0.5);
  const double cos8 = sqrt(0.5 + (0.5 * rh));
  const double oct[8][2] = {{1.0, 0.0}, {rh, rh}, {0.0, 1.0}, {-rh, rh}, {-1.0, 0.0}, {-rh, -rh}, {0.0, -1.0}, {rh, -rh}};
  int          at = ma;

  for (int c = 0; c < nu; c++)
  {
    const double zn = (c < nd) ? 0.0 : S[((3 * i) * nz) + (c - nd)];

    A[(at * nu) + c] = -zn;
    A[((at + 1) * nu) + c] = -normal[c];
    if (!held[i])
    {
      A[((at + 2) * nu) + c] = zn;
    }
  }
  b[at] = 0.0;
  b[at + 1] = -right;
  if (!held[i])
  {
    b[at + 2] = fl[3 * i];
  }
  at += held[i] ? 2 : 3;
  for (int q = 0; (q < 8) && (width[i] == WBC_CONTACT_FREE); q++)
  {
    for (int c = 0; c < nu; c++)
    {
      A[(at * nu) + c] = (c < nd) ? 0.0 : (((oct[q][0] * S[(((3 * i) + 1) * nz) + (c - nd)]) + (oct[q][1] * S[(((3 * i) + 2) * nz) + (c - nd)]))
                                           - ((mu[i] * cos8) * S[((3 * i) * nz) + (c - nd)]));
    }
    b[at] = 0.0;
    at++;
  }
  if (mode[i] == WBC_SLED_STATIC)
  {
    for (int c = 0; c < nu; c++)
    {
      const double a1 = (c < nd) ? m->Ax[(((3 * i) + 1) * nd) + c] : m->Az[(((3 * i) + 1) * nz) + (c - nd)];
      const double a2 = (c < nd) ? m->Ax[(((3 * i) + 2) * nd) + c] : m->Az[(((3 * i) + 2) * nz) + (c - nd)];

      A[(at * nu) + c] = along[c];
      A[((at + 1) * nu) + c] = -((st[2 * i] * a1) + (st[(2 * i) + 1] * a2));
    }
    b[at] = 0.0;
    b[at + 1] = (st[2 * i] * m->a0[(3 * i) + 1]) + (st[(2 * i) + 1] * m->a0[(3 * i) + 2]);
    at += 2;
  }
  return at;
}

/** Build level-1 Hessian `G1`, `H1`, and linear term `g1` from `L` and `e`. */
static void row_objective(const wbc_step_t *p, const wbc_maps_t *m, const int *width, const double *L,
                          const double *e, const double *fl, double *LT, double *normal, double *H1, double *g1,
                          double *G1, int ml)
{
  const wbc_blas_t *l = &p->blas;
  const int         nd = m->nd;
  const int         nu = nd + m->nz;
  const int         k = m->k3 / 3;
  int               at = nd;

  for (int i = 0; i < ml; i++)
  {
    for (int c = 0; c < nu; c++)
    {
      LT[(c * ml) + i] = L[(i * nu) + c];
    }
  }
  wbc_np_mm(l, LT, L, G1, nu, ml, nu);
  for (int i = 0; i < k; i++)
  {
    normal[at] = p->chain_nreg * p->chain_nreg;
    for (int c = 1; c < width[i]; c++)
    {
      normal[at + c] = p->chain_reg * p->chain_reg;
    }
    at += width[i];
  }
  ridged(p, G1, normal, nd, nu, H1);
  wbc_np_mv(l, LT, e, g1, nu, ml);
  for (int i = 0; i < nu; i++)
  {
    g1[i] = -g1[i];
  }
  at = nd;
  for (int i = 0; i < k; i++)
  {
    g1[at] = g1[at] - ((p->chain_nreg * p->chain_nreg) * fl[3 * i]);
    at += width[i];
  }
}

int wbc_chain_rows(const wbc_step_t *p, const wbc_maps_t *m, const double *restrict S, const int *width,
                   const double *mu, const int *held, const int *stick, const int *mode, const double *st,
                   const double *Jv, const double *f, const double *Q, const double *restrict lo,
                   const double *restrict hi, double *restrict H1, double *restrict g1, double *restrict G1,
                   double *restrict A, double *restrict b, double **w)
{
  const int        nd = m->nd;
  const int        nz = m->nz;
  const int        nu = nd + nz;
  const int        k3 = m->k3;
  const int        k = k3 / 3;
  const int        m1 = m->m1;
  const int        most = m1 + k3 + k;
  const double     bleed = p->chain_bleed;
  const double     w_pin = p->chain_w_pin / p->M[0];
  double *restrict L = wbc_carved(w, (most * nu) + 1);
  double *restrict e = wbc_carved(w, most + 1);
  double *restrict LT = wbc_carved(w, (nu * most) + 1);
  double *restrict vl = wbc_carved(w, k3 + 1);
  double *restrict fl = wbc_carved(w, k3 + 1);
  double *restrict normal = wbc_carved(w, nu);
  double *restrict along = wbc_carved(w, nu);
  int              ml = m1;
  int              ma = 0;
  int              out = -1;

  if (((13 * k) + (2 * nd) + 1) <= WBC_QP_M)
  {
    for (int i = 0; i < m1; i++)
    {
      for (int c = 0; c < nd; c++)
      {
        L[(i * nu) + c] = m->Rx[(i * nd) + c];
      }
      for (int c = 0; c < nz; c++)
      {
        L[(i * nu) + nd + c] = m->Rz[(i * nz) + c];
      }
      e[i] = m->rr[i];
    }
    framed1(Q, k, Jv, vl);
    framed1(Q, k, f, fl);
    for (int i = 0; i < k; i++)
    {
      const double right = ((-bleed) * vl[3 * i]) + (p->cgive[i] * fl[3 * i]) - m->a0[3 * i];

      for (int c = 0; c < nd; c++)
      {
        normal[c] = m->Ax[((3 * i) * nd) + c];
        along[c] = 0.0;
      }
      for (int c = 0; c < nz; c++)
      {
        normal[nd + c] = m->Az[((3 * i) * nz) + c] + (p->cgive[i] * S[((3 * i) * nz) + c]);
        along[nd + c] = (st[2 * i] * S[(((3 * i) + 1) * nz) + c]) + (st[(2 * i) + 1] * S[(((3 * i) + 2) * nz) + c]);
      }
      ml = row_contact_stick(p, m, i, w_pin, right, S, mu, width, held, stick, mode, st, vl, normal, along, L, e, ml);
      ma = row_contact_laws(m, i, right, S, mu, width, held, mode, st, fl, normal, along, A, b, ma);
    }
    row_objective(p, m, width, L, e, fl, LT, normal, H1, g1, G1, ml);
    out = bounded(m, S, mu, stick, mode, st, lo, hi, A, b, ma);
  }
  return out;
}

typedef struct
{
  double *u1;
  double *Y;
  double *N;
  double *J;
  double *JT;
  double *K;
  double *KS;
  double *P;
  double *L2;
  double *R2n;
  double *R2nT;
  double *e2;
  double *d;
  double *H2;
  double *g2;
  double *AN;
  double *bN;
  double *y;
  double *t;
  double *mult;
  double *gw;
  double *qw;
} lv_ws_t;

static void carve_levels(int nd, int nu, int ma, int nh, double **w, lv_ws_t *v)
{
  const int n3 = 3 * nh;

  v->u1 = wbc_carved(w, nu);
  v->Y = wbc_carved(w, nu * nu);
  v->N = wbc_carved(w, nu * nu);
  v->J = wbc_carved(w, (n3 * nd) + 1);
  v->JT = wbc_carved(w, (nd * n3) + 1);
  v->K = wbc_carved(w, (n3 * n3) + 1);
  v->KS = wbc_carved(w, (n3 * nd) + 1);
  v->P = wbc_carved(w, nd * nd);
  v->L2 = wbc_carved(w, nd * nu);
  v->R2n = wbc_carved(w, nd * nu);
  v->R2nT = wbc_carved(w, nu * nd);
  v->e2 = wbc_carved(w, nd);
  v->d = wbc_carved(w, nd);
  v->H2 = wbc_carved(w, nu * nu);
  v->g2 = wbc_carved(w, nu);
  v->AN = wbc_carved(w, (ma * nu) + 1);
  v->bN = wbc_carved(w, ma + 1);
  v->y = wbc_carved(w, nu);
  v->t = wbc_carved(w, nu);
  v->mult = wbc_carved(w, nu + ma + 1);
  v->gw = wbc_carved(w, (4 * nu * nu) + 8);
  v->qw = wbc_carved(w, WBC_QP_WORK(nu, ma));
}

/** Level-1 QP solve with unconstrained fallback and null-space matrix `N`. */
static int level1_solve(wbc_step_t *p, int nu, const double *H1, const double *g1, const double *G1,
                        const double *A, const double *b, int ma, lv_ws_t *v, int *met)
{
  const wbc_blas_t *l = &p->blas;
  int               warm[WBC_QP_M];
  int               got;
  int               bad;

  (void)memcpy(warm, p->chain_held[0], (size_t)p->chain_nheld[0] * sizeof(int));
  got = wbc_qp_solve(l, H1, g1, A, b, nu, ma, warm, p->chain_nheld[0], 0, v->u1, p->chain_held[0], &p->chain_nheld[0], v->mult, v->qw);
  bad = (got == WBC_QP_FAILED) ? 1 : 0;
  *met = (got == WBC_QP_FAILED) ? *met : ((got == WBC_QP_MET) ? 1 : 0);
  if ((got != WBC_QP_FAILED) && (got != WBC_QP_MET))
  {
    for (int i = 0; i < nu; i++)
    {
      v->t[i] = -g1[i];
    }
    p->chain_nheld[0] = 0;
    bad = wbc_solve(l, VIEW(H1, nu, 1), VIEW(v->t, 1, 0), nu, 1, v->u1, v->gw);
  }
  if (bad == 0)
  {
    bad = wbc_solve(l, VIEW(H1, nu, 1), VIEW(G1, nu, 1), nu, nu, v->Y, v->gw);
  }
  if (bad == 0)
  {
    for (int i = 0; i < nu; i++)
    {
      for (int c = 0; c < nu; c++)
      {
        v->N[(i * nu) + c] = ((i == c) ? 1.0 : 0.0) - v->Y[(i * nu) + c];
      }
    }
  }
  return bad;
}

/** Hand posture projector `P` in driven-joint space. */
static int hand_proj(const wbc_blas_t *l, int nd, double lam2, const double *Jg, int ng,
                     const int *hands, int nh, lv_ws_t *v)
{
  const int n3 = 3 * nh;
  int       bad = 0;

  for (int i = 0; i < (nd * nd); i++)
  {
    v->P[i] = ((i % (nd + 1)) == 0) ? 1.0 : 0.0;
  }
  if (nh != 0)
  {
    for (int h = 0; h < nh; h++)
    {
      for (int a = 0; a < 3; a++)
      {
        for (int c = 0; c < nd; c++)
        {
          v->J[(((3 * h) + a) * nd) + c] = Jg[(((3 * hands[h]) + a) * ng) + c];
          v->JT[(c * n3) + (3 * h) + a] = v->J[(((3 * h) + a) * nd) + c];
        }
      }
    }
    wbc_np_mm(l, v->J, v->JT, v->K, n3, nd, n3);
    for (int i = 0; i < n3; i++)
    {
      v->K[(i * n3) + i] = v->K[(i * n3) + i] + lam2;
    }
    bad = wbc_solve(l, VIEW(v->K, n3, 1), VIEW(v->J, nd, 1), n3, nd, v->KS, v->gw);
  }
  if ((nh != 0) && (bad == 0))
  {
    wbc_np_mm(l, v->JT, v->KS, v->L2, nd, n3, nd);
    for (int i = 0; i < (nd * nd); i++)
    {
      v->P[i] = v->P[i] - v->L2[i];
    }
  }
  return bad;
}

/** Assemble level-2 Hessian `H2` and gradient `g2`. */
static void level2_build(const wbc_blas_t *l, int nd, int nu, double wp, double lam2, const double *want, lv_ws_t *v)
{
  for (int i = 0; i < nd; i++)
  {
    for (int c = 0; c < nu; c++)
    {
      v->L2[(i * nu) + c] = (c < nd) ? (wp * v->P[(i * nd) + c]) : 0.0;
    }
    v->d[i] = want[i] - v->u1[i];
  }
  wbc_np_mm(l, v->L2, v->N, v->R2n, nd, nu, nu);
  for (int i = 0; i < nd; i++)
  {
    for (int c = 0; c < nu; c++)
    {
      v->R2nT[(c * nd) + i] = v->R2n[(i * nu) + c];
    }
  }
  wbc_np_mv(l, v->P, v->d, v->e2, nd, nd);
  for (int i = 0; i < nd; i++)
  {
    v->e2[i] = wp * v->e2[i];
  }
  wbc_np_mm(l, v->R2nT, v->R2n, v->H2, nu, nd, nu);
  for (int i = 0; i < nu; i++)
  {
    v->H2[(i * nu) + i] = v->H2[(i * nu) + i] + lam2;
  }
  wbc_np_mv(l, v->R2nT, v->e2, v->g2, nu, nd);
  for (int i = 0; i < nu; i++)
  {
    v->g2[i] = -v->g2[i];
  }
}

/** Solve level-2 posture QP in level-1 null space, updating `u`. */
static int level2_solve(wbc_step_t *p, int nd, int nu, int met, double wp, double lam2, const double *want,
                        const double *A, const double *b, int ma, lv_ws_t *v, double *u)
{
  const wbc_blas_t *l = &p->blas;
  int               warm[WBC_QP_M];
  int               got = 1;
  int               bad = 0;

  level2_build(l, nd, nu, wp, lam2, want, v);
  if (met != 0)
  {
    wbc_np_mm(l, A, v->N, v->AN, ma, nu, nu);
    wbc_np_mv(l, A, v->u1, v->bN, ma, nu);
    for (int i = 0; i < ma; i++)
    {
      v->bN[i] = b[i] - v->bN[i];
    }
    (void)memcpy(warm, p->chain_held[1], (size_t)p->chain_nheld[1] * sizeof(int));
    got = wbc_qp_solve(l, v->H2, v->g2, v->AN, v->bN, nu, ma, warm, p->chain_nheld[1], 0, v->y, p->chain_held[1],
                       &p->chain_nheld[1], v->mult, v->qw);
    bad = (got == WBC_QP_FAILED) ? 1 : 0;
  }
  if ((bad == 0) && (got != WBC_QP_MET))
  {
    for (int i = 0; i < nu; i++)
    {
      v->t[i] = -v->g2[i];
    }
    p->chain_nheld[1] = 0;
    bad = wbc_solve(l, VIEW(v->H2, nu, 1), VIEW(v->t, 1, 0), nu, 1, v->y, v->gw);
  }
  if (bad == 0)
  {
    wbc_np_mv(l, v->N, v->y, u, nu, nu);
    for (int i = 0; i < nu; i++)
    {
      u[i] = v->u1[i] + u[i];
    }
  }
  return bad;
}

int wbc_chain_levels(wbc_step_t *p, const wbc_maps_t *m, const double *restrict H1, const double *restrict g1,
                     const double *restrict G1, const double *restrict A, const double *restrict b, int ma,
                     const double *restrict Jg, int ng, const int *restrict hands, int nh, const double *restrict want,
                     double *restrict u, int *restrict met, double **w)
{
  const int    nd = m->nd;
  const int    nu = nd + m->nz;
  const double lam2 = p->chain_lam * p->chain_lam;
  lv_ws_t      v;
  int          bad;

  carve_levels(nd, nu, ma, nh, w, &v);
  bad = level1_solve(p, nu, H1, g1, G1, A, b, ma, &v, met);
  if (bad == 0)
  {
    bad = hand_proj(&p->blas, nd, lam2, Jg, ng, hands, nh, &v);
  }
  if (bad == 0)
  {
    bad = level2_solve(p, nd, nu, *met, p->chain_w_posture, lam2, want, A, b, ma, &v, u);
  }
  return bad;
}
