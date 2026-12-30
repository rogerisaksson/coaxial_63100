/** wbc_chain.c - machine.stack.chain.step in C (wbc_step.h): the robot's tasks and the contacts' forces one QP within
    friction (wbc_chain_qp.c), its torques those forces', shrunk where no answer met the laws - numpy's
    arithmetic and the robot's own products (wbc_fixed.h) operation for operation; carved 64-byte aligned from the step's
    workspace. Portable C11. */
#include "wbc_np.h"
#include "wbc_step.h"

#include <stdbool.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})
/** Rows above posture at most. */
#define PLAN_ROWS (6 + 12)
/** Normal x-component threshold for switching tangent reference axis (`chain.TANGENT_POLE`). */
#define WBC_TANGENT_POLE 0.9

/** `count` doubles from `*at` on, the next carve 64-byte aligned. */
static double *carve(double **at, int count)
{
  double *out = *at;

  *at = &out[(count + 7) & ~7];
  return out;
}

/** machine.stack.chain.frame: Q (3 x 3, rows) the normal of what bears it (up where none) and two tangents. */
static void frame(const double f[3], double Q[9])
{
  const double norm = sqrt((f[0] * f[0]) + (f[1] * f[1]) + (f[2] * f[2]));
  double       n0;
  double       n1;
  double       n2;
  double       e0 = 1.0;
  double       e1 = 0.0;
  double       e2 = 0.0;
  double       t0;
  double       t1;
  double       t2;
  double       tn;

  if (norm > 0.0)
  {
    n0 = f[0] / norm;
    n1 = f[1] / norm;
    n2 = f[2] / norm;
  }
  else
  {
    n0 = 0.0;
    n1 = 1.0;
    n2 = 0.0;
  }
  if (fabs(n0) > WBC_TANGENT_POLE)
  {
    e0 = 0.0;
    e2 = 1.0;
  }
  t0 = (n1 * e2) - (n2 * e1);
  t1 = (n2 * e0) - (n0 * e2);
  t2 = (n0 * e1) - (n1 * e0);
  tn = sqrt((t0 * t0) + (t1 * t1) + (t2 * t2));
  t0 = t0 / tn;
  t1 = t1 / tn;
  t2 = t2 / tn;
  Q[0] = n0;
  Q[1] = n1;
  Q[2] = n2;
  Q[3] = t0;
  Q[4] = t1;
  Q[5] = t2;
  Q[6] = (n1 * t2) - (n2 * t1);
  Q[7] = (n2 * t0) - (n0 * t2);
  Q[8] = (n0 * t1) - (n1 * t0);
}

/** machine.stack.chain.step's Jacobians: each contact's three rows of J and its frame Q, their columns at the passive
    joints P, at those `given` and at the robot's drives, dJ v and J v. */
static void jacobians(const wbc_step_t *p, const int *P, const int *given, int np_, double *J, double *Q, double *Jp,
                      double *Jg, double *JA, double *dJv, double *Jv)
{
  const int n = p->n;
  const int nd = p->nd;
  const int nc = p->nc;
  const int k3 = 3 * nc;
  const int ng = nd + p->nheld;

  for (int q = 0; q < nc; q++)
  {
    const int row3 = 3 * n;

    (void)memcpy(&J[3 * q * n], p->cJ[q], (size_t)row3 * sizeof(double));
    frame(p->cn[q], &Q[9 * q]);
  }
  for (int rw = 0; rw < k3; rw++)
  {
    for (int a = 0; a < np_; a++)
    {
      Jp[(rw * np_) + a] = J[(rw * n) + P[a]];
    }
    for (int g = 0; g < ng; g++)
    {
      Jg[(rw * ng) + g] = J[(rw * n) + given[g]];
    }
    for (int i = 0; i < nd; i++)
    {
      JA[(rw * nd) + i] = J[(rw * n) + p->act[i]];
    }
    dJv[rw] = p->cdJv[rw / 3][rw % 3];
  }
  if (k3 != 0)
  {
    wbc_matmul(&p->blas, VIEW(J, n, 1), VIEW(p->v, 1, 0), Jv, 1, 0, k3, n, 1);
  }
}

/** The robot's mass matrix's blocks - the passive joints' rows at them and at those `given`, their bias, the drives'
    rows and bias - and each drive's limits. */
static void masses(const wbc_step_t *p, const int *P, const int *given, int np_, double *Mpp, double *Mpg,
                   double *rhsh, double *MA, double *hA, double *limit, double *nlimit, double *lo, double *hi)
{
  const int n = p->n;
  const int nd = p->nd;
  const int ng = nd + p->nheld;

  for (int a = 0; a < np_; a++)
  {
    for (int c = 0; c < np_; c++)
    {
      Mpp[(a * np_) + c] = p->M[(P[a] * n) + P[c]];
    }
    for (int g = 0; g < ng; g++)
    {
      Mpg[(a * ng) + g] = p->M[(P[a] * n) + given[g]];
    }
    rhsh[a] = -p->h[P[a]];
  }
  for (int i = 0; i < nd; i++)
  {
    const int a = p->act[i];

    for (int c = 0; c < np_; c++)
    {
      MA[(i * (np_ + ng)) + c] = p->M[(a * n) + P[c]];
    }
    for (int g = 0; g < ng; g++)
    {
      MA[(i * (np_ + ng)) + np_ + g] = p->M[(a * n) + given[g]];
    }
    hA[i] = p->h[a];
    limit[i] = ((p->wep != 0) ? p->wep_nm[i] : p->clamp[i]) * p->derate[i];
    nlimit[i] = -limit[i];
    lo[i] = npmax(-limit[i], p->lo[i]);
    hi[i] = npmin(limit[i], p->hi[i]);
  }
}

/** The twist told the robot: its sled's way, level, into `slide` (machine.stack.chain.step). */
static void slid(const wbc_step_t *p, double slide[3])
{
  const double sign = (p->chain_vx > 0.0) ? 1.0 : -1.0;
  double       way[2];

  if (wbc_chain_way(p, way) != 0)
  {
    slide[0] = sign * way[0];
    slide[2] = sign * way[1];
  }
}

/** Whether contact `i` is the robot's sled: a body of its own on a patch under the carpal's (machine.stack.chain_qp.sledded). */
static int sledded(const wbc_step_t *p, int i)
{
  return ((p->cbody[i] >= 0) && (p->cpatch[i] < p->carpal)) ? 1 : 0;
}

/** Each contact's way into `ways` (3 a contact), world and level (machine.stack.chain_qp.spun): the twist's `way` where
    the robot's text turns it not; turned (chain_wz, rad/s about up), each sled point the way the told planar twist
    carries it round the middle of the sled's felt forces, (0, 0, 0) where none. */
static void spun(const wbc_step_t *p, const double way[3], double *ways)
{
  const int    k = p->nc;
  const double speed = fabs(p->chain_vx);
  const double spin = p->chain_wz;
  double       bore = 0.0;
  double       cx = 0.0;
  double       cz = 0.0;

  for (int i = 0; i < k; i++)
  {
    const double *f = p->cf[i];
    const double  w = ((spin != 0.0) ? (double)sledded(p, i) : 0.0) * sqrt(((f[0] * f[0]) + (f[1] * f[1])) + (f[2] * f[2]));

    for (int c = 0; c < 3; c++)
    {
      ways[(3 * i) + c] = (spin == 0.0) ? way[c] : 0.0;
    }
    bore = bore + w;
    cx = cx + (w * p->cp[i][0]);
    cz = cz + (w * p->cp[i][2]);
  }
  if ((spin != 0.0) && (bore > 0.0))
  {
    cx = cx / bore;
    cz = cz / bore;
    for (int i = 0; i < k; i++)
    {
      const double ax = (speed * way[0]) + (spin * (p->cp[i][2] - cz));
      const double az = (speed * way[2]) - (spin * (p->cp[i][0] - cx));
      const double n = sqrt((ax * ax) + (az * az));
      const int    keep = (n > 0.0) ? sledded(p, i) : 0;

      ways[3 * i] = (keep != 0) ? (ax / n) : ways[3 * i];
      ways[(3 * i) + 2] = (keep != 0) ? (az / n) : ways[(3 * i) + 2];
    }
  }
}

typedef struct
{
  double *J;
  double *Jp;
  double *Jg;
  double *JA;
  double *Jv;
  double *dJv;
  double *Q;
  double *R;
  double *r;
  double *want;
  double *RP;
  double *RG;
  double *x;
  double *jv6;
  double *held;
  double *Mpp;
  double *Mpg;
  double *Minv;
  double *rhsh;
  double *MA;
  double *hA;
  double *qddP;
  double *qddP0;
  double *z;
  double *qdd1;
  double *qdd0;
  double *tau1;
  double *tau0;
  double *tau;
  double *limit;
  double *nlimit;
  double *lo;
  double *hi;
  double *zeros;
} chain_ws_t;

/** Carve aligned arrays for `wbc_chain` from `*w`. */
static void carve_ws(double **w, int n, int nd, int nh, int nc, int np_, chain_ws_t *c)
{
  const int k3 = 3 * nc;
  const int ng = nd + nh;

  c->J = carve(w, (k3 * n) + 1);
  c->Jp = carve(w, (k3 * np_) + 1);
  c->Jg = carve(w, (k3 * ng) + 1);
  c->JA = carve(w, (k3 * nd) + 1);
  c->Jv = carve(w, k3 + 1);
  c->dJv = carve(w, k3 + 1);
  c->Q = carve(w, (9 * nc) + 1);
  c->R = carve(w, PLAN_ROWS * n);
  c->r = carve(w, PLAN_ROWS);
  c->want = carve(w, nd);
  c->RP = carve(w, PLAN_ROWS * np_);
  c->RG = carve(w, PLAN_ROWS * ng);
  c->x = carve(w, nd);
  c->jv6 = carve(w, 6);
  c->held = carve(w, nh + 1);
  c->Mpp = carve(w, np_ * np_);
  c->Mpg = carve(w, np_ * ng);
  c->Minv = carve(w, np_ * np_);
  c->rhsh = carve(w, np_);
  c->MA = carve(w, nd * (np_ + ng));
  c->hA = carve(w, nd);
  c->qddP = carve(w, np_);
  c->qddP0 = carve(w, np_);
  c->z = carve(w, k3 + 1);
  c->qdd1 = carve(w, n);
  c->qdd0 = carve(w, n);
  c->tau1 = carve(w, nd);
  c->tau0 = carve(w, nd);
  c->tau = carve(w, nd);
  c->limit = carve(w, nd);
  c->nlimit = carve(w, nd);
  c->lo = carve(w, nd);
  c->hi = carve(w, nd);
  c->zeros = carve(w, nd);
}

/** Passive and given index arrays `P` and `given`; returns `np_`. */
static int build_indices(const wbc_step_t *p, int *P, int *given)
{
  int hung[WBC_STEP_N] = {0};
  int np_ = 0;

  for (int i = 0; i < p->npass; i++)
  {
    hung[p->passive[i]] = 1;
  }
  for (int i = 0; i < p->n; i++)
  {
    if ((i < 6) || (hung[i] != 0))
    {
      P[np_] = i;
      np_++;
    }
  }
  for (int i = 0; i < p->nd; i++)
  {
    given[i] = p->act[i];
  }
  for (int i = 0; i < p->nheld; i++)
  {
    given[p->nd + i] = p->held[i];
  }
  return np_;
}

/** Task projection blocks and initial accelerations for the QP. */
static void chain_prep(const wbc_step_t *p, int np_, const int *P, const int *given, const chain_ws_t *c, int m1)
{
  const int n = p->n;
  const int ng = p->nd + p->nheld;

  for (int i = 0; i < m1; i++)
  {
    for (int a = 0; a < np_; a++)
    {
      c->RP[(i * np_) + a] = c->R[(i * n) + P[a]];
    }
    for (int g = 0; g < ng; g++)
    {
      c->RG[(i * ng) + g] = c->R[(i * n) + given[g]];
    }
  }
}

/** Scatter QP accelerations into `qdd1` and `qdd0` and store contact forces on `p`. */
static void scatter_qdd(wbc_step_t *p, int np_, const int *P, const chain_ws_t *c)
{
  const int n = p->n;

  for (int i = 0; i < p->nc; i++)
  {
    for (int k = 0; k < 3; k++)
    {
      p->forces[i][k] = c->z[(3 * i) + k];
    }
  }
  (void)memset(c->qdd1, 0, (size_t)n * sizeof(double));
  (void)memset(c->qdd0, 0, (size_t)n * sizeof(double));
  for (int i = 0; i < p->nd; i++)
  {
    c->qdd1[p->act[i]] = c->x[i];
  }
  for (int i = 0; i < p->nheld; i++)
  {
    c->qdd0[p->held[i]] = c->held[i];
    c->qdd1[p->held[i]] = c->held[i];
  }
  for (int a = 0; a < np_; a++)
  {
    c->qdd1[P[a]] = c->qddP[a];
    c->qdd0[P[a]] = c->qddP0[a];
  }
}

/** Shrink torques toward `tau0` and zero when limits are exceeded. */
static double shrink_chain(const wbc_step_t *p, const chain_ws_t *c, int met, const double *plim,
                           const double *nplim, const double *ptau1)
{
  const int nd = p->nd;
  const int n = p->n;
  double    ptau0[WBC_STEP_D];
  double    ptau[WBC_STEP_D];
  double    scale = 1.0;
  double    s0 = 1.0;
  int       over0 = 0;

  if (met == 0)
  {
    wbc_step_paired(nd, p->npairs, p->pairs, p->kt, c->tau0, ptau0);
    const double sj = wbc_step_shrunk(nd, c->tau1, c->tau0, c->nlimit, c->limit);
    const double sm = wbc_step_shrunk(nd, ptau1, ptau0, nplim, plim);

    scale = (sm < sj) ? sm : sj;
    for (int i = 0; i < nd; i++)
    {
      c->tau[i] = c->tau0[i] + (scale * (c->tau1[i] - c->tau0[i]));
      ptau[i] = ptau0[i] + (scale * (ptau1[i] - ptau0[i]));
      over0 = ((over0 != 0) || (fabs(c->tau0[i]) > c->limit[i]) || (fabs(ptau0[i]) > plim[i])) ? 1 : 0;
    }
    for (int i = 0; i < n; i++)
    {
      c->qdd1[i] = c->qdd0[i] + (scale * (c->qdd1[i] - c->qdd0[i]));
    }
  }
  /* what it stands with is past its limits too: the whole toward none */
  if (over0 != 0)
  {
    const double s0j = wbc_step_shrunk(nd, c->tau, c->zeros, c->nlimit, c->limit);
    const double s0m = wbc_step_shrunk(nd, ptau, c->zeros, nplim, plim);

    s0 = (s0m < s0j) ? s0m : s0j;
  }
  if (s0 < 1.0)
  {
    for (int i = 0; i < nd; i++)
    {
      c->tau[i] = s0 * c->tau[i];
    }
    for (int i = 0; i < n; i++)
    {
      c->qdd1[i] = s0 * c->qdd1[i];
    }
  }
  return s0 * scale;
}

/** Finalize chain torques, overloads, paired flags, and output fields on `p`. */
static void store_chain(wbc_step_t *p, const chain_ws_t *c, int met)
{
  const int nd = p->nd;
  double    plim[WBC_STEP_D];
  double    nplim[WBC_STEP_D];
  double    ptau1[WBC_STEP_D];
  double    pclamp[WBC_STEP_D];
  double    scale = 1.0;
  int       any_over = 0;

  wbc_step_paired_limit(nd, p->npairs, p->pairs, p->kt, c->limit, plim);
  wbc_step_paired(nd, p->npairs, p->pairs, p->kt, c->tau1, ptau1);
  for (int i = 0; i < nd; i++)
  {
    nplim[i] = -plim[i];
    any_over = ((any_over != 0) || (fabs(c->tau1[i]) > c->limit[i]) || (fabs(ptau1[i]) > plim[i])) ? 1 : 0;
  }
  if ((met == 0) && (any_over != 0))
  {
    scale = shrink_chain(p, c, met, plim, nplim, ptau1);
  }
  else
  {
    (void)memcpy(c->tau, c->tau1, (size_t)nd * sizeof(double));
  }
  wbc_step_paired_limit(nd, p->npairs, p->pairs, p->kt, p->clamp, pclamp);
  for (int i = 0; i < nd; i++)
  {
    p->over[i] = (fabs(c->tau1[i]) > (p->clamp[i] * (1.0 + 1e-6))) || (fabs(ptau1[i]) > (pclamp[i] * (1.0 + 1e-6)));
    p->load[i] = npmax(fabs(c->tau1[i]) / p->clamp[i], fabs(ptau1[i]) / pclamp[i]);
    p->tau[i] = npclip(c->tau[i], c->lo[i], c->hi[i]);
  }
  for (int q = 0; q < p->npairs; q++)
  {
    const int a = p->pairs[q][0];
    const int b = p->pairs[q][1];
    const int either = ((p->over[a] != 0) || (p->over[b] != 0)) ? 1 : 0;

    p->over[b] = either;
    p->over[a] = either;
  }
  (void)memcpy(p->qacc, c->qdd1, (size_t)p->n * sizeof(double));
  p->bears[1] = 0.0;
  p->bears[0] = 0.0;
  p->cop_n = 0;
  p->scale = scale;
}

/** The pass of a robot whose contacts have room: 0, or 1 where its passive joints' inertia or its QP has no answer. */
static int chain_stepped(wbc_step_t *p)
{
  int        P[WBC_STEP_N];
  int        given[WBC_STEP_D + WBC_STEP_N];
  int        np_;
  int        m1 = 0;
  int        met = 0;
  /* misra-deviation(11.4): the workspace's first cache line, its address's low bits: the carve's rows load aligned */
  double    *base = (double *)(((uintptr_t)p->work + 63u) & ~(uintptr_t)63u);
  double    *w = base;
  double     slide[3] = {0.0, 0.0, 0.0};
  double     ways[3 * WBC_STEP_C];
  chain_ws_t c;

  np_ = build_indices(p, P, given);
  carve_ws(&w, p->n, p->nd, p->nheld, p->nc, np_, &c);
  for (int i = 0; i < p->nd; i++)
  {
    c.zeros[i] = 0.0;
  }
  for (int i = 0; i < p->nheld; i++)
  {
    c.held[i] = (-p->held_k) * p->v[p->held[i]];
  }
  jacobians(p, P, given, np_, c.J, c.Q, c.Jp, c.Jg, c.JA, c.dJv, c.Jv);
  masses(p, P, given, np_, c.Mpp, c.Mpg, c.rhsh, c.MA, c.hA, c.limit, c.nlimit, c.lo, c.hi);

  /* its passive joints' inertia inverted; then an answer within the workspace */
  const bool inverted = wbc_inv(&p->blas, VIEW(c.Mpp, np_, 1), np_, c.Minv, w) == 0;

  if (inverted)
  {
    m1 = wbc_chain_tasks(p, c.R, c.r, c.want, c.jv6);
    chain_prep(p, np_, P, given, &c, m1);
    slid(p, slide);
    spun(p, slide, ways);
  }
  const bool solved = inverted
                      && (wbc_chain_qp(p, np_, p->nd + p->nheld, 3 * p->nc, c.held, c.Minv, c.Mpg, c.rhsh, c.Jp, c.Jg, c.Jv,
                                       c.dJv, c.Q, c.RP, c.RG, c.r, m1, c.want, ways, c.MA, c.hA, c.JA, c.lo, c.hi, c.x,
                                       c.qddP, c.z, c.tau1, &p->residual, &met, c.qddP0, c.tau0, &w) == 0)
                      && (w <= &base[WBC_STEP_WORK - 64]);

  if (solved)
  {
    scatter_qdd(p, np_, P, &c);
    store_chain(p, &c, met);
  }
  return solved ? 0 : 1;
}

int wbc_chain(wbc_step_t *p)
{
  return (p->nc <= WBC_STEP_C) ? chain_stepped(p) : 1;
}
