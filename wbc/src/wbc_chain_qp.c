/** wbc_chain_qp.c - machine.stack.chain_qp (wbc_step.h): the robot's step in closed chains as one QP - the unknowns u =
    (x, zeta), level 1's affine maps through its dynamics, the answer's parts -, its rows and levels in
    wbc_chain_rows.c; numpy's arithmetic and the robot's own products (wbc_fixed.h) operation for operation, every product in
    python's order and layout; carved 64-byte aligned from the step's workspace. Portable C11, the host's alone. */
#include "wbc_chain_maps.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

/** machine.stack.chain_qp.freed: whether contact `i` is on a foot told free. */
static int freed(const wbc_step_t *p, int i)
{
  const int let = 3 * p->carpal;
  const int patch = p->cpatch[i];
  const int body = p->cbody[i];
  const int foot = ((let > 0) && (patch >= let)) ? ((patch / let) - 1) : ((body < 0) ? (-1 - body) : -1);

  return ((foot >= 0) && (foot < 2)) && p->chain_free[foot];
}

/** machine.stack.chain_qp.keyed and the let set's reading: each contact's key (body, patch, ordinal among those of
    both) and whether the plan let it go last pass (p->chain_let). */
static void keyed(const wbc_step_t *p, int k, int key[][3], int *let)
{
  for (int i = 0; i < k; i++)
  {
    key[i][0] = p->cbody[i];
    key[i][1] = p->cpatch[i];
    key[i][2] = 0;
    for (int j = 0; j < i; j++)
    {
      key[i][2] += ((p->cbody[j] == p->cbody[i]) && (p->cpatch[j] == p->cpatch[i]));
    }
    let[i] = 0;
    for (int j = 0; j < p->chain_nlet; j++)
    {
      let[i] = let[i] || ((p->chain_let[j][0] == key[i][0]) && (p->chain_let[j][1] == key[i][1]) && (p->chain_let[j][2] == key[i][2]));
    }
  }
}

/** machine.stack.chain_qp.letting: the contacts let go for the next pass into p->chain_let - a held one whose row z_n
    >= 0 (`zrow`) level 1 held, a let one (`let`) the plan still lifts (al_n > 0) -; complementarity pass by pass. */
static void letting(wbc_step_t *p, int k, int key[][3], const int *holds, const int *let, const int *zrow, const double *al)
{
  p->chain_nlet = 0;
  for (int i = 0; i < k; i++)
  {
    int active = 0;

    for (int j = 0; j < p->chain_nheld[0]; j++)
    {
      active = ((active != 0) || (p->chain_held[0][j] == zrow[i])) ? 1 : 0;
    }
    if ((holds[i] && active) || (let[i] && (al[3 * i] > 0.0)))
    {
      (void)memcpy(p->chain_let[p->chain_nlet], key[i], sizeof(key[i]));
      p->chain_nlet++;
    }
  }
}

/** S (3k x nz): each contact's three rows of z from its columns of zeta - its own three, or the one a kinetic sled's
    `cols` weigh. */
static void laid_S(int k, int nz, const int *width, const double cols[][3], double *S)
{
  const int rows = 3 * k * nz;
  int       at = 0;

  (void)memset(S, 0, (size_t)rows * sizeof(double));
  for (int i = 0; i < k; i++)
  {
    for (int c = 0; c < 3; c++)
    {
      if (width[i] == 1)
      {
        S[(((3 * i) + c) * nz) + at] = cols[i][c];
      }
      else
      {
        S[(((3 * i) + c) * nz) + at + c] = 1.0;
      }
    }
    at += width[i];
  }
}

/** Sled tangent/mode classification for contact `i` on a level slide. */
static void sled_mode(const wbc_step_t *p, int i, const double *q, const double *slide, const double *Jv,
                      double mu_i, int *width, int *mode, double *st, double cols[3])
{
  const double sn = ((q[0] * slide[0]) + (q[1] * slide[1])) + (q[2] * slide[2]);
  const bool   level = (q[1] >= sqrt(0.5)) && (fabs(sn) < p->chain_tilt) && ((slide[0] != 0.0) || (slide[2] != 0.0));
  const double t[3] = {slide[0] - (sn * q[0]), slide[1] - (sn * q[1]), slide[2] - (sn * q[2])};
  const double nt = level ? sqrt((t[0] * t[0]) + (t[1] * t[1]) + (t[2] * t[2])) : 0.0;

  if (nt > 0.0)
  {
    const double *jv = &Jv[3 * i];
    const double  vt1 = ((q[3] * jv[0]) + (q[4] * jv[1])) + (q[5] * jv[2]);
    const double  vt2 = ((q[6] * jv[0]) + (q[7] * jv[1])) + (q[8] * jv[2]);

    st[2 * i] = (((q[3] * t[0]) + (q[4] * t[1])) + (q[5] * t[2])) / nt;
    st[(2 * i) + 1] = (((q[6] * t[0]) + (q[7] * t[1])) + (q[8] * t[2])) / nt;

    const double vs = (vt1 * st[2 * i]) + (vt2 * st[(2 * i) + 1]);
    const double sgn = (vs > 0.0) ? 1.0 : -1.0;
    const bool   slips = fabs(vs) > p->chain_slide_m_s;

    mode[i] = slips ? WBC_SLED_KINETIC : WBC_SLED_STATIC;
    cols[0] = slips ? 1.0 : cols[0];
    cols[1] = slips ? -(mu_i * (sgn * st[2 * i])) : cols[1];
    cols[2] = slips ? -(mu_i * (sgn * st[(2 * i) + 1])) : cols[2];
    width[i] = slips ? WBC_CONTACT_SLID : width[i];
  }
}

/** machine.stack.chain_qp.unknowns: each contact's width in zeta, S (3k x nz) zeta -> z in frames, its friction,
    whether it bears (its patch hold-n, its foot not told free), whether it is the robot's sled, its mode (1 a static
    sled told a twist on a level slide, 2 a kinetic one pinned against its slip, 0 other) and the way's unit tangent in
    its frame (st, 2 a contact); nz returned. */
static int unknowns(const wbc_step_t *p, const double *Q, const double *slide, const double *Jv, int *width, double *S,
                    double *mu, int *bears, int *sleds, int *mode, double *st)
{
  const int k = p->nc;
  int       nz = 0;
  double    cols[WBC_STEP_C][3] = {0};

  for (int i = 0; i < k; i++)
  {
    const int sled = ((p->cbody[i] >= 0) && (p->cpatch[i] < p->carpal)) ? 1 : 0;
    double    by = 0.0;

    sleds[i] = sled;
    mode[i] = WBC_SLED_NONE;
    st[(2 * i) + 1] = 0.0;
    st[2 * i] = 0.0;
    for (int j = 0; j < k; j++)
    {
      const double *cj = p->cf[j];

      by = by + (((p->cpatch[j] == p->cpatch[i]) ? 1.0 : 0.0) * sqrt((cj[0] * cj[0]) + (cj[1] * cj[1]) + (cj[2] * cj[2])));
    }
    bears[i] = (by >= p->chain_hold_n) && !freed(p, i);
    mu[i] = sled ? p->chain_mu : p->chain_anchor_mu;
    width[i] = WBC_CONTACT_FREE;
    if (sled != 0)
    {
      sled_mode(p, i, &Q[9 * i], &slide[3 * i], Jv, mu[i], width, mode, st, cols[i]);
    }
    nz += width[i];
  }
  laid_S(k, nz, width, cols, S);
  return nz;
}

/** A touching contact's normal is held unless let go or on a foot told free; an anchor's tangents stick where its patch
    bears, a seat's too while nothing tells the robot to slide - no contact's way (`slide`, 3 a contact) told
    (machine.stack.chain.step); each one's first row. */
static void holding(const wbc_step_t *p, int k, const double *slide, const int *width, const int *bears,
                    const int *sled, const int *mode, int *let, int *holds, int *stick, int *zrow)
{
  int told = 0;
  int at = 0;

  for (int i = 0; i < (3 * k); i++)
  {
    told = (slide[i] != 0.0) ? 1 : told;
  }
  for (int i = 0; i < k; i++)
  {
    const int loose = freed(p, i);

    let[i] = !loose && let[i];
    holds[i] = !loose && !let[i];
    stick[i] = holds[i] && bears[i] && (!sled[i] || !told);
    zrow[i] = at;
    at += (holds[i] ? 2 : 3) + ((width[i] == WBC_CONTACT_FREE) ? 8 : 0) + ((mode[i] == WBC_SLED_STATIC) ? 2 : 0);
  }
}

/** Unpack contact forces, complementarity residual, and let-set updates. */
static void qp_forces(wbc_step_t *p, const wbc_maps_t *m, double *S, const double *Q, const double *u,
                      int key[][3], const int *holds, const int *let, const int *zrow, double *zl, double *al,
                      double *x, double *z, double *residual)
{
  const wbc_blas_t *l = &p->blas;
  const int         nd = m->nd;
  const int         k3 = m->k3;
  const int         k = k3 / 3;
  double            QT[9];

  (void)memcpy(x, u, (size_t)nd * sizeof(double));
  wbc_np_mv(l, S, &u[nd], zl, k3, m->nz);
  wbc_np_mv(l, m->Ax, x, al, k3, nd);
  for (int rw = 0; rw < k3; rw++)
  {
    al[rw] = m->a0[rw] + al[rw];
  }
  wbc_np_mv(l, m->Az, &u[nd], S, k3, m->nz);
  *residual = 0.0;
  for (int i = 0; i < k; i++)
  {
    double gap;

    for (int a = 0; a < 3; a++)
    {
      for (int c = 0; c < 3; c++)
      {
        QT[(3 * a) + c] = Q[(9 * i) + (3 * c) + a];
      }
    }
    wbc_np_mv(l, QT, &zl[3 * i], &z[3 * i], 3, 3);
    al[3 * i] = al[3 * i] + S[3 * i];
    gap = fabs((zl[3 * i] < al[3 * i]) ? zl[3 * i] : al[3 * i]);
    *residual = (gap > *residual) ? gap : *residual;
  }
  letting(p, k, key, holds, let, zrow, al);
}

/** Unpack passive accelerations and joint torques for loaded and zero-ask solves. */
static void qp_motion(const wbc_blas_t *l, const wbc_maps_t *m, const double *u, const double *x, double *tp,
                      double *tn, double *qddP, double *tau, double *qddP0, double *tau0)
{
  const int np_ = m->np;
  const int nd = m->nd;

  wbc_np_mv(l, m->Px, x, qddP, np_, nd);
  for (int a = 0; a < np_; a++)
  {
    qddP[a] = m->p0[a] + qddP[a];
  }
  wbc_np_mv(l, m->Pz, &u[nd], tp, np_, m->nz);
  for (int a = 0; a < np_; a++)
  {
    qddP[a] = qddP[a] + tp[a];
  }
  wbc_np_mv(l, m->Tx, x, tau, nd, nd);
  for (int i = 0; i < nd; i++)
  {
    tau[i] = m->t0[i] + tau[i];
  }
  wbc_np_mv(l, m->Tz, &u[nd], tn, nd, m->nz);
  for (int i = 0; i < nd; i++)
  {
    tau[i] = tau[i] + tn[i];
  }
  wbc_np_mv(l, m->Pz, &u[nd], qddP0, np_, m->nz);
  for (int a = 0; a < np_; a++)
  {
    qddP0[a] = m->p0[a] + qddP0[a];
  }
  for (int i = 0; i < nd; i++)
  {
    tau0[i] = m->t0[i] + tn[i];
  }
}

/** Assemble rows, gather held hand contacts, and run two-level QP solve. */
static int qp_run_levels(wbc_step_t *p, const wbc_maps_t *m, const double *S, const int *width,
                         const double *mu, const int *holds, const int *bears, const int *stick, const int *mode,
                         const double *st, const double *Jv, const double *fv, const double *Q, const double *Jg,
                         int ng, const double *lo, const double *hi, const double *want, double *H1, double *g1,
                         double *G1, double *A, double *b, double *u, int *met, double **w)
{
  const int k = m->k3 / 3;
  int       hands[WBC_STEP_C] = {0};
  int       nh = 0;
  int       ma = wbc_chain_rows(p, m, S, width, mu, holds, stick, mode, st, Jv, fv, Q, lo, hi, H1, g1, G1, A, b, w);
  int       failed = 1;

  for (int i = 0; i < k; i++)
  {
    const bool palm = (holds[i] != 0) && (bears[i] != 0) && (p->cpatch[i] >= p->carpal) && (p->cpatch[i] < (3 * p->carpal));

    hands[nh] = i;
    nh += palm ? 1 : 0;
  }
  if (ma >= 0)
  {
    failed = wbc_chain_levels(p, m, H1, g1, G1, A, b, ma, Jg, ng, hands, nh, want, u, met, w);
  }
  return failed;
}

int wbc_chain_qp(wbc_step_t *p, int np_, int ng, int k3, const double *held, const double *Minv, const double *Mpg,
                 const double *rhs0, const double *Jp, const double *Jg, const double *Jv, const double *dJv,
                 const double *Q, const double *RP, const double *RG, const double *r, int m1, const double *want,
                 const double *slide, const double *MA, const double *hA, const double *JA, const double *lo,
                 const double *hi, double *restrict x, double *restrict qddP, double *restrict z, double *restrict tau,
                 double *restrict residual, int *restrict met, double *restrict qddP0, double *restrict tau0, double **w)
{
  const int         nd = p->nd;
  const int         k = k3 / 3;
  int               width[WBC_STEP_C] = {0};
  int               holds[WBC_STEP_C] = {0};
  int               nu;
  int               failed;
  int               key[WBC_STEP_C][3];
  int               let[WBC_STEP_C] = {0};
  int               zrow[WBC_STEP_C] = {0};
  int               sled[WBC_STEP_C] = {0};
  int               bears[WBC_STEP_C] = {0};
  int               stick[WBC_STEP_C] = {0};
  int               mode[WBC_STEP_C] = {0};
  double            mu[WBC_STEP_C];
  double            st[2 * WBC_STEP_C];
  wbc_maps_t        m;
  double *restrict  S = wbc_carved(w, (k3 * k3) + 1);
  double *restrict  H1;
  double *restrict  g1;
  double *restrict  G1;
  double *restrict  A;
  double *restrict  b;
  double *restrict  u;
  double *restrict  zl = wbc_carved(w, k3 + 1);
  double *restrict  al = wbc_carved(w, k3 + 1);
  double *restrict  tp = wbc_carved(w, np_);
  double *restrict  tn = wbc_carved(w, nd);
  double *restrict  fv = wbc_carved(w, k3 + 1);

  m.np = np_;
  m.nd = nd;
  m.k3 = k3;
  m.m1 = m1;
  keyed(p, k, key, let);
  m.nz = unknowns(p, Q, slide, Jv, width, S, mu, bears, sled, mode, st);
  nu = nd + m.nz;
  holding(p, k, slide, width, bears, sled, mode, let, holds, stick, zrow);
  wbc_chain_affine(p, &m, held, Minv, Mpg, ng, rhs0, Jp, Jg, dJv, Q, S, RP, RG, r, MA, hA, JA, w);
  H1 = wbc_carved(w, nu * nu);
  g1 = wbc_carved(w, nu);
  G1 = wbc_carved(w, nu * nu);
  A = wbc_carved(w, WBC_QP_M * nu);
  b = wbc_carved(w, WBC_QP_M);
  u = wbc_carved(w, nu);
  for (int rw = 0; rw < k3; rw++)
  {
    fv[rw] = p->cf[rw / 3][rw % 3];
  }
  failed = qp_run_levels(p, &m, S, width, mu, holds, bears, stick, mode, st, Jv, fv, Q, Jg, ng, lo, hi, want,
                         H1, g1, G1, A, b, u, met, w);
  if (failed == 0)
  {
    qp_forces(p, &m, S, Q, u, key, holds, let, zrow, zl, al, x, z, residual);
    qp_motion(&p->blas, &m, u, x, tp, tn, qddP, tau, qddP0, tau0);
  }
  return failed;
}
