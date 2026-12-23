/** wbc_chain_qp.c - machine.stack.chain_qp (wbc_step.h): the robot's step in closed chains as one QP - the unknowns u =
    (x, zeta), level 1's affine maps through its dynamics, the answer's parts -, its rows and levels in
    wbc_chain_rows.c; numpy's arithmetic and the robot's own products (wbc_fixed.h) operation for operation, every product in
    python's order and layout; carved 64-byte aligned from the step's workspace. Portable C11, the host's alone. */
#include "wbc_np.h"
#include "wbc_step.h"

#include <math.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

/** `count` doubles from `*at` on, the next carve 64-byte aligned. */
static double *carve(double **at, int count)
{
  double *out = *at;

  *at = &out[(count + 7) & ~7];
  return out;
}

/** numpy's `a @ b`, a (m, n) and b (n, p) C-ordered, into o (m, p). */
static void mm(const wbc_blas_t *l, const double *a, const double *b, double *o, int m, int n, int p)
{
  wbc_matmul(l, VIEW(a, n, 1), VIEW(b, p, 1), o, p, 1, m, n, p);
}

/** numpy's `a @ x`, a (m, n) C-ordered, into y (m). */
static void mv(const wbc_blas_t *l, const double *a, const double *x, double *y, int m, int n)
{
  wbc_matmul(l, VIEW(a, n, 1), VIEW(x, 1, 0), y, 1, 0, m, n, 1);
}

/** Columns `from` to `to` of `a` (m rows of `cols`) as a C-ordered copy (numpy's ascontiguousarray of a slice). */
static void sliced(const double *restrict a, int m, int cols, int from, int to, double *restrict out)
{
  for (int i = 0; i < m; i++)
  {
    for (int j = from; j < to; j++)
    {
      out[(i * (to - from)) + (j - from)] = a[(i * cols) + j];
    }
  }
}

/** machine.stack.chain_qp.framed: `M` (3k rows of `cols`) with each contact's three rows turned into its frame. */
static void framed(const double *restrict Q, int k, const double *restrict M, int cols, double *restrict out)
{
  for (int i = 0; i < k; i++)
  {
    for (int a = 0; a < 3; a++)
    {
      for (int c = 0; c < cols; c++)
      {
        out[(((3 * i) + a) * cols) + c] = ((Q[(9 * i) + (3 * a)] * M[((3 * i) * cols) + c]) + (Q[(9 * i) + (3 * a) + 1] * M[(((3 * i) + 1) * cols) + c]))
                                      + (Q[(9 * i) + (3 * a) + 2] * M[(((3 * i) + 2) * cols) + c]);
      }
    }
  }
}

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
  double       t[3];
  double       nt;

  if ((q[1] >= sqrt(0.5)) && (fabs(sn) < p->chain_tilt) && ((slide[0] != 0.0) || (slide[2] != 0.0)))
  {
    for (int c = 0; c < 3; c++)
    {
      t[c] = slide[c] - (sn * q[c]);
    }
    nt = sqrt((t[0] * t[0]) + (t[1] * t[1]) + (t[2] * t[2]));
    if (nt > 0.0)
    {
      const double *jv = &Jv[3 * i];
      const double  vt1 = ((q[3] * jv[0]) + (q[4] * jv[1])) + (q[5] * jv[2]);
      const double  vt2 = ((q[6] * jv[0]) + (q[7] * jv[1])) + (q[8] * jv[2]);
      double        vs;

      st[2 * i] = (((q[3] * t[0]) + (q[4] * t[1])) + (q[5] * t[2])) / nt;
      st[(2 * i) + 1] = (((q[6] * t[0]) + (q[7] * t[1])) + (q[8] * t[2])) / nt;
      vs = (vt1 * st[2 * i]) + (vt2 * st[(2 * i) + 1]);
      mode[i] = (fabs(vs) > p->chain_slide_m_s) ? 2 : 1;
      if (mode[i] == 2)
      {
        const double sgn = (vs > 0.0) ? 1.0 : -1.0;

        cols[0] = 1.0;
        cols[1] = -(mu_i * (sgn * st[2 * i]));
        cols[2] = -(mu_i * (sgn * st[(2 * i) + 1]));
        width[i] = 1;
      }
    }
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
    mode[i] = 0;
    st[(2 * i) + 1] = 0.0;
    st[2 * i] = 0.0;
    for (int j = 0; j < k; j++)
    {
      const double *cj = p->cf[j];

      by = by + (((p->cpatch[j] == p->cpatch[i]) ? 1.0 : 0.0) * sqrt((cj[0] * cj[0]) + (cj[1] * cj[1]) + (cj[2] * cj[2])));
    }
    bears[i] = (by >= p->chain_hold_n) && !freed(p, i);
    mu[i] = sled ? p->chain_mu : p->chain_anchor_mu;
    width[i] = 3;
    if (sled != 0)
    {
      sled_mode(p, i, &Q[9 * i], &slide[3 * i], Jv, mu[i], width, mode, st, cols[i]);
    }
    nz += width[i];
  }
  laid_S(k, nz, width, cols, S);
  return nz;
}

/** The maps' own rows, carved from *w after the scratch's (machine.stack.chain_qp.affine). */
static void mapped(wbc_maps_t *m, double **w)
{
  const int np_ = m->np;
  const int nd = m->nd;
  const int nz = m->nz;
  const int k3 = m->k3;
  const int m1 = m->m1;

  m->p0 = carve(w, np_);
  m->Px = carve(w, np_ * nd);
  m->Pz = carve(w, (np_ * nz) + 1);
  m->a0 = carve(w, k3 + 1);
  m->Ax = carve(w, (k3 * nd) + 1);
  m->Az = carve(w, (k3 * nz) + 1);
  m->Rx = carve(w, ((m1 + 3) * nd) + 1);
  m->Rz = carve(w, ((m1 + 3) * nz) + 1);
  m->rr = carve(w, m1 + 4);
  m->t0 = carve(w, nd);
  m->Tx = carve(w, nd * nd);
  m->Tz = carve(w, (nd * nz) + 1);
}

/** The robot's rise's centre of mass task where its rise's gate holds it (machine.stack.chain.leaned): three rows on
    the contacts' forces alone, (lean / m) sum Q^T S zeta = lean (a* - g), each contact's block of TS summed in turn. */
static void leaned(const wbc_step_t *p, wbc_maps_t *m, const double *TS)
{
  const int nd = m->nd;
  const int nz = m->nz;
  const int m1 = m->m1;
  const int k = m->k3 / 3;

  if ((p->lean > 0.0) && (k > 0))
  {
    const double scale = p->lean / p->M[0];

    for (int a = 0; a < 3; a++)
    {
      for (int c = 0; c < nd; c++)
      {
        m->Rx[((m1 + a) * nd) + c] = 0.0;
      }
      for (int c = 0; c < nz; c++)
      {
        double sum = 0.0;

        for (int i = 0; i < k; i++)
        {
          sum = sum + TS[(((3 * i) + a) * nz) + c];
        }
        m->Rz[((m1 + a) * nz) + c] = scale * sum;
      }
    }
    m->rr[m1] = p->lean * (p->com_acc[0] - 0.0);
    m->rr[m1 + 1] = p->lean * (p->com_acc[1] - (-p->g));
    m->rr[m1 + 2] = p->lean * (p->com_acc[2] - 0.0);
    m->m1 = m1 + 3;
  }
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
    at += (holds[i] ? 2 : 3) + ((width[i] == 3) ? 8 : 0) + ((mode[i] == 1) ? 2 : 0);
  }
}

typedef struct
{
  double *TS;
  double *MpgD;
  double *MpgH;
  double *JgD;
  double *JgH;
  double *JpT;
  double *t;
  double *t2;
  double *JT;
  double *Cx;
  double *Cz;
  double *c0;
  double *c1;
  double *RGD;
  double *RGH;
  double *tm;
  double *MAP;
  double *MAD;
  double *MAH;
  double *JAT;
  double *td;
  double *tz;
} aff_ws_t;

static void carve_aff(const wbc_maps_t *m, int ng, double **w, aff_ws_t *a)
{
  const int np_ = m->np;
  const int nd = m->nd;
  const int nz = m->nz;
  const int k3 = m->k3;
  const int m1 = m->m1;
  const int nh = ng - nd;

  a->TS = carve(w, (k3 * nz) + 1);
  a->MpgD = carve(w, np_ * nd);
  a->MpgH = carve(w, (np_ * nh) + 1);
  a->JgD = carve(w, (k3 * nd) + 1);
  a->JgH = carve(w, (k3 * nh) + 1);
  a->JpT = carve(w, (np_ * k3) + 1);
  a->t = carve(w, np_);
  a->t2 = carve(w, np_);
  a->JT = carve(w, (np_ * nz) + 1);
  a->Cx = carve(w, (k3 * nd) + 1);
  a->Cz = carve(w, (k3 * nz) + 1);
  a->c0 = carve(w, k3 + 1);
  a->c1 = carve(w, k3 + 1);
  a->RGD = carve(w, (m1 * nd) + 1);
  a->RGH = carve(w, (m1 * nh) + 1);
  a->tm = carve(w, m1 + 1);
  a->MAP = carve(w, nd * np_);
  a->MAD = carve(w, nd * nd);
  a->MAH = carve(w, (nd * nh) + 1);
  a->JAT = carve(w, (nd * k3) + 1);
  a->td = carve(w, nd);
  a->tz = carve(w, (nd * nz) + 1);
}

/** Passive-joint affine map qdd_P = p0 + Px x + Pz zeta. */
static void affine_p(const wbc_blas_t *l, const wbc_maps_t *m, const aff_ws_t *a, const double *held,
                     const double *Minv, const double *Mpg, int ng, const double *rhs0, const double *Jp,
                     const double *Jg, const double *Q, const double *S)
{
  const int np_ = m->np;
  const int nd = m->nd;
  const int nz = m->nz;
  const int k3 = m->k3;
  const int nh = ng - nd;
  const int k = k3 / 3;
  double    QT[9];

  for (int i = 0; i < k; i++)
  {
    for (int rw = 0; rw < 3; rw++)
    {
      for (int c = 0; c < 3; c++)
      {
        QT[(3 * rw) + c] = Q[(9 * i) + (3 * c) + rw];
      }
    }
    mm(l, QT, &S[3 * i * nz], &a->TS[3 * i * nz], 3, 3, nz);
  }
  sliced(Mpg, np_, ng, 0, nd, a->MpgD);
  sliced(Mpg, np_, ng, nd, ng, a->MpgH);
  sliced(Jg, k3, ng, 0, nd, a->JgD);
  sliced(Jg, k3, ng, nd, ng, a->JgH);
  for (int rw = 0; rw < k3; rw++)
  {
    for (int i = 0; i < np_; i++)
    {
      a->JpT[(i * k3) + rw] = Jp[(rw * np_) + i];
    }
  }
  mv(l, a->MpgH, held, a->t, np_, nh);
  for (int i = 0; i < np_; i++)
  {
    a->t2[i] = rhs0[i] - a->t[i];
  }
  mv(l, Minv, a->t2, m->p0, np_, np_);
  mm(l, Minv, a->MpgD, m->Px, np_, np_, nd);
  for (int i = 0; i < (np_ * nd); i++)
  {
    m->Px[i] = -m->Px[i];
  }
  mm(l, a->JpT, a->TS, a->JT, np_, k3, nz);
  mm(l, Minv, a->JT, m->Pz, np_, np_, nz);
}

/** Contact acceleration and task affine maps. */
static void affine_ar(const wbc_step_t *p, wbc_maps_t *m, const aff_ws_t *a, const double *held, int ng,
                      const double *Jp, const double *dJv, const double *Q, const double *RP, const double *RG,
                      const double *r)
{
  const wbc_blas_t *l = &p->blas;
  const int         np_ = m->np;
  const int         nd = m->nd;
  const int         nz = m->nz;
  const int         k3 = m->k3;
  const int         m1 = m->m1;
  const int         nh = ng - nd;
  const int         k = k3 / 3;

  mv(l, Jp, m->p0, a->c0, k3, np_);
  mv(l, a->JgH, held, a->c1, k3, nh);
  for (int rw = 0; rw < k3; rw++)
  {
    a->c0[rw] = (a->c0[rw] + a->c1[rw]) + dJv[rw];
  }
  framed(Q, k, a->c0, 1, m->a0);
  mm(l, Jp, m->Px, a->Cx, k3, np_, nd);
  for (int i = 0; i < (k3 * nd); i++)
  {
    a->Cx[i] = a->Cx[i] + a->JgD[i];
  }
  framed(Q, k, a->Cx, nd, m->Ax);
  mm(l, Jp, m->Pz, a->Cz, k3, np_, nz);
  framed(Q, k, a->Cz, nz, m->Az);
  sliced(RG, m1, ng, 0, nd, a->RGD);
  sliced(RG, m1, ng, nd, ng, a->RGH);
  mm(l, RP, m->Px, m->Rx, m1, np_, nd);
  for (int i = 0; i < (m1 * nd); i++)
  {
    m->Rx[i] = m->Rx[i] + a->RGD[i];
  }
  mm(l, RP, m->Pz, m->Rz, m1, np_, nz);
  mv(l, RP, m->p0, a->tm, m1, np_);
  for (int i = 0; i < m1; i++)
  {
    m->rr[i] = r[i] - a->tm[i];
  }
  mv(l, a->RGH, held, a->tm, m1, nh);
  for (int i = 0; i < m1; i++)
  {
    m->rr[i] = m->rr[i] - a->tm[i];
  }
  leaned(p, m, a->TS);
}

/** Torque affine map t0 + Tx x + Tz zeta. */
static void affine_t(const wbc_blas_t *l, const wbc_maps_t *m, const aff_ws_t *a, const double *held, int ng,
                     const double *MA, const double *hA, const double *JA)
{
  const int np_ = m->np;
  const int nd = m->nd;
  const int nz = m->nz;
  const int k3 = m->k3;
  const int nh = ng - nd;

  sliced(MA, nd, np_ + ng, 0, np_, a->MAP);
  sliced(MA, nd, np_ + ng, np_, np_ + nd, a->MAD);
  sliced(MA, nd, np_ + ng, np_ + nd, np_ + ng, a->MAH);
  for (int rw = 0; rw < k3; rw++)
  {
    for (int i = 0; i < nd; i++)
    {
      a->JAT[(i * k3) + rw] = JA[(rw * nd) + i];
    }
  }
  mv(l, a->MAP, m->p0, m->t0, nd, np_);
  mv(l, a->MAH, held, a->td, nd, nh);
  for (int i = 0; i < nd; i++)
  {
    m->t0[i] = (m->t0[i] + a->td[i]) + hA[i];
  }
  mm(l, a->MAP, m->Px, m->Tx, nd, np_, nd);
  for (int i = 0; i < (nd * nd); i++)
  {
    m->Tx[i] = m->Tx[i] + a->MAD[i];
  }
  mm(l, a->MAP, m->Pz, m->Tz, nd, np_, nz);
  mm(l, a->JAT, a->TS, a->tz, nd, k3, nz);
  for (int i = 0; i < (nd * nz); i++)
  {
    m->Tz[i] = m->Tz[i] - a->tz[i];
  }
}

/** machine.stack.chain_qp.affine: the maps of u, carved from *w. */
static void affine(const wbc_step_t *p, wbc_maps_t *m, const double *held, const double *Minv, const double *Mpg, int ng,
                   const double *rhs0, const double *Jp, const double *Jg, const double *dJv, const double *Q, const double *S,
                   const double *RP, const double *RG, const double *r, const double *MA, const double *hA, const double *JA,
                   double **w)
{
  aff_ws_t a;

  carve_aff(m, ng, w, &a);
  mapped(m, w);
  affine_p(&p->blas, m, &a, held, Minv, Mpg, ng, rhs0, Jp, Jg, Q, S);
  affine_ar(p, m, &a, held, ng, Jp, dJv, Q, RP, RG, r);
  affine_t(&p->blas, m, &a, held, ng, MA, hA, JA);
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
  mv(l, S, &u[nd], zl, k3, m->nz);
  mv(l, m->Ax, x, al, k3, nd);
  for (int rw = 0; rw < k3; rw++)
  {
    al[rw] = m->a0[rw] + al[rw];
  }
  mv(l, m->Az, &u[nd], S, k3, m->nz);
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
    mv(l, QT, &zl[3 * i], &z[3 * i], 3, 3);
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

  mv(l, m->Px, x, qddP, np_, nd);
  for (int a = 0; a < np_; a++)
  {
    qddP[a] = m->p0[a] + qddP[a];
  }
  mv(l, m->Pz, &u[nd], tp, np_, m->nz);
  for (int a = 0; a < np_; a++)
  {
    qddP[a] = qddP[a] + tp[a];
  }
  mv(l, m->Tx, x, tau, nd, nd);
  for (int i = 0; i < nd; i++)
  {
    tau[i] = m->t0[i] + tau[i];
  }
  mv(l, m->Tz, &u[nd], tn, nd, m->nz);
  for (int i = 0; i < nd; i++)
  {
    tau[i] = tau[i] + tn[i];
  }
  mv(l, m->Pz, &u[nd], qddP0, np_, m->nz);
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

  if (ma >= 0)
  {
    for (int i = 0; i < k; i++)
    {
      if (holds[i] && bears[i] && (p->cpatch[i] >= p->carpal) && (p->cpatch[i] < (3 * p->carpal)))
      {
        hands[nh] = i;
        nh++;
      }
    }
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
  double *restrict  S = carve(w, (k3 * k3) + 1);
  double *restrict  H1;
  double *restrict  g1;
  double *restrict  G1;
  double *restrict  A;
  double *restrict  b;
  double *restrict  u;
  double *restrict  zl = carve(w, k3 + 1);
  double *restrict  al = carve(w, k3 + 1);
  double *restrict  tp = carve(w, np_);
  double *restrict  tn = carve(w, nd);
  double *restrict  fv = carve(w, k3 + 1);

  m.np = np_;
  m.nd = nd;
  m.k3 = k3;
  m.m1 = m1;
  keyed(p, k, key, let);
  m.nz = unknowns(p, Q, slide, Jv, width, S, mu, bears, sled, mode, st);
  nu = nd + m.nz;
  holding(p, k, slide, width, bears, sled, mode, let, holds, stick, zrow);
  affine(p, &m, held, Minv, Mpg, ng, rhs0, Jp, Jg, dJv, Q, S, RP, RG, r, MA, hA, JA, w);
  H1 = carve(w, nu * nu);
  g1 = carve(w, nu);
  G1 = carve(w, nu * nu);
  A = carve(w, WBC_QP_M * nu);
  b = carve(w, WBC_QP_M);
  u = carve(w, nu);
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
