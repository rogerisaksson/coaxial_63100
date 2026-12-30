/** wbc_chain_maps.c - the closed chain's affine maps (wbc_chain_qp.c): the passive joints' accelerations, the contacts', the
    tasks' rows and the torques, each by the unknowns u = (x, zeta); machine.stack.chain_qp.affine's arithmetic operation for
    operation. Portable C11, the host's alone. */
#include "wbc_chain_maps.h"

#include <math.h>
#include <string.h>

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

/** The maps' own rows, carved from *w after the scratch's (machine.stack.chain_qp.affine). */
static void mapped(wbc_maps_t *m, double **w)
{
  const int np_ = m->np;
  const int nd = m->nd;
  const int nz = m->nz;
  const int k3 = m->k3;
  const int m1 = m->m1;

  m->p0 = wbc_carved(w, np_);
  m->Px = wbc_carved(w, np_ * nd);
  m->Pz = wbc_carved(w, (np_ * nz) + 1);
  m->a0 = wbc_carved(w, k3 + 1);
  m->Ax = wbc_carved(w, (k3 * nd) + 1);
  m->Az = wbc_carved(w, (k3 * nz) + 1);
  m->Rx = wbc_carved(w, ((m1 + 3) * nd) + 1);
  m->Rz = wbc_carved(w, ((m1 + 3) * nz) + 1);
  m->rr = wbc_carved(w, m1 + 4);
  m->t0 = wbc_carved(w, nd);
  m->Tx = wbc_carved(w, nd * nd);
  m->Tz = wbc_carved(w, (nd * nz) + 1);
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

static void carve_aff(const wbc_maps_t *m, int ng, double **w, aff_ws_t *a)
{
  const int np_ = m->np;
  const int nd = m->nd;
  const int nz = m->nz;
  const int k3 = m->k3;
  const int m1 = m->m1;
  const int nh = ng - nd;

  a->TS = wbc_carved(w, (k3 * nz) + 1);
  a->MpgD = wbc_carved(w, np_ * nd);
  a->MpgH = wbc_carved(w, (np_ * nh) + 1);
  a->JgD = wbc_carved(w, (k3 * nd) + 1);
  a->JgH = wbc_carved(w, (k3 * nh) + 1);
  a->JpT = wbc_carved(w, (np_ * k3) + 1);
  a->t = wbc_carved(w, np_);
  a->t2 = wbc_carved(w, np_);
  a->JT = wbc_carved(w, (np_ * nz) + 1);
  a->Cx = wbc_carved(w, (k3 * nd) + 1);
  a->Cz = wbc_carved(w, (k3 * nz) + 1);
  a->c0 = wbc_carved(w, k3 + 1);
  a->c1 = wbc_carved(w, k3 + 1);
  a->RGD = wbc_carved(w, (m1 * nd) + 1);
  a->RGH = wbc_carved(w, (m1 * nh) + 1);
  a->tm = wbc_carved(w, m1 + 1);
  a->MAP = wbc_carved(w, nd * np_);
  a->MAD = wbc_carved(w, nd * nd);
  a->MAH = wbc_carved(w, (nd * nh) + 1);
  a->JAT = wbc_carved(w, (nd * k3) + 1);
  a->td = wbc_carved(w, nd);
  a->tz = wbc_carved(w, (nd * nz) + 1);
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
    wbc_np_mm(l, QT, &S[3 * i * nz], &a->TS[3 * i * nz], 3, 3, nz);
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
  wbc_np_mv(l, a->MpgH, held, a->t, np_, nh);
  for (int i = 0; i < np_; i++)
  {
    a->t2[i] = rhs0[i] - a->t[i];
  }
  wbc_np_mv(l, Minv, a->t2, m->p0, np_, np_);
  wbc_np_mm(l, Minv, a->MpgD, m->Px, np_, np_, nd);
  for (int i = 0; i < (np_ * nd); i++)
  {
    m->Px[i] = -m->Px[i];
  }
  wbc_np_mm(l, a->JpT, a->TS, a->JT, np_, k3, nz);
  wbc_np_mm(l, Minv, a->JT, m->Pz, np_, np_, nz);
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

  wbc_np_mv(l, Jp, m->p0, a->c0, k3, np_);
  wbc_np_mv(l, a->JgH, held, a->c1, k3, nh);
  for (int rw = 0; rw < k3; rw++)
  {
    a->c0[rw] = (a->c0[rw] + a->c1[rw]) + dJv[rw];
  }
  framed(Q, k, a->c0, 1, m->a0);
  wbc_np_mm(l, Jp, m->Px, a->Cx, k3, np_, nd);
  for (int i = 0; i < (k3 * nd); i++)
  {
    a->Cx[i] = a->Cx[i] + a->JgD[i];
  }
  framed(Q, k, a->Cx, nd, m->Ax);
  wbc_np_mm(l, Jp, m->Pz, a->Cz, k3, np_, nz);
  framed(Q, k, a->Cz, nz, m->Az);
  sliced(RG, m1, ng, 0, nd, a->RGD);
  sliced(RG, m1, ng, nd, ng, a->RGH);
  wbc_np_mm(l, RP, m->Px, m->Rx, m1, np_, nd);
  for (int i = 0; i < (m1 * nd); i++)
  {
    m->Rx[i] = m->Rx[i] + a->RGD[i];
  }
  wbc_np_mm(l, RP, m->Pz, m->Rz, m1, np_, nz);
  wbc_np_mv(l, RP, m->p0, a->tm, m1, np_);
  for (int i = 0; i < m1; i++)
  {
    m->rr[i] = r[i] - a->tm[i];
  }
  wbc_np_mv(l, a->RGH, held, a->tm, m1, nh);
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
  wbc_np_mv(l, a->MAP, m->p0, m->t0, nd, np_);
  wbc_np_mv(l, a->MAH, held, a->td, nd, nh);
  for (int i = 0; i < nd; i++)
  {
    m->t0[i] = (m->t0[i] + a->td[i]) + hA[i];
  }
  wbc_np_mm(l, a->MAP, m->Px, m->Tx, nd, np_, nd);
  for (int i = 0; i < (nd * nd); i++)
  {
    m->Tx[i] = m->Tx[i] + a->MAD[i];
  }
  wbc_np_mm(l, a->MAP, m->Pz, m->Tz, nd, np_, nz);
  wbc_np_mm(l, a->JAT, a->TS, a->tz, nd, k3, nz);
  for (int i = 0; i < (nd * nz); i++)
  {
    m->Tz[i] = m->Tz[i] - a->tz[i];
  }
}

/** machine.stack.chain_qp.affine: the maps of u, carved from *w. */
void wbc_chain_affine(const wbc_step_t *p, wbc_maps_t *m, const double *held, const double *Minv, const double *Mpg, int ng,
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
