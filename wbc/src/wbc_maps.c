/** wbc_maps.c - machine.stack.wrench._maps in C (wbc_step.h): a leg through its sole's damped inverse, the joints no drive
    holds, each swinging sole's asked acceleration - numpy's arithmetic and the step's products and solves (its
    wbc_blas_t's: the robot's own) operation for operation. */
#include "wbc_fixed.h"
#include "wbc_np.h"
#include "wbc_step.h"
#include "wbc_libm_arc.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

/** machine.stack.wbc.turn_error: the world-frame rotation vector taking `have` to `want`, rad - its norm the robot's
    own whatever its caller's step is laid with (`l` read by none), as its twin's. */
void wbc_step_turn_error(const wbc_blas_t *l, const double want[4], const double have[4], double out[3])
{
  const double w0 = have[0];
  const double x0 = have[1];
  const double y0 = have[2];
  const double z0 = have[3];
  const double w1 = want[0];
  const double x1 = want[1];
  const double y1 = want[2];
  const double z1 = want[3];
  double       w = (((w1 * w0) + (x1 * x0)) + (y1 * y0)) + (z1 * z0);
  double       v[3] = {(((-w1 * x0) + (x1 * w0)) - (y1 * z0)) + (z1 * y0),
                       (((-w1 * y0) + (y1 * w0)) - (z1 * x0)) + (x1 * z0),
                       (((-w1 * z0) + (z1 * w0)) - (x1 * y0)) + (y1 * x0)};

  if (w < 0.0)
  {
    w = -w;
    v[0] = -v[0];
    v[1] = -v[1];
    v[2] = -v[2];
  }
  const double s = sqrt(wbc_fx_dot(v, 1, v, 1, 3));

  (void)l;
  for (int i = 0; i < 3; i++)
  {
    out[i] = (s > 1e-12) ? v[i] * ((2.0 * wbc_arctan2(s, w)) / s) : (2.0 * v[i]);
  }
}

void wbc_step_stage1_turn(const double turn0[4], const double turn1[4], double out[4])
{
  const double w0 = turn0[0];
  const double y0 = turn0[2];
  const double w1 = turn1[0];
  const double x1 = turn1[1];
  const double y1 = turn1[2];
  const double z1 = turn1[3];
  const double r01 = sqrt(((w0 * w0) + (y0 * y0)) * ((w1 * w1) + (y1 * y1)));
  const int    ok = (r01 > 1e-12) ? 1 : 0;
  const double den = r01 + ((ok != 0) ? 0.0 : 1.0);
  const double dot = (w0 * w1) + (y0 * y1);
  const double sd = (ok != 0) ? (((y0 * w1) - (w0 * y1)) / den) : 0.0;
  const double sgn = (dot < 0.0) ? -1.0 : 1.0;
  const double cd = ((ok != 0) && (sd != 0.0)) ? (dot / den) : ((ok != 0) ? sgn : 1.0);

  out[0] = (cd * w1) - (sd * y1);
  out[1] = (cd * x1) + (sd * z1);
  out[2] = (cd * y1) + (sd * w1);
  out[3] = (cd * z1) - (sd * x1);
}

/** machine.stack.wrench._inv: A's damped inverse, `damp2` its lambda^2, A (6, 6) F-ordered as numpy lays a[:, idx]. */
static int inv6(const wbc_step_t *p, const double At[36], double damp2, double out[36], double *work)
{
  double K[36];

  wbc_matmul(&p->blas, VIEW(At, 6, 1), VIEW(At, 1, 6), K, 6, 1, 6, 6, 6);
  for (int i = 0; i < 6; i++)
  {
    for (int j = 0; j < 6; j++)
    {
      K[(6 * i) + j] = K[(6 * i) + j] + (damp2 * ((i == j) ? 1.0 : 0.0));
    }
  }
  return wbc_solve(&p->blas, VIEW(K, 6, 1), VIEW(At, 6, 1), 6, 6, out, work);
}

/** machine.stack.wrench._maps's work laid end to end: the rows of the joints no drive holds, what they pull from
    the driven ones and the solver's rest. */
typedef struct
{
  double *mpp;
  double *mpa;
  double *pull;
  double *Ta;
  double *Ea;
  double *PT;
  double *PE;
  double *ta;
  double *pt;
  double *hp;
  double *y;
  double *rest;
} maps_work_t;

static maps_work_t laid(double *work, int np_, int na, int nu0)
{
  maps_work_t w;

  w.mpp = work;
  w.mpa = &w.mpp[np_ * np_];
  w.pull = &w.mpa[np_ * na];
  w.Ta = &w.pull[np_ * na];
  w.Ea = &w.Ta[6 * na];
  w.PT = &w.Ea[na * nu0];
  w.PE = &w.PT[6 * np_];
  w.ta = &w.PE[np_ * nu0];
  w.pt = &w.ta[na];
  w.hp = &w.pt[np_];
  w.y = &w.hp[np_];
  w.rest = &w.y[np_];
  return w;
}

/** Partition active vs passive joints and initialize base map arrays. */
static maps_work_t seed_maps(const wbc_step_t *p, const double *want, double *T, double *E, double *t0,
                             double *a6, double asked[2], int nu, double *work, int *pas, int *actv, int *np_out,
                             int *na_out)
{
  const int n = p->n;
  int       hung[WBC_STEP_N] = {0};
  int       np_ = 0;
  int       na = 0;

  /* the joints no drive holds */
  for (int i = 0; i < p->npass; i++)
  {
    hung[p->passive[i]] = 1;
  }
  /* each joint laid at both lists' ends, the list it joins counting it: no branch */
  for (int i = 0; i < n; i++)
  {
    pas[np_] = i;
    actv[na] = i;
    np_ += hung[i];
    na += 1 - hung[i];
  }
  *np_out = np_;
  *na_out = na;
  (void)want;
  (void)memset(T, 0, (size_t)n * 6U * sizeof(double));
  (void)memset(E, 0, (size_t)n * (size_t)nu * sizeof(double));
  (void)memset(t0, 0, (size_t)n * sizeof(double));
  (void)memset(a6, 0, (size_t)nu * sizeof(double));
  (void)memset(asked, 0, 2U * sizeof(double));
  for (int i = 0; i < 6; i++)
  {
    T[(6 * i) + i] = 1.0;
  }
  for (int i = 0; i < p->nheld; i++)
  {
    t0[p->held[i]] = (-p->held_k) * p->v[p->held[i]];
  }
  for (int i = 0; i < p->nupper; i++)
  {
    E[(p->act[p->upper[i]] * nu) + 12 + i] = 1.0;
  }
  return laid(work, np_, na, p->nu0);
}

/** Fill leg `k` rows for an open chain (neither stance nor swing). */
static void leg_free(const wbc_step_t *p, const double *want, double *E, double *t0, double *a6,
                     double asked[2], int nu, int k, const int cols[6])
{
  /* let go: an open chain, each joint an unknown on the swing's row, its foot a contact (machine.stack.wrench._maps) */
  const int    n = p->n;
  const double loose = (p->let_go[k] != 0) ? 1.0 : 0.0;

  for (int i = 0; i < 6; i++)
  {
    const int    j = p->legs[k][i];
    const double chain = (p->freed[k] * (p->open_kp * (p->posture[j] - p->q[j]) - (p->open_kd * p->v[cols[i]]))
                         / p->M[(cols[i] * n) + cols[i]]) + ((1.0 - p->freed[k]) * want[j]);
    /* hung off a seat (hang, its share): its knee and ankle as gravity swings them, damped at hang_rate */
    const double passive = ((-p->h[cols[i]]) / p->M[(cols[i] * n) + cols[i]]) - (p->hang_rate * p->v[cols[i]]);
    const double opened = chain + (p->hang[k] * ((i >= 3) ? 1.0 : 0.0)) * (passive - chain);

    t0[cols[i]] = want[j] * (1.0 - loose);
    E[(cols[i] * nu) + (6 * k) + i] = loose;
    a6[(6 * k) + i] = loose * opened;
  }
  asked[k] = loose;
}

/** Fill leg `k` rows for a swing sole using `inv`, `neg`, and `twist`. */
static void leg_swing(const wbc_step_t *p, const double *twist, const double *inv, const double *neg,
                      const int cols[6], double *E, double *t0, double *a6, double asked[2], int nu, int k)
{
  const wbc_blas_t *l = &p->blas;
  double            te[3];
  double            t6[6];

  wbc_step_turn_error(l, p->swing_quat[k], p->quat[k], te);
  for (int i = 0; i < 3; i++)
  {
    a6[(6 * k) + i] = (p->turn_kd[0] * te[i]) - (p->turn_kd[1] * twist[i]);
    a6[(6 * k) + 3 + i] = (p->swing_acc[k][i] + (p->swing_kd[0] * (p->swing_at[k][i] - p->sole[k][i])))
                        + (p->swing_kd[1] * (p->swing_speed[k][i] - twist[3 + i]));
  }
  asked[k] = 1.0;
  wbc_matmul(l, VIEW(neg, 6, 1), VIEW(p->dJv[k], 1, 0), t6, 1, 0, 6, 6, 1);
  for (int i = 0; i < 6; i++)
  {
    t0[cols[i]] = t6[i];
    for (int j = 0; j < 6; j++)
    {
      E[(cols[i] * nu) + (6 * k) + j] = inv[(6 * i) + j];
    }
  }
}

/** Fill leg `k` rows for a stance sole from `inv` and `twist`. */
static void leg_stance(const wbc_step_t *p, const double *twist, const double *inv, const int cols[6],
                       double *t0, int k)
{
  double b6[6];
  double t6[6];

  for (int i = 0; i < 6; i++)
  {
    b6[i] = (p->settle[k][i] - p->dJv[k][i]) - (p->contact_k * twist[i]);
  }
  wbc_matmul(&p->blas, VIEW(inv, 6, 1), VIEW(b6, 1, 0), t6, 1, 0, 6, 6, 1);
  for (int i = 0; i < 6; i++)
  {
    t0[cols[i]] = t6[i];
  }
}

/** A leg's columns `cols` of T by its sole's inverse `inv`: what its joints answer the pelvis's six by; `neg` its negative. */
static void leg_columns(const wbc_step_t *p, const double *J6, const double inv[36], const int cols[6], double neg[36],
                        double *T)
{
  double TT[36];

  for (int i = 0; i < 36; i++)
  {
    neg[i] = -inv[i];
  }
  wbc_matmul(&p->blas, VIEW(neg, 6, 1), VIEW(J6, p->n, 1), TT, 6, 1, 6, 6, 6);
  for (int i = 0; i < 6; i++)
  {
    (void)memcpy(&T[6 * cols[i]], &TT[6 * i], 6U * sizeof(double));
  }
}

/** Populate map blocks for leg `k` in stance, swing, or open-chain mode. */
static int leg_map(const wbc_step_t *p, double stance_damp2, const double *want, double *T, double *E, double *t0,
                   double *a6, double asked[2], int nu, double *rest, int k)
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n;
  const double     *J6 = p->J6[k];
  int               cols[6];
  double            twist[6];
  double            A[36];
  double            inv[36];
  double            neg[36];
  int               failed = 0;

  for (int i = 0; i < 6; i++)
  {
    cols[i] = p->act[p->legs[k][i]];
  }
  wbc_matmul(l, VIEW(J6, n, 1), VIEW(p->v, 1, 0), twist, 1, 0, 6, n, 1);
  /* told by its sole, on the floor or swung: then through the sole's inverse, where there is one */
  const bool told = (p->stance[k] != 0) || (p->swing[k] != 0);

  if (told)
  {
    const double damp2 = (p->stance[k] != 0) ? stance_damp2 : p->damp2;

    for (int i = 0; i < 6; i++)
    {
      for (int j = 0; j < 6; j++)
      {
        A[(6 * j) + i] = J6[(i * n) + cols[j]];
      }
    }
    failed = inv6(p, A, damp2, inv, rest);
  }
  const bool inverted = told && (failed == 0);

  if (inverted)
  {
    leg_columns(p, J6, inv, cols, neg, T);
  }
  if (!told)
  {
    leg_free(p, want, E, t0, a6, asked, nu, k, cols);
  }
  else if (!inverted)
  {
    /* no inverse: the pass fails */
  }
  else if (p->stance[k] != 0)
  {
    leg_stance(p, twist, inv, cols, t0, k);
  }
  else
  {
    leg_swing(p, twist, inv, neg, cols, E, t0, a6, asked, nu, k);
  }
  return failed;
}

/** Couple passive joints into `T`, `E`, and `t0` via their rows of the robot's dynamics. */
static int coupled_passive(const wbc_step_t *p, const maps_work_t *wk, const int *pas, const int *actv, int np_,
                           int na, int nu, double *T, double *E, double *t0)
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n;
  const int         nu0 = p->nu0;
  int               failed;

  /* the joints no drive holds, by their own rows of the robot's dynamics under all the rest */
  for (int a = 0; a < np_; a++)
  {
    for (int b = 0; b < np_; b++)
    {
      wk->mpp[(a * np_) + b] = p->M[(pas[a] * n) + pas[b]];
    }
    for (int b = 0; b < na; b++)
    {
      wk->mpa[(a * na) + b] = p->M[(pas[a] * n) + actv[b]];
    }
    wk->hp[a] = p->h[pas[a]];
  }
  failed = wbc_solve(l, VIEW(wk->mpp, np_, 1), VIEW(wk->mpa, na, 1), np_, na, wk->pull, wk->rest);
  if (failed == 0)
  {
    for (int i = 0; i < (np_ * na); i++)
    {
      wk->pull[i] = -wk->pull[i];
    }
    for (int b = 0; b < na; b++)
    {
      (void)memcpy(&wk->Ta[6 * b], &T[6 * actv[b]], 6U * sizeof(double));
      (void)memcpy(&wk->Ea[nu0 * b], &E[nu * actv[b]], (size_t)nu0 * sizeof(double));
      wk->ta[b] = t0[actv[b]];
    }
    wbc_matmul(l, VIEW(wk->pull, na, 1), VIEW(wk->Ta, 6, 1), wk->PT, 6, 1, np_, na, 6);
    wbc_matmul(l, VIEW(wk->pull, na, 1), VIEW(wk->Ea, nu0, 1), wk->PE, nu0, 1, np_, na, nu0);
    wbc_matmul(l, VIEW(wk->pull, na, 1), VIEW(wk->ta, 1, 0), wk->pt, 1, 0, np_, na, 1);
    failed = wbc_solve(l, VIEW(wk->mpp, np_, 1), VIEW(wk->hp, 1, 0), np_, 1, wk->y, wk->rest);
  }
  if (failed == 0)
  {
    for (int a = 0; a < np_; a++)
    {
      (void)memcpy(&T[6 * pas[a]], &wk->PT[6 * a], 6U * sizeof(double));
      (void)memcpy(&E[nu * pas[a]], &wk->PE[nu0 * a], (size_t)nu0 * sizeof(double));
      t0[pas[a]] = wk->pt[a] - wk->y[a];
    }
  }
  return failed;
}

/** machine.stack.wrench._maps with explicit standing-leg `stance_damp2`. */
int wbc_step_maps_damped(const wbc_step_t *p, double stance_damp2, const double *want, double *T, double *E,
                         double *t0, double *a6, double asked[2], int nu, double *work)
{
  int               pas[WBC_STEP_N];
  int               actv[WBC_STEP_N];
  int               np_ = 0;
  int               na = 0;
  const maps_work_t wk = seed_maps(p, want, T, E, t0, a6, asked, nu, work, pas, actv, &np_, &na);
  int               failed = 0;

  for (int k = 0; (k < 2) && (failed == 0); k++)
  {
    failed = leg_map(p, stance_damp2, want, T, E, t0, a6, asked, nu, wk.rest, k);
  }
  if (failed == 0)
  {
    failed = coupled_passive(p, &wk, pas, actv, np_, na, nu, T, E, t0);
  }
  return failed;
}

/** machine.stack.wrench._maps: qdd = T base + E u + t0 (E n by nu); each swinging sole's asked a6 and whether asked. */
int wbc_step_maps(const wbc_step_t *p, const double *want, double *T, double *E, double *t0, double *a6,
                  double asked[2], int nu, double *work)
{
  return wbc_step_maps_damped(p, p->damp2, want, T, E, t0, a6, asked, nu, work);
}
