/** wbc_brace.c - the robot's surety's brace on the solve (wbc_imp.h): machine.law.motion.scaled and braced on its
    law's arrays - the cervical and shoulder dofs' inertia scaled off the solve, the tuck's torques
    and the cervical blend laid over its answer, the robot's drives' inertia and its legs'
    stiffness - numpy's arithmetic operation for operation (wbc_np.h), its matmuls numpy's own BLAS
    on the gathered submatrices in numpy's memory order (wbc_blas.h). Portable C11, the host's
    alone. */
#include "wbc_imp.h"
#include "wbc_np.h"

#include <string.h>

/** Numerical floor inside the smooth rational neck-drift limiter (rad^2/s^4). */
#define WBC_NECK_EPS 1e-18

void wbc_brace_scaled(const wbc_brace_t *b, const double *restrict M, const double *restrict w_up, double *restrict Ms)
{
  const int n = b->n;
  const int nn = n * n;

  (void)memcpy(Ms, M, (size_t)nn * sizeof(double));
  for (int j = 0; j < b->ncv; j++)
  {
    const int    d = b->acv[j];
    const double keep = 1.0 - w_up[j];

    for (int i = 0; i < 6; i++)
    {
      Ms[(i * n) + d] *= keep;
      Ms[(d * n) + i] *= keep;
    }
  }
}

/** numpy's `M[rows, :][:, rows]` and `M[rows, :6]`: the first a (k, k) copy F-ordered as numpy's
    advanced index on the last axis leaves it, the second a (k, 6) copy C-ordered. */
static void gathered(const double *M, int n, const int *rows, int k, double *sq, double *six)
{
  for (int i = 0; i < k; i++)
  {
    const double *row = &M[rows[i] * n];

    for (int j = 0; j < k; j++)
    {
      sq[i + (k * j)] = row[rows[j]];
    }
    for (int j = 0; j < 6; j++)
    {
      six[(i * 6) + j] = row[j];
    }
  }
}

/** numpy's `sq @ x + six @ y6 + h[rows]`, sq F-ordered (k, k), six (k, 6), into `got`. */
static void torques(const wbc_blas_t *l, const double *sq, const double *six, int k, const double *x,
                    const double *y6, const double *h, const int *rows, double *got, double *work)
{
  const wbc_view_t a = {sq, 1, k};
  const wbc_view_t xv = {x, 1, 0};
  const wbc_view_t c = {six, 6, 1};
  const wbc_view_t yv = {y6, 1, 0};
  double          *one = work;
  double          *two = &work[k];

  wbc_matmul(l, a, xv, one, 1, 0, k, k, 1);
  wbc_matmul(l, c, yv, two, 1, 0, k, 6, 1);
  for (int i = 0; i < k; i++)
  {
    got[i] = (one[i] + two[i]) + h[rows[i]];
  }
}

/** Each leg's stiffness by its stance. */
static void stiffened(const wbc_brace_t *b, const double *stance, double *leg_kp)
{
  int at = 0;

  for (int leg = 0; leg < b->nleg; leg++)
  {
    const double k = 1.0 + (b->standing_kp - 1.0) * stance[leg];

    for (int j = 0; j < b->leg_len[leg]; j++)
    {
      leg_kp[at] = b->free_kp[b->leg_joints[at]] * k;
      at++;
    }
  }
}

typedef struct
{
  double *q_brace;
  double *qdd_br;
  double *tau_br;
  double *sq;
  double *six;
  double *scratch;
  double *qdd_cv;
  double *tau_cv;
  double *sq4;
  double *six4;
  double *scratch4;
  double *qacc_s;
} brace_ws_t;

static void brace_carve(const wbc_brace_t *b, brace_ws_t *ws)
{
  const int nd = b->nd;
  const int ncv = b->ncv;

  ws->q_brace = b->work;
  ws->qdd_br = &ws->q_brace[nd];
  ws->tau_br = &ws->qdd_br[nd];
  ws->sq = &ws->tau_br[nd];
  ws->six = &ws->sq[nd * nd];
  ws->scratch = &ws->six[nd * 6];
  ws->qdd_cv = &ws->scratch[2 * nd];
  ws->tau_cv = &ws->qdd_cv[ncv];
  ws->sq4 = &ws->tau_cv[ncv];
  ws->six4 = &ws->sq4[ncv * ncv];
  ws->scratch4 = &ws->six4[ncv * 6];
  ws->qacc_s = &ws->scratch4[2 * ncv];
}

static void blend_tuck(const wbc_brace_t *b, const double *restrict M, const double *restrict q,
                       const double *restrict v, const double *restrict h, double *restrict qacc,
                       double *restrict tau, double sw, double bw, double d_ax, double d_lat,
                       const brace_ws_t *ws)
{
  const int        nd = b->nd;
  const double     lean[3] = {1.0, d_ax, d_lat};
  const wbc_view_t lv = {lean, 0, 1};
  const wbc_view_t bv = {b->brace, nd, 1};

  wbc_matmul(&b->blas, lv, bv, ws->q_brace, 0, 1, 1, 3, nd);
  for (int i = 0; i < nd; i++)
  {
    ws->qdd_br[i] = npclip((b->tuck_kp_x * b->kd0) * (ws->q_brace[i] - q[i]) - (b->tuck_kd_x * b->kd1) * v[b->act[i]],
                           -b->tuck_qdd, b->tuck_qdd);
  }
  gathered(M, b->n, b->act, nd, ws->sq, ws->six);
  torques(&b->blas, ws->sq, ws->six, nd, ws->qdd_br, qacc, h, b->act, ws->tau_br, ws->scratch);
  for (int i = 0; i < nd; i++)
  {
    ws->tau_br[i] = npclip(ws->tau_br[i], -b->clamp[i], b->clamp[i]);
    qacc[b->act[i]] = (sw * qacc[b->act[i]]) + (bw * ws->qdd_br[i]);
    tau[i] = (sw * tau[i]) + (bw * ws->tau_br[i]);
  }
}

static void blend_cervical(const wbc_brace_t *b, const double *restrict M, const double *restrict Ms,
                           const double *restrict q, const double *restrict v, const double *restrict h,
                           const double *restrict posture, double *restrict qacc, double *restrict tau,
                           unsigned char *restrict over, double sw, double w_hop,
                           const double *restrict w_up, double tau_s0, const brace_ws_t *ws)
{
  const int n = b->n;
  const int ncv = b->ncv;

  for (int j = 0; (j < ncv) && (j < 16); j++)
  {
    const int    is_hop = (j >= 2) ? 1 : 0;
    const double kp = (is_hop ? (1.0 + (b->cv_hop_kp_x * w_hop)) : b->cv_kp_x) * b->kd0;
    const double kd = (is_hop ? (1.0 + (b->cv_hop_kd_x * w_hop)) : b->cv_kd_x) * b->kd1;

    ws->qdd_cv[j] = npclip(kp * (posture[b->cv[j]] - q[b->cv[j]]) - (kd * v[b->acv[j]]), -b->cv_qdd, b->cv_qdd);
  }
  gathered(Ms, n, b->acv, ncv, ws->sq4, ws->six4);
  torques(&b->blas, ws->sq4, ws->six4, ncv, ws->qdd_cv, qacc, h, b->acv, ws->tau_cv, ws->scratch4);
  {
    const double lim = b->neck_drift * (1.0 - w_up[0]);
    const double e_neck = qacc[b->acv[0]] - ws->qdd_cv[0];
    const double q_neck = ws->qdd_cv[0] + (e_neck * lim) / sqrt(((lim * lim) + (e_neck * e_neck)) + WBC_NECK_EPS);

    qacc[b->acv[0]] += sw * (q_neck - qacc[b->acv[0]]);
  }
  for (int j = 1; j < ncv; j++)
  {
    qacc[b->acv[j]] += w_up[j] * (ws->qdd_cv[j] - qacc[b->acv[j]]);
  }
  ws->tau_cv[0] = npclip((tau_s0 + wbc_dot(&b->blas, &M[b->acv[0] * n], 1, qacc, 1, n))
                         - wbc_dot(&b->blas, &Ms[b->acv[0] * n], 1, ws->qacc_s, 1, n),
                         -b->clamp[b->cv[0]], b->clamp[b->cv[0]]);
  tau[b->cv[0]] += sw * (ws->tau_cv[0] - tau[b->cv[0]]);
  over[b->cv[0]] = ((over[b->cv[0]] != 0U) && (sw < 0.5)) ? 1U : 0U;
  for (int j = 1; j < ncv; j++)
  {
    tau[b->cv[j]] += w_up[j] * (ws->tau_cv[j] - tau[b->cv[j]]);
    over[b->cv[j]] = ((over[b->cv[j]] != 0U) && (w_up[j] < 0.5)) ? 1U : 0U;
  }
}

void wbc_brace_blend(const wbc_brace_t *b, const double *restrict M, const double *restrict Ms,
                     const double *restrict q, const double *restrict v, const double *restrict h,
                     const double *restrict posture, double *restrict qacc, double *restrict tau,
                     unsigned char *restrict over, double sw, double bw, double d_ax, double d_lat, double w_hop,
                     const double *restrict w_up, const double *restrict stance, double *restrict jeff,
                     double *restrict leg_kp)
{
  const double tau_s0 = (b->ncv > 0) ? tau[b->cv[0]] : 0.0;
  brace_ws_t   ws;

  brace_carve(b, &ws);
  (void)memcpy(ws.qacc_s, qacc, (size_t)b->n * sizeof(double));
  /* the tuck's posture by the robot's surety's direction, its torques through the robot's inertia */
  blend_tuck(b, M, q, v, h, qacc, tau, sw, bw, d_ax, d_lat, &ws);
  /* the cervical and shoulder dofs held to their posture as far as w_up */
  blend_cervical(b, M, Ms, q, v, h, posture, qacc, tau, over, sw, w_hop, w_up, tau_s0, &ws);
  for (int i = 0; i < b->nd; i++)
  {
    jeff[i] = M[(b->act[i] * b->n) + b->act[i]];
  }
  stiffened(b, stance, leg_kp);
}
