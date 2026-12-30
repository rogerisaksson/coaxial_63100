/** wbc_step_rows.c - upright step dynamics and task rows (wbc_step.h). Portable C11. */
#include "wbc_np.h"
#include "wbc_step.h"

#include <stddef.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

/** One row block laid: `rows` of R (at its strides) weighed, its c, its c0 or none. */
static int lay(double *restrict R0, double *restrict rhs, double *restrict rhs0, int at, int nu, wbc_view_t R,
               int rows, const double *restrict c, double weight, const double *restrict c0)
{
  const double *restrict r_at = R.at;

  for (int i = 0; i < rows; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      R0[((at + i) * nu) + j] = weight * r_at[(i * R.s0) + (j * R.s1)];
    }
    rhs[at + i] = weight * c[i];
    rhs0[at + i] = (c0 != NULL) ? (weight * c0[i]) : 0.0;
  }
  return at + rows;
}

/** Each hand asked: the fist's three rows pulled to the point, laid as a turn's are. */
static int lay_hands(const wbc_step_t *p, int n, int nu, const double *full, const double *full0, double *R0,
                     double *rhs, double *rhs0, double *row, int at)
{
  const wbc_blas_t *l = &p->blas;
  int               out = at;

  for (int t = 0; t < p->nhands; t++)
  {
    const int side = p->hside[t];
    double    left[3];
    double    c[3];

    wbc_matmul(l, VIEW(p->hJ[side], n, 1), VIEW(full0, 1, 0), left, 1, 0, 3, n, 1);
    wbc_matmul(l, VIEW(p->hJ[side], n, 1), VIEW(full, nu, 1), row, nu, 1, 3, n, nu);
    for (int i = 0; i < 3; i++)
    {
      left[i] = (-p->hdJv[side][i]) - left[i];
      c[i] = (((p->hand_kd[0] * (p->hat[t][i] - p->hp[side][i])) + (p->hand_kd[1] * (p->hspeed[t][i] - p->hv[side][i])))
              + p->hacc[t][i])
             + left[i];
    }
    out = lay(R0, rhs, rhs0, out, nu, VIEW(row, nu, 1), 3, c, p->w_hand, left);
  }
  return out;
}

/** The centre of mass's and angular momentum's rows of the soles' wrenches and contacts' forces; each one's felt push. */
static void centred(const wbc_step_t *p, int nu, const double stance[2], double *sumf, double *about, double *felt)
{
  const int nu0 = p->nu0;
  const int six = 6 * nu;

  (void)memset(sumf, 0, (size_t)six * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    const double rr[3] = {p->sole[k][0] - p->com[0], p->sole[k][1] - p->com[1], p->sole[k][2] - p->com[2]};
    const double skew[9] = {0.0, -rr[2], rr[1], rr[2], 0.0, -rr[0], -rr[1], rr[0], 0.0};
    const double sk = stance[k];

    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        sumf[(i * nu) + (6 * k) + 3 + j] = sk * ((i == j) ? 1.0 : 0.0);
        about[(i * nu) + (6 * k) + j] = sk * ((i == j) ? 1.0 : 0.0);
        about[(i * nu) + (6 * k) + 3 + j] = sk * skew[(3 * i) + j];
      }
    }
  }
  for (int q = 0; q < p->nc; q++)
  {
    const double rr[3] = {p->cp[q][0] - p->com[0], p->cp[q][1] - p->com[1], p->cp[q][2] - p->com[2]};
    const double skew[9] = {0.0, -rr[2], rr[1], rr[2], 0.0, -rr[0], -rr[1], rr[0], 0.0};

    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        sumf[(i * nu) + nu0 + (3 * q) + j] = (i == j) ? 1.0 : 0.0;
        about[(i * nu) + nu0 + (3 * q) + j] = skew[(3 * i) + j];
      }
    }
    felt[q] = p->cf[q][1];
  }
}

/** Each unknown's part of the weight, its spare's weight, its asked moment; the spares' rows from `at`: the rows past. */
static int spared(const wbc_step_t *p, int nu, const double stance[2], double *part, double *spare, double *moment,
                  double *R0, double *rhs, double *rhs0, int at)
{
  const int    nu0 = p->nu0;
  const double inv_mg = 1.0 / (p->mass * p->g);
  const double inv_mgr = 1.0 / ((p->mass * p->g) * p->room[0]);

  for (int j = 0; j < nu; j++)
  {
    const double each = (j < 12) ? stance[j / 6] : 0.0;
    const double sel = (j < 12) ? each : ((j < nu0) ? 0.0 : 1.0);

    part[j] = (j < 12) ? (((j % 6) < 3) ? inv_mgr : inv_mg) : ((j < nu0) ? 0.0 : inv_mg);
    spare[j] = ((p->w_part * sel) * part[j]) + (p->w_air * ((j < 12) ? (1.0 - each) : 0.0));
    moment[j] = (j < nu0) ? p->moment[j] : 0.0;
  }
  for (int i = 0; i < nu; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      R0[((at + i) * nu) + j] = 1.0 * ((i == j) ? spare[i] : 0.0);
    }
    rhs[at + i] = 0.0;
    rhs0[at + i] = 0.0;
  }
  return at + nu;
}

/** Floating-base dynamics inverse: Gm, MT, and inverse Ai. */
static int step_base_inv(const wbc_step_t *p, double stance_damp2, const wbc_step_ws_t *ws,
                         const double stance[2], const double *want, double *asked, double Ai[36])
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n;
  const int         nu0 = p->nu0;
  const int         nc = p->nc;
  const int         nu = nu0 + (3 * nc);
  const int         six = 6 * nu;
  double            MT[36];
  int               bad = (nc > WBC_STEP_C) ? 1 : wbc_step_maps_damped(p, stance_damp2, want, ws->T, ws->E, ws->t0,
                                                                       ws->a6, asked, nu, ws->rest);

  if (bad == 0)
  {
    (void)memset(ws->Gm, 0, (size_t)six * sizeof(double));
    for (int i = 0; i < 6; i++)
    {
      for (int j = 0; j < 6; j++)
      {
        ws->Gm[(i * nu) + j] = p->J6[0][(j * n) + i] * stance[0];
        ws->Gm[(i * nu) + 6 + j] = p->J6[1][(j * n) + i] * stance[1];
      }
      for (int q = 0; q < nc; q++)
      {
        for (int j = 0; j < 3; j++)
        {
          ws->Gm[(i * nu) + nu0 + (3 * q) + j] = p->cJ[q][(j * n) + i];
        }
      }
    }
    wbc_matmul(l, VIEW(p->M, n, 1), VIEW(ws->T, 6, 1), MT, 6, 1, 6, n, 6);
    for (int i = 0; i < 6; i++)
    {
      for (int j = 0; j < 6; j++)
      {
        MT[(6 * i) + j] = MT[(6 * i) + j] + (1e-9 * ((i == j) ? 1.0 : 0.0));
      }
    }
    bad = wbc_inv(l, VIEW(MT, 6, 1), 6, Ai, ws->rest);
  }
  return bad;
}

/** Full acceleration map `qdd = full u + full0` from floating-base inverse `Ai`. */
static void step_full_dyn(const wbc_step_t *p, const wbc_step_ws_t *ws, const double Ai[36])
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n;
  const int         nu = p->nu0 + (3 * p->nc);
  const int         six = 6 * nu;
  double            nAi[36];
  double            mt[6];
  double            p0[6];

  wbc_matmul(l, VIEW(p->M, n, 1), VIEW(ws->E, nu, 1), ws->ME, nu, 1, 6, n, nu);
  for (int i = 0; i < six; i++)
  {
    ws->ME[i] = ws->Gm[i] - ws->ME[i];
  }
  wbc_matmul(l, VIEW(Ai, 6, 1), VIEW(ws->ME, nu, 1), ws->P, nu, 1, 6, 6, nu);
  wbc_matmul(l, VIEW(p->M, n, 1), VIEW(ws->t0, 1, 0), mt, 1, 0, 6, n, 1);
  for (int i = 0; i < 6; i++)
  {
    mt[i] = mt[i] + p->h[i];
  }
  for (int i = 0; i < 36; i++)
  {
    nAi[i] = -Ai[i];
  }
  wbc_matmul(l, VIEW(nAi, 6, 1), VIEW(mt, 1, 0), p0, 1, 0, 6, 6, 1);
  wbc_matmul(l, VIEW(ws->T, 6, 1), VIEW(ws->P, nu, 1), ws->full, nu, 1, n, 6, nu);
  for (int i = 0; i < (n * nu); i++)
  {
    ws->full[i] = ws->full[i] + ws->E[i];
  }
  wbc_matmul(l, VIEW(ws->T, 6, 1), VIEW(p0, 1, 0), ws->full0, 1, 0, n, 6, 1);
  for (int i = 0; i < n; i++)
  {
    ws->full0[i] = ws->full0[i] + ws->t0[i];
  }
}

/** Lay CoM, height, and turn rows (groups 0..2); returns updated `at`. */
static int lay_com_turns(const wbc_step_t *p, const wbc_step_ws_t *ws, double grounded, int nu,
                         int mark[WBC_STEP_GROUPS + 1])
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n;
  const double      turned = (p->nturns > 0) ? 1.0 : 0.0;
  double            c[3];
  double            c0[3];
  int               at = 0;

  for (int j = 0; j < (3 * nu); j++)
  {
    ws->row[j] = ws->sumf[j] / p->mass;
  }
  c[0] = p->com_acc[0];
  c[1] = p->com_acc[2];
  mark[WBC_ROWS_COM] = at;
  at = lay(ws->R0, ws->rhs, ws->rhs0, at, nu, VIEW(ws->row, 2 * nu, 1), 2, c,
           (p->w_com + ((p->w_turn - p->w_com) * p->sat)) * grounded, NULL);
  c[0] = p->com_acc[1] + p->g;
  c0[0] = p->g;
  mark[WBC_ROWS_HEIGHT] = at;
  at = lay(ws->R0, ws->rhs, ws->rhs0, at, nu, VIEW(&ws->row[nu], nu, 1), 1, c, p->w_height * grounded, c0);
  mark[WBC_ROWS_TURNS] = at;
  for (int t = 0; t < p->nturns; t++)
  {
    const double sp = (t != 0) ? ((1.0 - p->sat) * grounded) : 0.0;
    double       left[3];
    double       te[3];
    double       te_ref[3];
    double       tref[4];

    wbc_matmul(l, VIEW(p->Jr[t], n, 1), VIEW(ws->full0, 1, 0), left, 1, 0, 3, n, 1);
    wbc_matmul(l, VIEW(p->Jr[t], n, 1), VIEW(ws->full, nu, 1), ws->row, nu, 1, 3, n, nu);
    wbc_step_turn_error(l, p->turn[t], p->tquat[t], te);
    if (t != 0)
    {
      wbc_step_stage1_turn(p->tquat[t], p->turn[t], tref);
      wbc_step_turn_error(l, tref, p->tquat[t], te_ref);
      for (int i = 0; i < 3; i++)
      {
        te[i] = ((1.0 - sp) * te[i]) + (sp * te_ref[i]);
      }
    }
    for (int i = 0; i < 3; i++)
    {
      const double wd = (i == 1) ? ((1.0 - sp) * p->tw[t][i]) : p->tw[t][i];

      left[i] = (-p->dJr[t][i]) - left[i];
      c[i] = ((p->turn_kd[0] * te[i]) - (p->turn_kd[1] * wd)) + left[i];
    }
    at = lay(ws->R0, ws->rhs, ws->rhs0, at, nu, VIEW(ws->row, nu, 1), 3, c, p->w_turn * turned, left);
  }
  return at;
}

/** Lay upper-body posture and swing/rest rows (groups 3..4); an arm whose fist is pulled to a point (`hside`)
    keeps the posture's damping, not its spring (machine.stack.wrench._reaching). */
static int lay_upper_swing(const wbc_step_t *p, const wbc_step_ws_t *ws, int nu, const double *asked,
                           const double borne[3], int mark[WBC_STEP_GROUPS + 1], int at)
{
  double reaching[2] = {0.0, 0.0};
  int    cur = at;

  for (int t = 0; t < p->nhands; t++)
  {
    reaching[p->hside[t]] = 1.0;
  }
  mark[WBC_ROWS_POSTURE] = cur;
  for (int i = 0; i < p->nupper; i++)
  {
    const int    u = p->upper[i];
    const double held = (p->sides[i] < 0) ? 0.0 : borne[p->sides[i]];
    const double reach = (p->sides[i] < 0) ? 0.0 : reaching[p->sides[i]];
    const double wp = p->w_posture * (1.0 + ((p->hold - 1.0) * ((p->arms[i] * (1.0 - held)) * (1.0 - reach))));
    const double w = wp + ((p->w_still - wp) * p->stilled[i]);
    const double c = ((p->posture_kd[0] * (p->posture[u] - p->q[u])) * (1.0 - (p->arms[i] * reach))) -
                     (p->posture_kd[1] * p->v[p->act[u]]);

    for (int j = 0; j < nu; j++)
    {
      ws->R0[((cur + i) * nu) + j] = w * ((j == (12 + i)) ? 1.0 : 0.0);
    }
    ws->rhs[cur + i] = w * c;
    ws->rhs0[cur + i] = 0.0;
  }
  cur += p->nupper;
  for (int i = 0; i < nu; i++)
  {
    ws->swung[i] = (i < 12) ? asked[i / 6] : 0.0;
  }
  mark[WBC_ROWS_SWING] = cur;
  for (int i = 0; i < nu; i++)
  {
    const double resting = (i < 12) ? (p->rests[i / 6] * (1.0 - ((p->let_go[i / 6] != 0) ? 1.0 : 0.0))) : 0.0;
    const double w = p->w_swing + ((p->w_still - p->w_swing) * resting);

    for (int j = 0; j < nu; j++)
    {
      ws->R0[((cur + i) * nu) + j] = w * ((i == j) ? ws->swung[i] : 0.0);
    }
    ws->rhs[cur + i] = w * ((i < p->nu0) ? ws->a6[i] : 0.0);
    ws->rhs0[cur + i] = 0.0;
  }
  return cur + nu;
}

/** Lay knee and fold rows (groups 5..6): the standing knees damped toward `knee_rate`, their told rate with
    their told acceleration fed through the damper. */
static int lay_knees_fold(const wbc_step_t *p, const wbc_step_ws_t *ws, const double stance[2], double grounded,
                          int nu, const double *want, int mark[WBC_STEP_GROUPS + 1], int at)
{
  const int    knee[2] = {p->act[p->knees[0]], p->act[p->knees[1]]};
  const double f0k[2] = {ws->full0[knee[0]], ws->full0[knee[1]]};
  const double wk[2] = {want[p->knees[0]] + (p->posture_kd[1] * p->knee_rate[0]),
                        want[p->knees[1]] + (p->posture_kd[1] * p->knee_rate[1])};
  double       c[1];
  double       c0[1];
  double       left;
  double      *fk = &ws->row[nu];
  int          cur = at;

  left = -wbc_dot(&p->blas, stance, 1, f0k, 1, 2);
  (void)memcpy(fk, &ws->full[knee[0] * nu], (size_t)nu * sizeof(double));
  (void)memcpy(&fk[nu], &ws->full[knee[1] * nu], (size_t)nu * sizeof(double));
  wbc_matmul(&p->blas, VIEW(stance, 0, 1), VIEW(fk, nu, 1), ws->row, 0, 1, 1, 2, nu);
  c[0] = wbc_dot(&p->blas, stance, 1, wk, 1, 2) + left;
  c0[0] = left;
  mark[WBC_ROWS_KNEE] = cur;
  cur = lay(ws->R0, ws->rhs, ws->rhs0, cur, nu, VIEW(ws->row, nu, 1), 1, c, p->w_knee * grounded, c0);
  mark[WBC_ROWS_FOLD] = cur;
  for (int k = 0; k < 2; k++)
  {
    const int j = knee[k];

    if (p->fold[k] == 0)
    {
      continue;
    }
    c[0] = ((p->fold_acc[k] + (p->swing_kd[0] * (p->fold_knee[k] - p->q[p->knees[k]])))
            + (p->swing_kd[1] * (p->fold_rate[k] - p->v[j]))) - ws->full0[j];
    c0[0] = -ws->full0[j];
    cur = lay(ws->R0, ws->rhs, ws->rhs0, cur, nu, VIEW(&ws->full[j * nu], nu, 1), 1, c, p->w_fold, c0);
  }
  return cur;
}

/** Lay stop buffers, angular momentum, spares, hands (groups 7..10), and build normal matrix H0. */
static int lay_tail_hessian(const wbc_step_t *p, const wbc_step_ws_t *ws, const double stance[2], double grounded,
                            int nu, int mark[WBC_STEP_GROUPS + 1], int at)
{
  double c[3];
  double c0[1];
  int    cur = at;

  mark[WBC_ROWS_STOP] = cur;
  for (int b = 0; b < p->nbuffers; b++)
  {
    const int    j = p->act[p->buffer_at[b]];
    const double depth = (p->buffer_side[b] * (p->buffer_stop[b] - p->q[p->buffer_at[b]])) + p->buffer[0];
    const double speed = pymax((-p->buffer_side[b]) * p->v[j], 0.0);
    const double raw_w = (depth + (p->buffer[3] * speed)) / p->buffer[0];
    const double w = p->w_stop * pymin(pymax(raw_w, 0.0), 1.0);

    c[0] = (((p->buffer[1] * p->buffer_side[b]) * pymax(depth, 0.0)) - (p->buffer[2] * p->v[j])) - ws->full0[j];
    c0[0] = -ws->full0[j];
    cur = lay(ws->R0, ws->rhs, ws->rhs0, cur, nu, VIEW(&ws->full[j * nu], nu, 1), 1, c, w, c0);
  }
  for (int i = 0; i < 3; i++)
  {
    c[i] = (p->kdot_given != 0) ? p->kdot[i] : ((-p->momentum_k) * p->k[i]);
  }
  mark[WBC_ROWS_MOMENTUM] = cur;
  cur = lay(ws->R0, ws->rhs, ws->rhs0, cur, nu, VIEW(ws->about, nu, 1), 3, c, p->w_moment * grounded, NULL);
  mark[WBC_ROWS_SPARE] = cur;
  cur = spared(p, nu, stance, ws->part, ws->spare, ws->moment, ws->R0, ws->rhs, ws->rhs0, cur);
  mark[WBC_ROWS_HANDS] = cur;
  cur = lay_hands(p, p->n, nu, ws->full, ws->full0, ws->R0, ws->rhs, ws->rhs0, ws->row, cur);
  mark[WBC_STEP_GROUPS] = cur;
  wbc_matmul(&p->blas, VIEW(ws->R0, 1, nu), VIEW(ws->R0, nu, 1), ws->H0, nu, 1, nu, cur, nu);
  for (int i = 0; i < nu; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      ws->H0[(i * nu) + j] = ws->H0[(i * nu) + j] + (1e-12 * ((i == j) ? 1.0 : 0.0));
    }
  }
  return cur;
}

int wbc_step_null_full(const wbc_step_t *p, const wbc_step_ws_t *ws, const double stance[2], const double *want)
{
  double Ai[36];
  double asked[2];
  int    bad = step_base_inv(p, WBC_STEP_STANCE_DAMP * WBC_STEP_STANCE_DAMP, ws, stance, want, asked, Ai);

  if (bad == 0)
  {
    step_full_dyn(p, ws, Ai);
  }
  return bad;
}

int wbc_step_rows(const wbc_step_t *p, const wbc_step_ws_t *ws, const double stance[2], double grounded,
                  const double *want, double *asked, double *felt, double *slips, double *caps, double *borne,
                  int mark[WBC_STEP_GROUPS + 1])
{
  const int nu = p->nu0 + (3 * p->nc);
  double    Ai[36];
  double    along[WBC_STEP_C];
  int       bad = step_base_inv(p, p->damp2, ws, stance, want, asked, Ai);
  int       at;

  if (bad == 0)
  {
    step_full_dyn(p, ws, Ai);
    centred(p, nu, stance, ws->sumf, ws->about, felt);
    wbc_patch_rows(p, p->n, nu, p->nc, ws->full, ws->full0, ws->S, ws->r, ws->r0, along, slips);
    wbc_patch_caps(p, p->nc, along, slips, caps, borne);
    at = lay_com_turns(p, ws, grounded, nu, mark);
    at = lay_upper_swing(p, ws, nu, asked, borne, mark, at);
    at = lay_knees_fold(p, ws, stance, grounded, nu, want, mark, at);
    (void)lay_tail_hessian(p, ws, stance, grounded, nu, mark, at);
  }
  return bad;
}
