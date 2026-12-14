/** wbc_step.c - machine.stack.wrench.step in C (wbc_step.h): maps, rows, its solve (wbc_rounds.c), shrink -
    numpy's arithmetic and its OpenBLAS (wbc_blas.h) operation for operation. Portable C11. */
#include "wbc_np.h"
#include "wbc_step.h"

#include <math.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

/** Python's max and min: the first unless the second is past it. */
static double pymax(double a, double b)
{
  return b > a ? b : a;
}

static double pymin(double a, double b)
{
  return b < a ? b : a;
}

/** numpy's clip: nan kept, a bound where the value is outside. */
static double clipped(double x, double lo, double hi)
{
  const double m = (x != x) ? x : (x > lo ? x : lo);

  return (m != m) ? m : (m < hi ? m : hi);
}

/** The drives' torques and every acceleration at the unknowns `u` (step's torques). */
static void torques(const wbc_step_t *p, const double *restrict full, const double *restrict full0,
                    const double stance[2], const double *restrict u, double alpha, int nu, double *restrict tau,
                    double *restrict qdd, double *restrict work)
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n, nd = p->nd;
  double *restrict  q = work, *restrict Mq = q + n, *restrict Ja = Mq + n, *restrict y = Ja + 6 * nd;
  double            x6[6];

  wbc_matmul(l, VIEW(full, nu, 1), VIEW(u, 1, 0), q, 1, 0, n, nu, 1);
  for (int i = 0; i < n; i++)
  {
    qdd[i] = q[i] + (alpha == 1.0 ? full0[i] : alpha * full0[i]);
  }
  wbc_matmul(l, VIEW(p->M, n, 1), VIEW(qdd, 1, 0), Mq, 1, 0, n, n, 1);
  for (int i = 0; i < nd; i++)
  {
    const double hi = p->h[p->act[i]];

    tau[i] = Mq[p->act[i]] + (alpha == 1.0 ? hi : alpha * hi);
  }
  for (int c = 0; c < p->nc; c++)
  {
    for (int r = 0; r < 3; r++)
    {
      for (int i = 0; i < nd; i++)
      {
        Ja[i * 3 + r] = p->cJ[c][r * n + p->act[i]];
      }
    }
    wbc_matmul(l, VIEW(Ja, 3, 1), VIEW(u + p->nu0 + 3 * c, 1, 0), y, 1, 0, nd, 3, 1);
    for (int i = 0; i < nd; i++)
    {
      tau[i] = tau[i] - y[i];
    }
  }
  for (int k = 0; k < 2; k++)
  {
    for (int r = 0; r < 6; r++)
    {
      for (int i = 0; i < nd; i++)
      {
        Ja[i * 6 + r] = p->J6[k][r * n + p->act[i]];
      }
      x6[r] = stance[k] * u[6 * k + r];
    }
    wbc_matmul(l, VIEW(Ja, 6, 1), VIEW(x6, 1, 0), y, 1, 0, nd, 6, 1);
    for (int i = 0; i < nd; i++)
    {
      tau[i] = tau[i] - y[i];
    }
  }
}

void wbc_step_paired(int nd, int npairs, const int pairs[][2], const double *kt, const double *tau, double *out)
{
  memcpy(out, tau, (size_t)nd * sizeof(double));
  for (int q = 0; q < npairs; q++)
  {
    const int    p = pairs[q][0], r = pairs[q][1];
    const double a = tau[p] / kt[p], c = tau[r] / kt[r];

    out[p] = a + c;
    out[r] = a - c;
  }
}

void wbc_step_paired_limit(int nd, int npairs, const int pairs[][2], const double *kt, const double *limit, double *out)
{
  memcpy(out, limit, (size_t)nd * sizeof(double));
  for (int q = 0; q < npairs; q++)
  {
    const int    p = pairs[q][0], r = pairs[q][1];
    const double tp = limit[p] / kt[p], tr = limit[r] / kt[r];
    const double top = (tp > 0.0 && tr > 0.0) ? npmax(tp, tr) : 0.0;

    out[p] = out[r] = top;
  }
}

/** machine.stack.wrench.shrunk: how far from tau0 toward tau every drive stays within its limit. */
double wbc_step_shrunk(int nd, const double *restrict tau, const double *restrict tau0, const double *restrict lo,
                       const double *restrict hi)
{
  double least = 0.0;

  for (int i = 0; i < nd; i++)
  {
    const double t0 = (tau0[i] >= lo[i] && tau0[i] <= hi[i]) ? tau0[i] : 0.0;
    const double d = tau[i] - t0;
    const double leaves = (d > 0.0 ? hi[i] - t0 : lo[i] - t0) / d;
    const double enters = (d > 0.0 ? lo[i] - t0 : hi[i] - t0) / d;
    double       s = d == 0.0 ? 1.0 * (double)(tau[i] >= lo[i] && tau[i] <= hi[i]) : npmin(1.0, leaves);

    s = s >= npmax(0.0, d == 0.0 ? 0.0 : enters) ? s : 0.0;
    least = i ? npmin(least, s) : s;
  }
  return clipped(least, 0.0, 1.0);
}

/** One row block laid: `rows` of R (at its strides) weighed, its c, its c0 or none. */
static int lay(double *restrict R0, double *restrict rhs, double *restrict rhs0, int at, int nu, wbc_view_t R,
               int rows, const double *restrict c, double weight, const double *restrict c0)
{
  const double *restrict r_at = R.at;

  for (int i = 0; i < rows; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      R0[(at + i) * nu + j] = weight * r_at[i * R.s0 + j * R.s1];
    }
    rhs[at + i] = weight * c[i];
    rhs0[at + i] = c0 ? weight * c0[i] : 0.0;
  }
  return at + rows;
}

/** The bounded solve's geometry and stride state laid from `p` and the step's matrices. */
static void set_geo(const wbc_step_t *p, wbc_geo_t *geo, int nu, int k3, double grounded, double strides,
                    const double *about, const double *sumf, const double *moment, const double *part,
                    const double *row, const double *stance, const double *full, const double *swung,
                    const double *spare, double *kin, double *FM, const double *caps, const double *slips)
{
  geo->nu = nu;
  geo->k3 = k3;
  geo->inner = (int)((stance[0] > 0.0) && (stance[1] > 0.0));
  geo->about = about;
  geo->sumf = sumf;
  geo->moment = moment;
  geo->part = part;
  geo->up = row;
  geo->lift = &sumf[nu];
  geo->stance = stance;
  geo->full = full;
  geo->swung = swung;
  geo->spare = spare;
  geo->kinetic = kin;
  geo->fm = FM;
  geo->kin_ready = 0;
  geo->caps = caps;
  geo->slips = slips;
  geo->frames[0] = p->R[0];
  geo->frames[1] = p->R[1];
  geo->mass = p->mass;
  geo->grounded = grounded;
  geo->give = 1.0;
  geo->strides = strides;
  geo->edges[0] = p->edge[0];
  geo->edges[1] = p->edge[1];
  geo->mu[0] = p->mus[0];
  geo->mu[1] = p->mus[1];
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
      c[i] = ((p->hand_kd[0] * (p->hat[t][i] - p->hp[side][i])) - (p->hand_kd[1] * p->hv[side][i])) + left[i];
    }
    out = lay(R0, rhs, rhs0, out, nu, VIEW(row, nu, 1), 3, c, p->w_hand, left);
  }
  return out;
}

/** The step on `p`'s laid, sensed and asked (wbc_step). */
static int stepped(wbc_step_t *p)
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n, nd = p->nd, nu0 = p->nu0, nc = p->nc, k3 = 3 * nc, nu = nu0 + k3;
  const double      G = p->g, mass = p->mass;
  double *restrict  T = p->work, *restrict E = T + 6 * n, *restrict t0 = E + n * nu, *restrict a6 = t0 + n;
  double *restrict  Gm = a6 + nu, *restrict P = Gm + 6 * nu, *restrict full = P + 6 * nu, *restrict full0 = full + n * nu;
  double *restrict  ME = full0 + n, *restrict sumf = ME + 6 * nu, *restrict about = sumf + 3 * nu;
  double *restrict  R0 = about + 3 * nu, *restrict rhs = R0 + WBC_STEP_R * nu, *restrict rhs0 = rhs + WBC_STEP_R;
  double *restrict  H0 = rhs0 + WBC_STEP_R, *restrict g0 = H0 + nu * nu, *restrict kin = g0 + nu, *restrict FM = kin + nu * nu;
  double *restrict  S = FM + n * nu, *restrict r = S + 4 * nu * WBC_STEP_C, *restrict r0 = r + 4 * WBC_STEP_C;
  double *restrict  part = r0 + 4 * WBC_STEP_C, *restrict spare = part + nu, *restrict swung = spare + nu;
  double *restrict  moment = swung + nu, *restrict whole = moment + nu, *restrict stood = whole + nu;
  double *restrict  u = stood + nu, *restrict tau = u + nu, *restrict tau0 = tau + nd, *restrict carried = tau0 + nd;
  double *restrict  qdd = carried + nd, *restrict limit = qdd + n, *restrict row = limit + nd, *restrict rest = row + 3 * nu;
  double            stance[2], asked[2], want[WBC_STEP_D] = {0.0}, MT[36], Ai[36], nAi[36], mt[6], p0[6], c[16], c0[16];
  double            along[WBC_STEP_C], slips[3 * WBC_STEP_C], caps[WBC_STEP_C], borne[3] = {0.0};
  double            lo[WBC_STEP_D], hi[WBC_STEP_D], nlimit[WBC_STEP_D], nplim[WBC_STEP_D], zeros[WBC_STEP_D] = {0.0};
  double            plim[WBC_STEP_D], ptau[WBC_STEP_D], ptau0[WBC_STEP_D], pcarried[WBC_STEP_D], pclamp[WBC_STEP_D];
  double            grounded, turned, felt[WBC_STEP_C], strides = p->strides, scale = 1.0;
  wbc_geo_t         geo;
  int               at = 0, any_over = 0, mark[WBC_STEP_GROUPS + 1];

  if (nc > WBC_STEP_C)
  {
    return 1; /* machine.stack.wrench lays no more: its mirror refuses them before the call */
  }
  stance[0] = (double)(p->stance[0] != 0);
  stance[1] = (double)(p->stance[1] != 0);
  grounded = pymax(npmax(stance[0], stance[1]), (double)(k3 > 0));
  turned = (double)(p->nturns > 0);
  for (int i = 0; i < nd; i++)
  {
    want[i] = p->posture_kd[0] * (p->posture[i] - p->q[i]) - p->posture_kd[1] * p->v[p->act[i]];
  }
  if (wbc_step_maps(p, want, T, E, t0, a6, asked, nu, rest))
  {
    return 1;
  }
  /* the base's rows of the robot's dynamics: A base = Gm u - M_b E u - d */
  memset(Gm, 0, (size_t)(6 * nu) * sizeof(double));
  for (int i = 0; i < 6; i++)
  {
    for (int j = 0; j < 6; j++)
    {
      Gm[i * nu + j] = p->J6[0][j * n + i] * stance[0];
      Gm[i * nu + 6 + j] = p->J6[1][j * n + i] * stance[1];
    }
    for (int q = 0; q < nc; q++)
    {
      for (int j = 0; j < 3; j++)
      {
        Gm[i * nu + nu0 + 3 * q + j] = p->cJ[q][j * n + i];
      }
    }
  }
  wbc_matmul(l, VIEW(p->M, n, 1), VIEW(T, 6, 1), MT, 6, 1, 6, n, 6);
  for (int i = 0; i < 6; i++)
  {
    for (int j = 0; j < 6; j++)
    {
      MT[6 * i + j] = MT[6 * i + j] + 1e-9 * (double)(i == j);
    }
  }
  if (wbc_inv(l, VIEW(MT, 6, 1), 6, Ai, rest))
  {
    return 1;
  }
  wbc_matmul(l, VIEW(p->M, n, 1), VIEW(E, nu, 1), ME, nu, 1, 6, n, nu);
  for (int i = 0; i < 6 * nu; i++)
  {
    ME[i] = Gm[i] - ME[i];
  }
  wbc_matmul(l, VIEW(Ai, 6, 1), VIEW(ME, nu, 1), P, nu, 1, 6, 6, nu);
  wbc_matmul(l, VIEW(p->M, n, 1), VIEW(t0, 1, 0), mt, 1, 0, 6, n, 1);
  for (int i = 0; i < 6; i++)
  {
    mt[i] = mt[i] + p->h[i];
  }
  for (int i = 0; i < 36; i++)
  {
    nAi[i] = -Ai[i];
  }
  wbc_matmul(l, VIEW(nAi, 6, 1), VIEW(mt, 1, 0), p0, 1, 0, 6, 6, 1);
  wbc_matmul(l, VIEW(T, 6, 1), VIEW(P, nu, 1), full, nu, 1, n, 6, nu);
  for (int i = 0; i < n * nu; i++)
  {
    full[i] = full[i] + E[i];
  }
  wbc_matmul(l, VIEW(T, 6, 1), VIEW(p0, 1, 0), full0, 1, 0, n, 6, 1);
  for (int i = 0; i < n; i++)
  {
    full0[i] = full0[i] + t0[i];
  }
  /* the robot's centre of mass, its angular momentum, each contact's point held still */
  memset(sumf, 0, (size_t)(6 * nu) * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    const double rr[3] = {p->sole[k][0] - p->com[0], p->sole[k][1] - p->com[1], p->sole[k][2] - p->com[2]};
    const double skew[9] = {0.0, -rr[2], rr[1], rr[2], 0.0, -rr[0], -rr[1], rr[0], 0.0};
    const double sk = stance[k];

    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        sumf[i * nu + 6 * k + 3 + j] = sk * (double)(i == j);
        about[i * nu + 6 * k + j] = sk * (double)(i == j);
        about[i * nu + 6 * k + 3 + j] = sk * skew[3 * i + j];
      }
    }
  }
  for (int q = 0; q < nc; q++)
  {
    const double rr[3] = {p->cp[q][0] - p->com[0], p->cp[q][1] - p->com[1], p->cp[q][2] - p->com[2]};
    const double skew[9] = {0.0, -rr[2], rr[1], rr[2], 0.0, -rr[0], -rr[1], rr[0], 0.0};

    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        sumf[i * nu + nu0 + 3 * q + j] = (double)(i == j);
        about[i * nu + nu0 + 3 * q + j] = skew[3 * i + j];
      }
    }
    felt[q] = p->cf[q][1];
  }
  /* each contact's rows: its point held still, up alone where it slides (wbc_patch.c) */
  wbc_patch_rows(p, n, nu, nc, full, full0, S, r, r0, along, slips);
  wbc_patch_caps(p, nc, along, slips, caps, borne);
  /* the rows as wrench's */
  for (int j = 0; j < 3 * nu; j++)
  {
    row[j] = sumf[j] / mass;
  }
  c[0] = p->com_acc[0];
  c[1] = p->com_acc[2];
  /* sat, the robot's centre of mass's rows weigh as its turns' (machine.stack.wrench) */
  mark[0] = at;
  at = lay(R0, rhs, rhs0, at, nu, VIEW(row, 2 * nu, 1), 2, c, (p->w_com + (p->w_turn - p->w_com) * p->sat) * grounded, NULL);
  c[0] = p->com_acc[1] + G;
  c0[0] = G;
  mark[1] = at;
  at = lay(R0, rhs, rhs0, at, nu, VIEW(row + nu, nu, 1), 1, c, p->w_height * grounded, c0);
  mark[2] = at;
  for (int t = 0; t < p->nturns; t++)
  {
    double left[3], te[3];

    wbc_matmul(l, VIEW(p->Jr[t], n, 1), VIEW(full0, 1, 0), left, 1, 0, 3, n, 1);
    wbc_matmul(l, VIEW(p->Jr[t], n, 1), VIEW(full, nu, 1), row, nu, 1, 3, n, nu);
    wbc_step_turn_error(l, p->turn[t], p->tquat[t], te);
    for (int i = 0; i < 3; i++)
    {
      left[i] = (-p->dJr[t][i]) - left[i];
      c[i] = (p->turn_kd[0] * te[i] - p->turn_kd[1] * p->tw[t][i]) + left[i];
    }
    at = lay(R0, rhs, rhs0, at, nu, VIEW(row, nu, 1), 3, c, p->w_turn * turned, left);
  }
  mark[3] = at;
  for (int i = 0; i < p->nupper; i++)
  {
    /* the robot's arms' rows as its text stiffens them, but an arm whose hand bears */
    const double held = p->sides[i] < 0 ? 0.0 : borne[p->sides[i]];
    const double w = p->w_posture * (1.0 + (p->hold - 1.0) * (p->arms[i] * (1.0 - held)));

    for (int j = 0; j < nu; j++)
    {
      R0[(at + i) * nu + j] = w * (double)(j == 12 + i);
    }
    rhs[at + i] = w * want[p->upper[i]];
    rhs0[at + i] = 0.0;
  }
  at += p->nupper;
  for (int i = 0; i < nu; i++)
  {
    swung[i] = i < 12 ? asked[i / 6] : 0.0;
  }
  mark[4] = at;
  /* a sole not standing while borne rests: its rows a pressing point's */
  for (int i = 0; i < nu; i++)
  {
    const double resting = i < 12 ? p->rests[i / 6] * (1.0 - (double)(p->let_go[i / 6] != 0)) : 0.0;
    const double w = p->w_swing + (p->w_still - p->w_swing) * resting;

    for (int j = 0; j < nu; j++)
    {
      R0[(at + i) * nu + j] = w * (i == j ? swung[i] : 0.0);
    }
    rhs[at + i] = w * (i < nu0 ? a6[i] : 0.0);
    rhs0[at + i] = 0.0;
  }
  at += nu;
  {
    const int    knee[2] = {p->act[p->knees[0]], p->act[p->knees[1]]};
    const double f0k[2] = {full0[knee[0]], full0[knee[1]]};
    const double wk[2] = {want[p->knees[0]] + p->posture_kd[1] * p->knee_rate[0],
                          want[p->knees[1]] + p->posture_kd[1] * p->knee_rate[1]};
    double       left, *fk = row + nu;

    left = -wbc_dot(l, stance, 1, f0k, 1, 2);
    memcpy(fk, full + knee[0] * nu, (size_t)nu * sizeof(double));
    memcpy(fk + nu, full + knee[1] * nu, (size_t)nu * sizeof(double));
    wbc_matmul(l, VIEW(stance, 0, 1), VIEW(fk, nu, 1), row, 0, 1, 1, 2, nu);
    c[0] = wbc_dot(l, stance, 1, wk, 1, 2) + left;
    c0[0] = left;
    mark[5] = at;
    at = lay(R0, rhs, rhs0, at, nu, VIEW(row, nu, 1), 1, c, p->w_knee * grounded, c0);
    mark[6] = at;
    for (int k = 0; k < 2; k++)
    {
      const int j = knee[k];

      if (!p->fold[k])
      {
        continue;
      }
      c[0] = ((p->fold_acc[k] + p->swing_kd[0] * (p->fold_knee[k] - p->q[p->knees[k]]))
              + p->swing_kd[1] * (p->fold_rate[k] - p->v[j])) - full0[j];
      c0[0] = -full0[j];
      at = lay(R0, rhs, rhs0, at, nu, VIEW(full + j * nu, nu, 1), 1, c, p->w_fold, c0);
    }
  }
  mark[7] = at;
  for (int b = 0; b < p->nbuffers; b++)
  {
    const int    j = p->act[p->buffer_at[b]];
    const double depth = p->buffer_side[b] * (p->buffer_stop[b] - p->q[p->buffer_at[b]]) + p->buffer[0];

    c[0] = ((p->buffer[1] * p->buffer_side[b]) * pymax(depth, 0.0) - p->buffer[2] * p->v[j]) - full0[j];
    c0[0] = -full0[j];
    at = lay(R0, rhs, rhs0, at, nu, VIEW(full + j * nu, nu, 1), 1, c,
             p->w_stop * pymin(pymax((depth + p->buffer[3] * pymax(-p->buffer_side[b] * p->v[j], 0.0)) / p->buffer[0],
                                     0.0), 1.0), c0);
  }
  for (int i = 0; i < 3; i++)
  {
    c[i] = p->kdot_given ? p->kdot[i] : (-p->momentum_k) * p->k[i];
  }
  mark[8] = at;
  at = lay(R0, rhs, rhs0, at, nu, VIEW(about, nu, 1), 3, c, p->w_moment * grounded, NULL);
  mark[9] = at;
  {
    const double inv_mg = 1.0 / (mass * G), inv_mgr = 1.0 / ((mass * G) * p->room[0]);

    for (int j = 0; j < nu; j++)
    {
      const double each = j < 12 ? stance[j / 6] : 0.0, sel = j < 12 ? each : (j < nu0 ? 0.0 : 1.0);

      part[j] = j < 12 ? ((j % 6) < 3 ? inv_mgr : inv_mg) : (j < nu0 ? 0.0 : inv_mg);
      spare[j] = (p->w_part * sel) * part[j] + p->w_air * (j < 12 ? 1.0 - each : 0.0);
      moment[j] = j < nu0 ? p->moment[j] : 0.0;
    }
  }
  for (int i = 0; i < nu; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      R0[(at + i) * nu + j] = 1.0 * (i == j ? spare[i] : 0.0);
    }
    rhs[at + i] = 1.0 * 0.0;
    rhs0[at + i] = 0.0;
  }
  at += nu;
  mark[10] = at;
  at = lay_hands(p, n, nu, full, full0, R0, rhs, rhs0, row, at);
  mark[11] = at;
  wbc_matmul(l, VIEW(R0, 1, nu), VIEW(R0, nu, 1), H0, nu, 1, nu, at, nu);
  for (int i = 0; i < nu; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      H0[i * nu + j] = H0[i * nu + j] + 1e-12 * (double)(i == j);
    }
  }
  set_geo(p, &geo, nu, k3, grounded, strides, about, sumf, moment, part, row, stance, full, swung, spare, kin, FM,
          caps, slips);
  for (int j = 0; j < nu; j++)
  {
    row[j] = sumf[nu + j] / mass;
  }
  /* the ask's answer, and nothing's: accelerations 0, weight borne */
  wbc_matmul(l, VIEW(R0, 1, nu), VIEW(rhs, 1, 0), g0, 1, 0, nu, at, 1);
  if (wbc_within(p, &geo, H0, g0, S, r, felt, p->com_acc[1] - p->height_band, p->com_acc[1] + p->height_band,
                 whole, u, rest))
  {
    return 1;
  }
  /* the first answer's soles and each row group's summed squared weighted residual there (wrench._residual) */
  memcpy(&p->soles_free[0][0], u, (size_t)12 * sizeof(double));
  for (int g = 0; g < WBC_STEP_GROUPS; g++)
  {
    double sum = 0.0;

    if (g == 3)
    {
      for (int i = mark[3], k = 0; i < mark[4]; i++, k++)
      {
        const double res = R0[i * nu + 12 + k] * u[12 + k] - rhs[i];

        sum += res * res;
      }
    }
    else if (g == 4 || g == 9)
    {
      for (int i = mark[g], k = 0; i < mark[g + 1]; i++, k++)
      {
        const double res = R0[i * nu + k] * u[k] - rhs[i];

        sum += res * res;
      }
    }
    else
    {
      for (int i = mark[g]; i < mark[g + 1]; i++)
      {
        const double res = wbc_dot(&p->blas, R0 + i * nu, 1, u, 1, nu) - rhs[i];

        sum += res * res;
      }
    }
    p->rows_free[g] = sum;
  }
  for (int i = 0; i < nd; i++)
  {
    limit[i] = (p->wep ? p->wep_nm[i] : p->clamp[i]) * p->derate[i];
    nlimit[i] = -limit[i];
    lo[i] = npmax(-limit[i], p->lo[i]);
    hi[i] = npmin(limit[i], p->hi[i]);
  }
  wbc_step_paired_limit(nd, p->npairs, p->pairs, p->kt, limit, plim);
  for (int i = 0; i < nd; i++)
  {
    nplim[i] = -plim[i];
  }
  torques(p, full, full0, stance, whole, 1.0, nu, tau, qdd, rest);
  wbc_step_paired(nd, p->npairs, p->pairs, p->kt, tau, ptau);
  for (int i = 0; i < nd; i++)
  {
    any_over = any_over || (fabs(tau[i]) > limit[i]) || (fabs(ptau[i]) > plim[i]);
  }
  if (any_over)
  {
    double s0 = 1.0, s_j, s_m;
    int    over0 = 0;

    wbc_matmul(l, VIEW(R0, 1, nu), VIEW(rhs0, 1, 0), g0, 1, 0, nu, at, 1);
    if (wbc_within(p, &geo, H0, g0, S, r0, felt, -p->height_band, p->height_band, stood, NULL, rest))
    {
      return 1;
    }
    torques(p, full, full0, stance, stood, 1.0, nu, tau0, qdd, rest);
    wbc_step_paired(nd, p->npairs, p->pairs, p->kt, tau0, ptau0);
    s_j = wbc_step_shrunk(nd, tau, tau0, nlimit, limit);
    s_m = wbc_step_shrunk(nd, ptau, ptau0, nplim, plim);
    scale = (s_m < s_j) ? s_m : s_j;
    for (int j = 0; j < nu; j++)
    {
      u[j] = whole[j] + (scale - 1.0) * (whole[j] - stood[j]);
    }
    for (int i = 0; i < nd; i++)
    {
      over0 = over0 || (fabs(tau0[i]) > limit[i]) || (fabs(ptau0[i]) > plim[i]);
      carried[i] = tau[i] + (scale - 1.0) * (tau[i] - tau0[i]);
      pcarried[i] = ptau[i] + (scale - 1.0) * (ptau[i] - ptau0[i]);
    }
    if (over0)
    {
      const double s0_j = wbc_step_shrunk(nd, carried, zeros, nlimit, limit);
      const double s0_m = wbc_step_shrunk(nd, pcarried, zeros, nplim, plim);

      s0 = (s0_m < s0_j) ? s0_m : s0_j;
    }
    if (s0 < 1.0)
    {
      for (int j = 0; j < nu; j++)
      {
        u[j] = s0 * u[j];
      }
    }
    scale = s0 * scale;
    torques(p, full, full0, stance, u, s0, nu, carried, qdd, rest);
  }
  else
  {
    memcpy(u, whole, (size_t)nu * sizeof(double));
    memcpy(carried, tau, (size_t)nd * sizeof(double));
  }
  memcpy(&p->soles[0][0], u, (size_t)12 * sizeof(double));
  p->scale = scale;
  p->cop_n = 0;
  for (int k = 0; k < 2; k++)
  {
    double wk[6], ml[3];

    for (int j = 0; j < 6; j++)
    {
      wk[j] = stance[k] * u[6 * k + j];
    }
    p->bears[k] = wk[4];
    if (p->stance[k])
    {
      const int at_ = p->cop_n++;

      wbc_matmul(l, VIEW(p->R[k], 1, 3), VIEW(wk, 1, 0), ml, 1, 0, 3, 3, 1);
      p->cop_none[at_] = !(wk[4] > 1e-6);
      p->cop[at_][0] = ml[2] / wk[4];
      p->cop[at_][1] = (-ml[0]) / wk[4];
    }
  }
  wbc_step_paired_limit(nd, p->npairs, p->pairs, p->kt, p->clamp, pclamp);
  for (int i = 0; i < nd; i++)
  {
    p->over[i] = (fabs(tau[i]) > p->clamp[i] * (1.0 + 1e-6)) || (fabs(ptau[i]) > pclamp[i] * (1.0 + 1e-6));
    p->load[i] = npmax(fabs(tau[i]) / p->clamp[i], fabs(ptau[i]) / pclamp[i]);
    p->tau[i] = clipped(carried[i], lo[i], hi[i]);
  }
  for (int q = 0; q < p->npairs; q++)
  {
    const int a = p->pairs[q][0], b = p->pairs[q][1], either = p->over[a] || p->over[b];

    p->over[a] = p->over[b] = either;
  }
  memcpy(p->qacc, qdd, (size_t)n * sizeof(double));
  for (int q = 0; q < nc; q++)
  {
    memcpy(p->forces[q], u + nu0 + 3 * q, 3 * sizeof(double));
  }
  return 0;
}

int wbc_step(wbc_step_t *p)
{
  return stepped(p);
}
