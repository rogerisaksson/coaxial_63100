/** wbc_chain_tasks.c - the closed chains' rows above posture (wbc_step.h): machine.stack.chain.tasks and
    ways, numpy's arithmetic and the robot's own products (wbc_fixed.h) operation for operation. Portable C11, the host's
    alone; wbc_chain.c solves over them. */
#include "wbc_np.h"
#include "wbc_step.h"

#include <math.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

/** `row` weighed into R, c into r. */
static void laid(double *R, double *r, int *m, int n, const double *row, double c, double weight)
{
  for (int i = 0; i < n; i++)
  {
    R[(*m * n) + i] = weight * row[i];
  }
  r[*m] = weight * c;
  *m = *m + 1;
}

/** The robot's posture's asks; hung off a seat (hang, each leg's share), the hip's pitch at posture_kd, the knee,
    ankle and ankle roll as gravity swings them, damped at hang_rate (machine.stack.chain.tasks). */
static void wanted(const wbc_step_t *p, double *want, int n)
{
  for (int i = 0; i < p->nd; i++)
  {
    want[i] = (p->chain_posture_kp * (p->posture[i] - p->q[i])) - (p->chain_posture_kd * p->v[p->act[i]]);
  }
  for (int k = 0; k < 2; k++)
  {
    const int    jh = p->legs[k][2];
    const int    ch = p->act[jh];
    const double hip = (p->posture_kd[0] * (p->posture[jh] - p->q[jh])) - (p->posture_kd[1] * p->v[ch]);

    want[jh] = want[jh] + (p->hang[k] * (hip - want[jh]));
    for (int i = 3; i < 6; i++)
    {
      const int    j = p->legs[k][i];
      const int    c = p->act[j];
      const double passive = ((-p->h[c]) / p->M[(c * n) + c]) - (p->hang_rate * p->v[c]);

      want[j] = want[j] + (p->hang[k] * (passive - want[j]));
    }
  }
}

/** Each turn's rows: the pelvis's yaw and roll about its way (`ways`), then every turn after it. */
static int turn_tasks(const wbc_step_t *p, double *R, double *r)
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n;
  int               m = 0;
  double            err[3];

  for (int t = 0; t < p->nturns; t++)
  {
    if (t == 0)
    {
      const double *q = p->tquat[0];
      const double *a = p->turn[0];
      const double *J = p->Jr[0];
      const double  ways[2][3] = {{2.0 * ((q[1] * q[2]) - (q[0] * q[3])), 1.0 - (2.0 * ((q[1] * q[1]) + (q[3] * q[3]))), 2.0 * ((q[2] * q[3]) + (q[0] * q[1]))},
                                  {2.0 * ((q[1] * q[3]) + (q[0] * q[2])), 2.0 * ((q[2] * q[3]) - (q[0] * q[1])), 1.0 - (2.0 * ((q[1] * q[1]) + (q[2] * q[2])))}};
      const double  lh[3] = {1.0 - (2.0 * ((q[2] * q[2]) + (q[3] * q[3]))), 2.0 * ((q[1] * q[2]) + (q[0] * q[3])), 2.0 * ((q[1] * q[3]) - (q[0] * q[2]))};
      const double  la[3] = {1.0 - (2.0 * ((a[2] * a[2]) + (a[3] * a[3]))), 2.0 * ((a[1] * a[2]) + (a[0] * a[3])), 2.0 * ((a[1] * a[3]) - (a[0] * a[2]))};

      err[0] = (lh[1] * la[2]) - (lh[2] * la[1]);
      err[1] = (lh[2] * la[0]) - (lh[0] * la[2]);
      err[2] = (lh[0] * la[1]) - (lh[1] * la[0]);
      for (int b = 0; b < 3; b++)
      {
        err[b] = ((p->chain_turn_kp * err[b]) - (p->chain_turn_kd * p->tw[0][b])) - p->dJr[0][b];
      }
      for (int ax = 0; ax < 2; ax++)
      {
        for (int i = 0; i < n; i++)
        {
          R[(m * n) + i] = p->chain_w_turn * ((ways[ax][0] * J[i]) + (ways[ax][1] * J[n + i]) + (ways[ax][2] * J[(2 * n) + i]));
        }
        r[m] = p->chain_w_turn * ((ways[ax][0] * err[0]) + (ways[ax][1] * err[1]) + (ways[ax][2] * err[2]));
        m++;
      }
      continue;
    }
    wbc_step_turn_error(l, p->turn[t], p->tquat[t], err);
    for (int a = 0; a < 3; a++)
    {
      laid(R, r, &m, n, &p->Jr[t][a * n], ((p->chain_turn_kp * err[a]) - (p->chain_turn_kd * p->tw[t][a])) - p->dJr[t][a],
           p->chain_w_turn);
    }
  }
  return m;
}

int wbc_chain_way(const wbc_step_t *p, double way[2])
{
  double hx = 0.0;
  double hz = 0.0;

  if (p->chain_vx != 0.0)
  {
    const double *q = p->tquat[0];

    hx = 2.0 * ((q[1] * q[3]) + (q[0] * q[2]));
    hz = 1.0 - (2.0 * ((q[1] * q[1]) + (q[2] * q[2])));
  }
  const double level = sqrt((hx * hx) + (hz * hz));
  const int    faces = (level > 0.0) ? 1 : 0;

  way[0] = (faces != 0) ? (hx / level) : 0.0;
  way[1] = (faces != 0) ? (hz / level) : 0.0;
  return faces;
}

int wbc_chain_tasks(const wbc_step_t *p, double *R, double *r, double *want, double *jv)
{
  const wbc_blas_t *l = &p->blas;
  const int         n = p->n;
  int               m = turn_tasks(p, R, r);
  double            err[3];
  double            a6[6];
  double            way[2];

  for (int k = 0; k < 2; k++)
  {
    if (!p->swing[k])
    {
      continue;
    }
    wbc_matmul(l, VIEW(p->J6[k], n, 1), VIEW(p->v, 1, 0), jv, 1, 0, 6, n, 1);
    wbc_step_turn_error(l, p->swing_quat[k], p->quat[k], err);
    for (int a = 0; a < 3; a++)
    {
      a6[a] = (p->chain_turn_kp * err[a]) - (p->chain_turn_kd * jv[a]);
      a6[3 + a] = (p->swing_acc[k][a] + (p->swing_kd[0] * (p->swing_at[k][a] - p->sole[k][a])))
                  + (p->swing_kd[1] * (p->swing_speed[k][a] - jv[3 + a]));
    }
    for (int a = 0; a < 6; a++)
    {
      laid(R, r, &m, n, &p->J6[k][a * n], a6[a] - p->dJv[k][a], p->chain_w_swing);
    }
  }
  if (wbc_chain_way(p, way) != 0)
  {
    /* the twist told the robot: its pelvis along its way, level, at the twist's speed
     * (machine.stack.chain.tasks) */
    double row[WBC_STEP_N] = {0};

    row[0] = way[0];
    row[2] = way[1];
    laid(R, r, &m, n, row, p->chain_twist_kd * (p->chain_vx - ((row[0] * p->v[0]) + (row[2] * p->v[2]))), p->chain_w_twist);
  }
  wanted(p, want, n);
  return m;
}
