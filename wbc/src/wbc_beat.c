/** wbc_beat.c - the robot's 1 kHz pass beside its law on the host (wbc_beat.h): machine.process.sprung.passed's
    edge.felt, observer.felt, inekf.felt, motion.drives and its law's joints told, in that order, numpy's
    arithmetic operation for operation. Portable C11. */
#include "wbc_beat.h"

#include <stdbool.h>

void wbc_beat_felt(wbc_beat_t *b, double dt)
{
  const int              nj = b->nj;
  const int              nimu = b->nimu;
  double *restrict       y = b->y;
  double *restrict       imu = b->imu;
  const double *restrict motor = b->motor;

  wbc_pass_felt(b->world, y, b->quat_at, b->gyro_at, b->accel_at, b->q_at, b->qd_at, b->qm_at);
  {
    double *restrict       y_tau = &y[b->tau_at];
    const double *restrict trim = b->world->trim;

    /* a board's torque is its current's at the drive's nominal: the joint's, by what the board was told of it */
    if (trim != NULL)
    {
      for (int i = 0; i < nj; i++)
      {
        y_tau[i] = motor[i] / trim[i];
      }
    }
    else
    {
      for (int i = 0; i < nj; i++)
      {
        y_tau[i] = motor[i];
      }
    }
  }
  y[b->link_at] = b->link[0];
  wbc_gmo_felt(b->gmo, &y[b->quat_at], &y[b->accel_at], &y[b->tau_at], &y[b->qm_at], &y[b->q_at], dt);
  {
    const double *restrict y_imu = &y[b->imu_at];

    for (int i = 0; i < nimu; i++)
    {
      imu[i] += dt * y_imu[i];
    }
  }
  b->span[0] += dt;
}

void wbc_beat_drive(wbc_beat_t *b, double dt, double now, double wo, double limp)
{
  const int     n = b->n;
  const double *feed = b->feed;
  double        probed[WBC_PASS_MAX];

  wbc_pass_tick(b->tick, dt, now, wo, limp);

  /* the probe on its drive's feed, where one is asked */
  const bool probing = (b->probe_at != NULL) && (b->probe != NULL) && (feed != NULL);
  const int  at = probing ? *b->probe_at : -1;

  if ((at >= 0) && (at < n) && (n <= WBC_PASS_MAX))
  {
    for (int i = 0; i < n; i++)
    {
      probed[i] = feed[i];
    }
    probed[at] += *b->probe;
    feed = probed;
  }
  wbc_sil_drive(b->world, n, b->idx, b->target, feed, b->kp, b->limit);
}

void wbc_beat_passed(wbc_beat_t *b, double dt, double now, double wo, double limp)
{
  wbc_beat_felt(b, dt);
  if ((b->ahead != NULL) && (*b->ahead < 0) && (b->ahead_fn != NULL))
  {
    *b->ahead = b->ahead_fn(b->stage, b->model, b->data);
  }
  wbc_beat_drive(b, dt, now, wo, limp);
}
