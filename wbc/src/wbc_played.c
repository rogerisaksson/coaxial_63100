/** wbc_played.c - a move of the robot's own played on its boards (wbc_pass_sil.h): the robot's scoot, or a move whose
    phases end by what it senses, a step of it on the robot's edge's angles, and its joints told through
    wbc_sil_drive. Portable C11. */
#include "wbc_pass.h"
#include "board_units.h"

#include <stdbool.h>
#include <stddef.h>

double wbc_played_step(wbc_played_t *p, double dt, const double *senses)
{
  const int nq = (p->nq < 0) ? 0 : ((p->nq < WBC_PASS_MAX) ? p->nq : WBC_PASS_MAX);
  const int n = (p->n < 0) ? 0 : ((p->n < WBC_PASS_MAX) ? p->n : WBC_PASS_MAX);
  double    done;

  /* numpy's degrees and radians: x times 180 / pi, x times pi / 180, pi the double numpy's NPY_PI is */
  for (int i = 0; i < nq; i++)
  {
    p->q_deg[i] = p->y[p->q_at + i] * RAD_TO_DEG_D;
  }
  if (p->scoot != NULL)
  {
    done = wbc_scoot_step(p->scoot, p->state, p->cmd, dt, senses[0], senses[1], senses[2], senses[3], senses[4],
                          senses[5], senses[6]);
  }
  else if (p->sensed != NULL)
  {
    done = wbc_sensed_step(p->sensed, p->state, p->cmd, p->q_deg, dt, senses);
  }
  else
  {
    done = 1.0;
  }
  const int told = (done == 0.0) ? n : 0;

  for (int i = 0; i < told; i++)
  {
    const int ji = p->idx[i];

    if ((ji >= 0) && (ji < WBC_PASS_MAX))
    {
      p->target[i] = p->cmd[ji] * DEG_TO_RAD_D;
      p->limit[i] = p->clamp[ji];
    }
  }
  return done;
}

double wbc_sil_played(wbc_played_t *p, double dt, const double *senses)
{
  const double done = wbc_played_step(p, dt, senses);

  if (done == 0.0)
  {
    wbc_sil_drive(p->world, p->n, p->idx, p->target, p->feed, p->kp, p->limit);
  }
  return done;
}
