/** wbc_sensed.c - the robot's moves whose phases end by what it senses (wbc_move.h): machine.moves.sensed's laid and step on
    a move's tables, numpy's and Python's arithmetic operation for operation (wbc_np.h), every branch a select. */
#include "wbc_move.h"
#include "wbc_np.h"

void wbc_sensed_laid(double *state)
{
  for (int i = 0; i < WBC_SENSED_SLOTS; i++)
  {
    state[i] = 0.0;
  }
}

/** Whether phase `k` is due: the end its table names, of the ends this pass holds. */
static int due_of(const wbc_sensed_t *b, int k, int reached, int still, double soles, double half, double remaining,
                  double pitch, double over)
{
  int kinds[7];

  kinds[0] = reached;
  kinds[1] = reached || (soles >= b->plant);
  kinds[2] = ((half - remaining) >= b->pull_in) || (reached && still);
  kinds[3] = reached && (pitch <= b->lain);
  kinds[4] = reached && still;
  kinds[5] = reached || (remaining <= 0.0);
  kinds[6] = reached || (over >= 0.0);
  return ((b->over[k] >= 0) && (b->over[k] < 7)) ? kinds[b->over[k]] : 0;
}

double wbc_sensed_step(const wbc_sensed_t *b, double *state, double *cmd, double dt, double soles, double along,
                       double half, double pitch, double speed, double over)
{
  const double ph = state[WBC_SENSED_PHASE];
  const int    k = (isfinite(ph) && (ph >= 0.0) && (ph < (double)WBC_SENSED_PHASES)) ? (int)ph : 0;
  const double way = (state[WBC_SENSED_WAY] != 0.0) ? state[WBC_SENSED_WAY] : ((along < 0.0) ? -1.0 : 1.0);
  const double remaining = way * along;
  const int    still = (speed <= b->still) ? 1 : 0;
  int          reached = 1;

  for (int i = 0; i < WBC_SENSED_MOVED; i++)
  {
    const int    j = b->joint[i];
    const int    p = ((unsigned)b->part[i] < (unsigned)WBC_SENSED_PARTS) ? b->part[i] : 0;
    const double how = b->how[k][p];
    const double x = cmd[j];
    const double goal = wbc_anatomy_aimed(how, b->goal[k][p], x);

    cmd[j] = wbc_anatomy_driven(how, goal, b->rate[k][p], x, x, x, 0.0, dt);
    reached = (reached && ((fabs(goal - cmd[j]) <= b->tol) || (how == WBC_ANATOMY_HELD))) ? 1 : 0;
  }
  const int due = due_of(b, k, reached, still, soles, half, remaining, pitch, over);
  state[WBC_SENSED_WAY] = way;
  const double counted = b->counts[k] * (double)due;
  state[WBC_SENSED_COUNT] = state[WBC_SENSED_COUNT] + counted;
  const int again = ((remaining > b->near) && (state[WBC_SENSED_COUNT] < b->strokes)
                     && ((state[WBC_SENSED_WAS] == 0.0) || (remaining < state[WBC_SENSED_WAS]))) ? 1 : 0;
  state[WBC_SENSED_WAS] = state[WBC_SENSED_WAS] + (counted * (remaining - state[WBC_SENSED_WAS]));
  state[WBC_SENSED_PHASE] = due ? (again ? b->again[k] : b->next[k]) : (double)k;
  return (double)((state[WBC_SENSED_PHASE] >= (double)b->done) ? 1 : 0);
}
