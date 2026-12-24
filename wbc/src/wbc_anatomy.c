/** wbc_anatomy.c - the robot's moves' anatomy (wbc_move.h): each joint driven as its phase says, the robot's trunk held by its hips -
    machine.moves.anatomy's arithmetic operation for operation (wbc_np.h), every branch a select. */
#include "wbc_move.h"
#include "wbc_np.h"

#include <math.h>

/** The least speed whose ramp a joint takes, deg/s (machine.moves.anatomy). */
#define SLOWEST 30.0

double wbc_anatomy_aimed(double how, double goal, double x)
{
  const double to = (how == (double)WBC_ANATOMY_HELD) ? x : goal;

  return (how == (double)WBC_ANATOMY_LEAST) ? npmaximum(x, goal) : to;
}

double wbc_anatomy_driven(double how, double goal, double rate, double x, double dt)
{
  const double reach = rate * dt;

  return x + npclip(wbc_anatomy_aimed(how, goal, x) - x, -reach, reach);
}

double wbc_anatomy_eased(double how, double goal, double rate, double x, double *v, double ramp, double arrive, double dt)
{
  const double goes = (how == (double)WBC_ANATOMY_HELD) ? 0.0 : 1.0;
  const double gain = npmaximum(npmaximum(rate, fabs(*v)), SLOWEST) / ramp;
  const double off = goal - x;
  const double last = (gain * arrive) * arrive;
  const double top = npminimum(rate, sqrt((2.0 * gain) * npmaximum(fabs(off) - (0.5 * last), 0.5 * last)));
  const double want = goes * npclip(off / arrive, -top, top);
  const double most = gain * dt;

  *v = *v + npclip(want - *v, -most, most);
  return x + (*v * dt);
}

double wbc_anatomy_held(double x, double gain, double pitch, double trunk, double dt, double lo, double hi)
{
  return npclip(x + gain * (pitch - trunk) * dt, lo, hi);
}
