/** wbc_sensed.c - the robot's moves whose phases end by what it senses (wbc_move.h): machine.moves.sensed's laid and step on
    a move's tables, numpy's and Python's arithmetic operation for operation (wbc_np.h), every branch a select. */
#include "wbc_move.h"
#include "wbc_np.h"

#include <stdbool.h>

void wbc_sensed_laid(double *state)
{
  for (int i = 0; i < WBC_SENSED_SLOTS; i++)
  {
    state[i] = 0.0;
  }
}

/** The most its hips turn to shift its pelvis, deg; a grip's least span; the least of its rate a joint that yields is told -
    one its soles hold back to that, the robot still, goes no further -; how short of where it goes the robot is told with no
    stroke left it, m (machine.moves.sensed). */
#define SHIFTED 12.0
#define SPAN    1e-9
#define CREEP   0.15
#define SPENT   (-9.0)

/** What of a pass the ends read: whether its goals are reached, or in a phase that yields as far as each joint goes - one
    blocked at all its drive's torque is there -, and the robot still; how much of a grip its soles bear, 0 to 1; how short of
    the furniture's middle it is, or, going out, of the end ahead of its feet (m). */
typedef struct
{
  int    reached;
  int    stopped;
  int    halted;
  double bears;
  double remaining;
} ended_t;

/** Upper end predicates (over 8..14) for `due_of`. */
static bool due_hi(const wbc_sensed_t *b, int over, bool reached, bool still, const double *senses)
{
  const double soles = senses[WBC_SENSED_SOLES];
  const double pitch = senses[WBC_SENSED_PITCH];
  bool         hi[7];

  hi[0] = (pitch <= b->tipped) || still;
  hi[1] = reached || (soles >= b->bear);
  hi[2] = reached || (senses[WBC_SENSED_POISE] <= b->poised);
  hi[3] = reached || (senses[WBC_SENSED_CHEST] <= b->sided);
  hi[4] = reached || (senses[WBC_SENSED_UP] <= b->flat);
  hi[5] = reached || ((senses[WBC_SENSED_FOREFEET] >= b->fore) && (senses[WBC_SENSED_BALLS] >= b->ball));
  hi[6] = reached || ((soles >= b->plant) && (senses[WBC_SENSED_HEELS] >= b->heel));
  return hi[over - 8];
}

/** Whether phase `k` is due: the end its table names, of the ends this pass holds. */
static bool due_of(const wbc_sensed_t *b, int k, const ended_t *e, const double *senses)
{
  const double soles = senses[WBC_SENSED_SOLES];
  const double pitch = senses[WBC_SENSED_PITCH];
  const int    over = (int)b->over[k];
  const bool   reached = e->reached != 0;
  const bool   halted = e->halted != 0;
  const bool   still = (e->stopped != 0) && halted;
  const bool   lost = halted && (b->grips[k] > 0) && (e->bears <= CREEP);
  bool         lo[8];

  lo[0] = reached;
  lo[1] = reached || (soles >= b->plant);
  lo[2] = ((senses[WBC_SENSED_HALF] - e->remaining) >= b->pull_in) || still;
  lo[3] = reached && (pitch <= b->lain);
  lo[4] = still;
  lo[5] = reached || (e->remaining <= b->brief) || lost;
  lo[6] = reached || (senses[WBC_SENSED_OVER] >= 0.0);
  lo[7] = (senses[WBC_SENSED_HANDS] >= b->hands) || (pitch <= b->leant);
  return ((over >= 0) && (over < 8)) ? lo[over]
         : ((over >= 8) && (over < 15)) ? due_hi(b, over, reached, still, senses)
                                        : false;
}

/** A joint's command a pass on: its speed carried where the move has a ramp, else at its rate. */
static double moved(const wbc_sensed_t *b, double how, double goal, double rate, double x, double *v, double dt)
{
  double to;

  if (b->ramp > 0.0)
  {
    to = wbc_anatomy_eased(how, goal, rate, x, v, b->ramp, b->arrive, dt);
  }
  else
  {
    to = wbc_anatomy_driven(how, goal, rate, x, dt);
  }
  return to;
}

/** How far phase `k` turns the hips to shift the pelvis toward the furniture's middle, deg. */
static double shift_of(const wbc_sensed_t *b, int k, const double *senses)
{
  const double off = b->home * senses[WBC_SENSED_ASIDE];
  const double low = (-SHIFTED > off) ? -SHIFTED : off;

  return (double)b->shifts[k] * ((SHIFTED < low) ? SHIFTED : low);
}

/** What the soles bear of the robot of a grip's span, 0 to 1. */
static double bears_of(const wbc_sensed_t *b, double soles)
{
  const double span = b->grip_hi - b->grip_lo;
  const double share = (soles - b->grip_lo) / ((SPAN > span) ? SPAN : span);
  const double most = (0.0 > share) ? 0.0 : share;

  return (1.0 < most) ? 1.0 : most;
}

/** What every joint of a pass reads: its phase, its near side, how far the hips shift the pelvis (deg), how much of a
    grip's rate its soles do not bear (0 to 1), the trunk's pitch (deg), how far the capture point stands ahead of the
    soles' middle (m), how long it is (s). */
typedef struct
{
  int    k;
  int    side;
  double shift;
  double slack;
  double pitch;
  double poise;
  double dt;
} pass_t;

/** Where a hip at `x` (deg) goes to hold the trunk's pitch at `trunk` (deg), within its range. */
static double hung_of(const wbc_sensed_t *b, double pitch, double trunk, double x)
{
  return npminimum(npmaximum(x + ((b->trunk_gain * b->arrive) * (pitch - trunk)), b->hip_lo), b->hip_hi);
}

/** Where an ankle at `x` (deg) goes to hold the capture point, `poise`, at `told` (m) ahead of the soles' middle, within its
    range. */
static double poised_of(const wbc_sensed_t *b, double poise, double told, double x)
{
  return npminimum(npmaximum(x + ((b->poise_gain * b->arrive) * (poise - told)), b->ankle_lo), b->ankle_hi);
}

/** How much of its rate joint `i` is told in phase `k`, its command `x` that far ahead of where it is, `q` (deg): all of
    it, or, where the phase yields, less from a share of its drive's torque on. */
static double yielding_of(const wbc_sensed_t *b, int k, int i, double x, double q)
{
  const double share = (b->reach[i] - fabs(x - q)) / (b->reach[i] * (1.0 - b->yield_from));

  return (b->yields[k] > 0) ? npminimum(npmaximum(share, CREEP), 1.0) : 1.0;
}

/** Joint `i`'s command laid over a pass `at` on, its speed `v` with it, from its pose `q_deg` (deg): how far it has left to
    its goal (deg). */
static double joint_of(const wbc_sensed_t *b, const pass_t *at, int i, double *cmd, const double *q_deg, double *v)
{
  const int    k = at->k;
  const int    j = (int)b->joint[i];
  const int    q = (int)b->part[at->side][i];
  const int    p = ((q >= 0) && (q < WBC_SENSED_PARTS)) ? q : 0;
  const double how = (double)b->how[k][p];
  const double told = ((double)b->goal[k][p] * (double)b->sign[at->side][i]) + (at->shift * (double)b->sideways[i]);
  const double aimed = wbc_anatomy_aimed(how, told, cmd[j]);
  const double leant = (how == (double)WBC_ANATOMY_POISE) ? poised_of(b, at->poise, aimed, cmd[j]) : aimed;
  const double goal = (how == (double)WBC_ANATOMY_TRUNK) ? hung_of(b, at->pitch, aimed, cmd[j]) : leant;
  const double held = 1.0 - (((double)b->grips[k] * (double)b->gripping[i]) * at->slack);
  const double rate = ((double)b->rate[k][p] * held) * yielding_of(b, k, i, cmd[j], q_deg[j]);

  cmd[j] = moved(b, how, goal, rate, cmd[j], v, at->dt);
  return fabs(goal - cmd[j]);
}

/** How far joint `i` still goes in phase `k`, `to` its way left (deg): none where the phase yields and the joint is blocked,
    its command `cmd` ahead of its pose `q_deg` (deg) by all its drive's torque. */
static double free_of(const wbc_sensed_t *b, int k, int i, double to, const double *cmd, const double *q_deg)
{
  const int j = (int)b->joint[i];
  const int blocked = ((b->yields[k] > 0) && (fabs(cmd[j] - q_deg[j]) >= b->reach[i])) ? 1 : 0;

  return (blocked != 0) ? 0.0 : to;
}

/** How the robot is, as a phase asks (machine.moves.sensed.where): its `senses`, how `brief` of where it goes it is (m), its
    parts' angles of its pose `q_deg` (deg), side `side` near. */
static void where_of(const wbc_sensed_t *b, int side, const double *senses, double brief, const double *q_deg, double *z)
{
  for (int i = 0; i < WBC_SENSED_SENSES; i++)
  {
    z[i] = senses[i];
  }
  z[WBC_SENSED_SHORT] = brief;
  for (int i = 0; i < WBC_SENSED_MOVED; i++)
  {
    z[WBC_SENSED_PARTED + (int)b->part[side][i]] = q_deg[(int)b->joint[i]] * (double)b->sign[side][i];
  }
}

/** Whether phase `j` takes the robot as it is, `z` (WBC_SENSED_WHERE): within the first `spans` of what it asks. */
static int takes(const wbc_sensed_t *b, int j, const double *z, int spans)
{
  int in = 1;

  for (int c = 0; c < spans; c++)
  {
    const int    asks = (int)b->asks[j][c];
    const double at = z[(asks < 0) ? 0 : asks];
    const int    from = (at >= (double)b->least[j][c]) ? 1 : 0;
    const int    to = (at <= (double)b->most[j][c]) ? 1 : 0;

    in &= (asks < 0) ? 1 : (from * to);
  }
  return in;
}

/** The phase the robot goes on with from phase `k`, it as `z`: the first after it that begins at once and takes it; the same
    till it is `due` or no longer keeps what it asks; then the first after it that takes the robot, else the nearest before;
    once done, that. */
static double onward(const wbc_sensed_t *b, int k, int due, const double *z)
{
  const int last = (int)b->done;
  int       sudden = -1;
  int       on = k;

  for (int j = last - 1; j > k; j--)
  {
    sudden = ((b->sudden[j] > 0) && (takes(b, j, z, WBC_SENSED_SPANS) != 0)) ? j : sudden;
  }
  if ((k < last) && ((due != 0) || (takes(b, k, z, WBC_SENSED_WHILE) == 0)))
  {
    for (int j = 0; j < k; j++)
    {
      on = (takes(b, j, z, WBC_SENSED_SPANS) != 0) ? j : on;
    }
    for (int j = last; j > k; j--)
    {
      on = (takes(b, j, z, WBC_SENSED_SPANS) != 0) ? j : on;
    }
  }
  return (double)((sudden >= 0) ? sudden : on);
}

/** The side near: as the move begins its left, then the state's; by TOPMOST the one on top wherever the robot lies on its side
    that far, else as the move begins the one with less room, the robot rolling over toward the other, or with room on both
    the one on top. */
static int side_of(const wbc_sensed_t *b, const double *state, const double *senses)
{
  const double left = senses[WBC_SENSED_LEFT];
  const double freer = senses[WBC_SENSED_FREER];
  const int    begun = (state[WBC_SENSED_WAY] != 0.0) ? 1 : 0;
  const int    kept = ((begun != 0) && (state[WBC_SENSED_SIDE] == 1.0)) ? 1 : 0;
  const int    top = (left < 0.0) ? 1 : 0;
  const int    roomy = (freer != 0.0) ? ((freer > 0.0) ? 1 : 0) : top;
  const int    first = (begun != 0) ? kept : roomy;
  const int    side = (fabs(left) >= b->topmost) ? top : first;

  return (b->topmost > 0.0) ? side : kept;
}

/** Whether another stroke is due: fewer done than asked, and nearer with `remaining` left than the last one was. */
static int more_of(const wbc_sensed_t *b, const double *state, double remaining)
{
  const int fewer = (state[WBC_SENSED_COUNT] < b->strokes) ? 1 : 0;
  const int nearer = ((state[WBC_SENSED_WAS] == 0.0) || (remaining < state[WBC_SENSED_WAS])) ? 1 : 0;

  return fewer * nearer;
}

double wbc_sensed_step(const wbc_sensed_t *b, double *state, double *cmd, const double *q_deg, double dt,
                       const double *senses)
{
  const double ph = state[WBC_SENSED_PHASE];
  const int    k = (isfinite(ph) && (ph >= 0.0) && (ph < (double)WBC_SENSED_PHASES)) ? (int)ph : 0;
  const int    side = side_of(b, state, senses);
  const double along = senses[WBC_SENSED_ALONG];
  const double soles = senses[WBC_SENSED_SOLES];
  const double way = (state[WBC_SENSED_WAY] != 0.0) ? state[WBC_SENSED_WAY] : ((along < 0.0) ? -1.0 : 1.0);
  const double pitch = senses[WBC_SENSED_PITCH];
  const double bears = bears_of(b, soles);
  const pass_t at = {k, side, shift_of(b, k, senses), 1.0 - bears, pitch, senses[WBC_SENSED_POISE], dt};
  double       left = 0.0;
  double       free = 0.0;
  double       z[WBC_SENSED_WHERE];
  ended_t      e = {0, 0, 0, bears, 0.0};

  for (int i = 0; i < WBC_SENSED_MOVED; i++)
  {
    const double to = joint_of(b, &at, i, cmd, q_deg, &state[WBC_SENSED_SPEED + i]);

    left = npmaximum(left, to);
    free = npmaximum(free, free_of(b, k, i, to, cmd, q_deg));
  }
  e.reached = (left <= b->within[k]) ? 1 : 0;
  e.stopped = (free <= b->within[k]) ? 1 : 0;
  e.halted = (senses[WBC_SENSED_PELVIS_SPEED] <= b->still) ? 1 : 0;
  e.remaining = (b->outward > 0.0) ? senses[WBC_SENSED_AHEAD] : (way * along);
  const int due = due_of(b, k, &e, senses) ? 1 : 0;
  state[WBC_SENSED_WAY] = way;
  const double counted = (double)b->counts[k] * (double)due;
  state[WBC_SENSED_COUNT] = state[WBC_SENSED_COUNT] + counted;
  const int more = more_of(b, state, e.remaining);
  state[WBC_SENSED_WAS] = state[WBC_SENSED_WAS] + (counted * (e.remaining - state[WBC_SENSED_WAS]));
  const int near = ((due != 0) && (b->swaps[k] > 0)) ? (1 - side) : side;
  state[WBC_SENSED_SIDE] = (double)near;
  where_of(b, near, senses, (more != 0) ? e.remaining : SPENT, q_deg, z);
  state[WBC_SENSED_PHASE] = onward(b, k, due, z);
  return (double)((state[WBC_SENSED_PHASE] >= (double)b->done) ? 1 : 0);
}
