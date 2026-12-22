/** wbc_scoot.c - the robot's scoot on the floor as its twist tells it (wbc_move.h): machine.moves.scoot's laid and step on its
    tables, numpy's and Python's arithmetic operation for operation (wbc_np.h), every branch a select. */
#include "wbc_move.h"
#include "wbc_np.h"

void wbc_scoot_laid(double *state)
{
  for (int i = 0; i < WBC_SCOOT_SLOTS; i++)
  {
    state[i] = 0.0;
  }
}

/** The scoot's strokes as asked: the heading it aims at, its offset's share of a stroke and each side's want. */
static void wanted(const wbc_scoot_t *s, double *state, int turning, int asked, double back, double turn,
                   double heading, double want[2])
{
  const double aim = turning ? heading + (s->lead * ((double)((turn > 0.0) ? 1 : 0) - (double)((turn < 0.0) ? 1 : 0)))
                             : ((asked && (state[WBC_SCOOT_AIMED] > 0.5)) ? state[WBC_SCOOT_AIM] : heading);
  state[WBC_SCOOT_AIM] = aim;
  state[WBC_SCOOT_AIMED] = 1.0;
  double off = aim - heading;
  off = off - (360.0 * floor((off + 180.0) / 360.0));
  const double share = (s->stroke_turn > 0.0) ? npclip(off / s->stroke_turn, -s->turn, s->turn) : 0.0;
  for (int w = 0; w < 2; w++)
  {
    const double v = npclip(back + ((w == 0) ? 1.0 : -1.0) * share, -1.0, 1.0);

    want[w] = (back > s->ask) ? npmaximum(v, s->half * back) : npminimum(v, 0.0);
  }
}

/** A moved joint's goal as `how` it goes: its pair's middle, its phase's goal, its stroke's end or its start. */
static double goal_of(const wbc_scoot_t *s, int k, int p, double how, double x, double pair, double end, double begin)
{
  return how == (double)WBC_SCOOT_HOW_EVEN ? 0.5 * (x + pair)
         : (how == (double)WBC_SCOOT_HOW_RATE || (how == (double)WBC_SCOOT_HOW_SETTING)
            || (how == (double)WBC_SCOOT_HOW_UNSEAT))
             ? s->goal[k][p]
         : how == (double)WBC_SCOOT_HOW_END   ? end
         : how == (double)WBC_SCOOT_HOW_START ? begin
                                              : x;
}

/** How a moved joint goes this pass: held where its phase masks the limbs its step leaves out, else as its phase
    tells its part. */
static double how_of(const wbc_scoot_t *s, int k, int n, int i, int p)
{
  return ((s->masked[k] > 0.5) && ((p == 0) || (p == 1)) && (s->steps[n][i] < 0.5)) ? (double)WBC_SCOOT_HOW_HELD : s->how[k][p];
}

/** A stroke's end and its start for a joint at `x` on a side going `way`: stretched from its fold, folded from
    its stretch, the knee from its start and the hip from the fold. */
static void stroke_of(const wbc_scoot_t *s, double way, double x, int knee, double *end, double *begin)
{
  const int    stretched = (way > 0.0) ? 1 : 0;
  const int    folding = (way < 0.0) ? 1 : 0;
  const double start = stretched ? s->fold : folding ? s->stretch : x;

  *end = start + ((stretched ? s->stretch : folding ? s->fold : x) - start) * fabs(way);
  *begin = knee ? start : (way != 0.0) ? s->folded : x;
}

/** The rate a moved joint goes at as `how` it goes: its stroke's by its way, its phase's while its foot, its seat
    or its stretch lets it. */
static double rate_of(const wbc_scoot_t *s, int k, int p, double how, double way, double foot, int up)
{
  const int hip = (p == 0) ? 1 : 0;
  const int stretched = (way > 0.0) ? 1 : 0;

  return how == (double)WBC_SCOOT_HOW_END           ? s->stroke_rate * fabs(way)
         : (hip && (how == (double)WBC_SCOOT_HOW_START)) ? s->rate[k][p] * (double)((foot >= s->skim) ? 1 : stretched)
         : how == (double)WBC_SCOOT_HOW_SETTING     ? s->rate[k][p] * (double)((foot < s->skim) ? 1 : 0)
         : how == (double)WBC_SCOOT_HOW_UNSEAT      ? s->rate[k][p] * (double)((up == 0) ? 1 : 0)
                                                    : s->rate[k][p];
}

/** Whether the phase is still reached and still stroked with this joint: it nears its goal, is held, or stands
    at no rate - a pair evened by its two joints' gap. */
static void ended(const wbc_scoot_t *s, double how, double rate, double gap, double off, int hip, int knee,
                  int *reached, int *stroked)
{
  const int near = (off <= s->tol) ? 1 : 0;

  *reached = (*reached && (how == (double)WBC_SCOOT_HOW_EVEN
                           ? (gap <= s->tol)
                           : (near || (how == (double)WBC_SCOOT_HOW_HELD) || (hip && (rate == 0.0)))))
             ? 1 : 0;
  *stroked = (*stroked && (near || (rate == 0.0) || !knee)) ? 1 : 0;
}

static void step_joint(const wbc_scoot_t *s, const double *state, double *cmd, const double *was,
                       double dt, double pitch, double left, double right, int trunked, int up,
                       int k, int n, int i, int *reached, int *stroked)
{
  const int    j = s->joint[i];
  const int    p = ((unsigned)s->part[i] < (unsigned)WBC_SCOOT_PARTS) ? s->part[i] : 0;
  const int    sd = s->sided[i];
  const int    hip = (p == 0) ? 1 : 0;
  const int    knee = (p == 1) ? 1 : 0;
  const double way = state[WBC_SCOOT_WAY + sd];
  const double how = how_of(s, k, n, i, p);
  const double x = was[i];
  const double pair = was[s->partner[i]];
  const double foot = (sd == 0) ? left : right;
  double       end;
  double       begin;

  stroke_of(s, way, x, knee, &end, &begin);
  const double goal = goal_of(s, k, p, how, x, pair, end, begin);
  const double rate = rate_of(s, k, p, how, way, foot, up);
  const double moved = wbc_anatomy_driven(how == (double)WBC_SCOOT_HOW_HELD ? WBC_ANATOMY_HELD : WBC_ANATOMY_RATE,
                                          goal, rate, x, x, x, 0.0, dt);
  const double held = wbc_anatomy_held(moved, s->gain, pitch, s->trunk, dt, s->hip_lo, s->hip_hi);

  cmd[j] = (hip && (how == (double)WBC_SCOOT_HOW_HELD || (how == (double)WBC_SCOOT_HOW_EVEN) || (rate == 0.0)) && trunked)
               ? held
               : moved;
  ended(s, how, rate, fabs(x - pair), fabs(goal - cmd[j]), hip, knee, reached, stroked);
}

/** A state slot's count read as an index under `count`, 0 where it is none. */
static int slot(double v, int count)
{
  return (isfinite(v) && (v >= 0.0) && (v < (double)count)) ? (int)v : 0;
}

/** Whether phase `k` holds the trunk this pass: its table's, pushed or not pushing, a foot bearing. */
static int trunked_of(const wbc_scoot_t *s, int k, int pushed, double left, double right)
{
  return ((s->trunked[k] > 0.5) && (pushed || (k != s->pushing)) && ((left >= s->bear) || (right >= s->bear))) ? 1 : 0;
}

/** Whether phase `k` is over: the end its table names, of the ends this pass holds. */
static int over_of(const wbc_scoot_t *s, int k, int n, int reached, int stroked, int asked, int up, int leaned,
                   double hands, double left, double right)
{
  int kinds[WBC_SCOOT_ENDS];

  kinds[WBC_SCOOT_END_REACHED] = reached;
  kinds[WBC_SCOOT_END_BRACED] = reached && (hands >= s->skim) && leaned;
  kinds[WBC_SCOOT_END_SET] = (((s->order[n] == 0) ? left : right) >= s->skim) || reached;
  kinds[WBC_SCOOT_END_STROKED] = stroked || !asked;
  kinds[WBC_SCOOT_END_ASKING] = asked;
  kinds[WBC_SCOOT_END_OFF] = up;
  kinds[WBC_SCOOT_END_LEANED] = leaned;
  return ((s->over[k] >= 0) && (s->over[k] < WBC_SCOOT_ENDS)) ? kinds[s->over[k]] : 0;
}

/** The phase after `k`: its table's as asked or idle, the reach or the hold after the last set-down, the push
    after a reach asked and not yet pushed. */
static double next_of(const wbc_scoot_t *s, int k, int last, int asked, int pushed)
{
  double nxt = asked ? s->asked[k] : s->idle[k];

  nxt = ((k == s->setting_down) && last) ? ((asked != 0) ? (double)s->reaching : (double)s->holding) : nxt;
  nxt = ((k == s->reaching) && asked && !pushed) ? (double)s->pushing : nxt;
  return nxt;
}

double wbc_scoot_step(const wbc_scoot_t *s, double *state, double *cmd, double dt, double pitch, double hands,
                      double left, double right, double back, double turn, double heading)
{
  const int k = slot(state[WBC_SCOOT_PHASE], WBC_SCOOT_PHASES);
  const int n = slot(state[WBC_SCOOT_STEP], WBC_SCOOT_STEPS);
  const int pushed = ((state[WBC_SCOOT_WAY] > 0.0) && (state[WBC_SCOOT_WAY + 1] > 0.0)) ? 1 : 0;
  const int up = (pitch <= (s->trunk - s->leant)) ? 1 : 0;
  const int trunked = trunked_of(s, k, pushed, left, right);
  const int asked = (fabs(back) + fabs(turn) > s->ask) ? 1 : 0;
  const int turning = (fabs(turn) > s->ask) ? 1 : 0;
  const int last = (n == (WBC_SCOOT_STEPS - 1)) ? 1 : 0;
  const int leaned = (fabs(pitch - s->trunk) <= s->leant) ? 1 : 0;
  int       reached = 1;
  int       stroked = 1;
  double    was[WBC_SCOOT_MOVED];
  double    want[2];

  for (int i = 0; i < WBC_SCOOT_MOVED; i++)
  {
    was[i] = cmd[s->joint[i]];
  }
  for (int i = 0; i < WBC_SCOOT_MOVED; i++)
  {
    step_joint(s, state, cmd, was, dt, pitch, left, right, trunked, up, k, n, i, &reached, &stroked);
  }
  wanted(s, state, turning, asked, back, turn, heading, want);
  const int    over = over_of(s, k, n, reached, stroked, asked, up, leaned, hands, left, right);
  const double nxt = next_of(s, k, last, asked, pushed);
  for (int w = 0; w < 2; w++)
  {
    state[WBC_SCOOT_WAY + w] = (over && (s->cycles[k] > 0.5) && (nxt == (double)s->sitting) && asked)
                                   ? want[w]
                                   : state[WBC_SCOOT_WAY + w];
  }
  state[WBC_SCOOT_STEP] = (over && (k == s->setting_down)) ? (n + 1.0) * (double)((last == 0) ? 1 : 0) : (double)n;
  state[WBC_SCOOT_PHASE] = over ? nxt : (double)k;
  return 0.0;
}
