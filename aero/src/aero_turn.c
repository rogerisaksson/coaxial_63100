/** aero_turn.c - the frame's attitude: where its rotors' axis is asked to point, and the
    torque that takes it there as far as the rotors render the payload's impedance. No branch. */
#include "aero_bits.h"
#include "board_units.h"

#include <math.h>

/** The rotors' reach a pass is the two tilts' together: each plans on this share of it. */
#define SHARED   0.5f
/** Two directions are opposite from here: 1 + their dot, the least a least turn divides by. */
#define OPPOSITE 1e-3f
/** The terms of cos and sinc in the tilt's square: 4e-6 at half a turn about each axis. */
#define TERMS    10

/** Each axis of the frame - x its wing, y its rotors', z its nose -: the attitude mode about
    it (the rate mode, and the way a mode's sign turns the frame about it, aero_turn's own). */
static const uint8_t ATTITUDE[AERO_AXES] = {AERO_PITCH, NONE, AERO_ROLL};

/** A cube root's first guess off a float's bits: two thirds of the exponent's bias, less what the mantissa's line errs. */
#define ROOT3_BIAS 709921077U

/** The cube root of x >= 0: its bits' third, three of Newton's steps; no library's. */
static inline float root3(float x)
{
  uint32_t u;
  float    y;

  (void)memcpy(&u, &x, sizeof(u));
  u = (u / 3U) + ROOT3_BIAS;
  (void)memcpy(&y, &u, sizeof(y));
  for (int k = 0; k < 3; k++)
  {
    y -= ((y * y * y) - x) / (3.0f * y * y);
  }
  return y;
}

/** `v` turned by the least turn that takes the unit `from` onto the unit `to`: Rodrigues' in
    their cross and dot, no angle taken; opposite, the turn is any and the answer bounded. */
static void least_turn(const float from[AERO_AXES], const float to[AERO_AXES],
                       const float v[AERO_AXES], float out[AERO_AXES])
{
  const float w[AERO_AXES] = {(from[1] * to[2]) - (from[2] * to[1]),
                              (from[2] * to[0]) - (from[0] * to[2]),
                              (from[0] * to[1]) - (from[1] * to[0])};
  const float u[AERO_AXES] = {(w[1] * v[2]) - (w[2] * v[1]), (w[2] * v[0]) - (w[0] * v[2]),
                              (w[0] * v[1]) - (w[1] * v[0])};
  const float deep = 1.0f / most(1.0f + (from[0] * to[0]) + (from[1] * to[1]) + (from[2] * to[2]),
                                 OPPOSITE);

  out[0] = v[0] + u[0] + (((w[1] * u[2]) - (w[2] * u[1])) * deep);
  out[1] = v[1] + u[1] + (((w[2] * u[0]) - (w[0] * u[2])) * deep);
  out[2] = v[2] + u[2] + (((w[0] * u[1]) - (w[1] * u[0])) * deep);
}

/** Where the rotors' axis is asked to point, and the tilt that takes it there. The payload's
    attitude is the axis's own tilt from up - the nose up, the axis back; the right wing down,
    the axis right - in the level frame of the heading the core holds: the frame's own as it
    first stood, its tilt taken out, turned on by the yaw rate asked. In the world that is a
    point on the sphere: the tilt's exponential (its series, no angle taken), come to along
    the sphere from where the axis was asked as the payload came. The thrust that makes the
    collective along it in this air is that less the air's push, across it as far as `lean`
    lets: where that points the axis goes, its size the lift. The miss is the tilt that
    takes the axis there, its sine, a unit past a quarter turn: no turn about the axis in
    it, whatever the nose does, and none it cannot make on its edge or its back. A dropped
    mode leaves its axis of the frame free: the other's miss is what its own turn closes of
    the axis's offset across it. */
static void refer_trig(float q, float *c_out, float *sc_out)
{
  /** cos sqrt q and sin sqrt q / sqrt q, their series' terms in q. */
  static const float COS[TERMS] = {
    1.0f, -1.0f / 2.0f, 1.0f / 24.0f, -1.0f / 720.0f, 1.0f / 40320.0f, -1.0f / 3628800.0f,
    1.0f / 479001600.0f, -1.0f / 87178291200.0f, 1.0f / 20922789888000.0f,
    -1.0f / 6402373705728000.0f,
  };
  static const float SINC[TERMS] = {
    1.0f, -1.0f / 6.0f, 1.0f / 120.0f, -1.0f / 5040.0f, 1.0f / 362880.0f, -1.0f / 39916800.0f,
    1.0f / 6227020800.0f, -1.0f / 1307674368000.0f, 1.0f / 355687428096000.0f,
    -1.0f / 121645100408832000.0f,
  };
  float c = 0.0f;
  float sc = 0.0f;

  for (int k = TERMS - 1; k >= 0; k--)
  {
    c = COS[k] + (q * c);
    sc = SINC[k] + (q * sc);
  }
  *c_out = c;
  *sc_out = sc;
}

static void refer_want(aero_t *s, const float *r, float tx, float tz, float half,
                       float want[AERO_AXES])
{
  static const float UP[AERO_AXES] = {0.0f, 1.0f, 0.0f};
  static const float AHEAD[AERO_AXES] = {0.0f, 0.0f, 1.0f};
  const float        q = (tx * tx) + (tz * tz);
  const float        seen[AERO_AXES] = {r[3], r[4], r[5]};
  float              level[AERO_AXES];
  float              c;
  float              sc;
  float              hc;
  float              hs;
  float              norm;
  float              trim;

  refer_trig(q, &c, &sc);
  /* the heading held: the nose's as the frame stands level - at the first reading -, turned
     on by Cayley's map */
  least_turn(UP, seen, AHEAD, level);
  hs = (r[0] * level[0]) + (r[1] * level[1]) + (r[2] * level[2]);
  hc = (r[6] * level[0]) + (r[7] * level[1]) + (r[8] * level[2]);
  norm = most(sqrtf((hc * hc) + (hs * hs)), TINY);
  hc = pick(s->headed, hc / norm, s->head[0]);
  hs = pick(s->headed, hs / norm, s->head[1]);
  s->head[0] = (((1.0f - (half * half)) * hc) - (2.0f * half * hs)) / (1.0f + (half * half));
  s->head[1] = ((2.0f * half * hc) + ((1.0f - (half * half)) * hs)) / (1.0f + (half * half));
  trim = 1.5f - (0.5f * ((s->head[0] * s->head[0]) + (s->head[1] * s->head[1])));
  s->head[0] *= trim;
  s->head[1] *= trim;
  s->headed = ~0U;
  /* the axis asked: in that heading's level frame (tz sc, c, -tx sc) mirrored, then the
     world's; come to along the sphere */
  want[0] = (-tz * sc * s->head[0]) + (tx * sc * s->head[1]);
  want[1] = c;
  want[2] = (tz * sc * s->head[1]) + (tx * sc * s->head[0]);
  for (int j = 0; j < (int)AERO_AXES; j++)
  {
    s->began[j] = pick(s->came, s->began[j], s->stood[j]);
    want[j] = s->began[j] + (s->share * (want[j] - s->began[j]));
  }
  norm = most(sqrtf((want[0] * want[0]) + (want[1] * want[1]) + (want[2] * want[2])), TINY);
  for (int j = 0; j < (int)AERO_AXES; j++)
  {
    want[j] /= norm;
  }
}

static void refer_stood(aero_t *s, const float *r, const float want[AERO_AXES], float dt,
                        float wp, float wr)
{
  const float both = wp * wr;
  float       turn[AERO_AXES];
  float       g[AERO_AXES];
  float       e[AERO_AXES];

  /* the point's own rate about the frame's axes: what turned it from the last pass's, its
     blend and its oscillator; a step at a payload's coming is none, nor has a mode one that
     was dropped either side */
  turn[0] = ((s->point[1] * want[2]) - (s->point[2] * want[1])) / dt;
  turn[1] = ((s->point[2] * want[0]) - (s->point[0] * want[2])) / dt;
  turn[2] = ((s->point[0] * want[1]) - (s->point[1] * want[0])) / dt;
  for (int j = 0; j < (int)AERO_AXES; j++)
  {
    const uint8_t att = ATTITUDE[j];

    s->turns[j] = (1.0f - one(s->came)) * s->from[AERO_WEIGHT][att] * s->to[AERO_WEIGHT][att]
                  * ((r[j] * turn[0]) + (r[3 + j] * turn[1]) + (r[6 + j] * turn[2]));
    s->point[j] = want[j];
    g[j] = (r[j] * want[0]) + (r[3 + j] * want[1]) + (r[6 + j] * want[2]);
  }
  /* where the lift acts: the axis asked, a dropped mode's part of it the frame's own */
  e[0] = wr * g[0];
  e[2] = wp * g[2];
  e[1] = copysignf(sqrtf(most(1.0f - (e[0] * e[0]) - (e[2] * e[2]), 0.0f)),
                   (both * g[1]) + 1.0f - both);
  for (int j = 0; j < (int)AERO_AXES; j++)
  {
    s->stood[j] = (r[3 * j] * e[0]) + (r[(3 * j) + 1] * e[1]) + (r[(3 * j) + 2] * e[2]);
  }
}

static void refer_tilt(aero_t *s, const float g[AERO_AXES], float wp, float wr, float both)
{
  /* the tilt that takes the axis there */
  const float unit = pick(neg(g[1]), 1.0f, 1.0f / most(sqrtf((g[0] * g[0]) + (g[2] * g[2])), TINY));

  s->miss[0] = wp * g[2] * ((wr * unit) + ((1.0f - wr) * g[1]));
  s->miss[1] = 0.0f;
  s->miss[2] = -wr * g[0] * ((wp * unit) + ((1.0f - wp) * g[1]));
  s->aim = (both * most(g[1], 0.0f))
           + ((1.0f - both) * sqrtf(most(1.0f - (wr * g[0] * g[0]) - (wp * g[2] * g[2]), 0.0f)));
  for (int j = 0; j < (int)AERO_AXES; j++)
  {
    s->axis[j] = g[j];
  }
}

void aero_refer(aero_t *s, const aero_payload_t *p, const aero_in_t *in, aero_out_t *out)
{
  const float *w = s->now[AERO_WEIGHT];
  const float  wp = w[AERO_PITCH];
  const float  wr = w[AERO_ROLL];
  const float  wc = w[AERO_THRUST];
  const float  both = wp * wr;
  const float  dt = most(in->dt, TINY);
  const float  tx = -least(PI_F, most(-PI_F, s->ask[AERO_PITCH]));
  const float  tz = -least(PI_F, most(-PI_F, s->ask[AERO_ROLL]));
  const float  half = 0.5f * w[AERO_YAW_RATE] * s->ask[AERO_YAW_RATE] * dt;
  float        want[AERO_AXES];
  float        f[AERO_AXES];
  float        n[AERO_AXES];
  float        g[AERO_AXES];
  float        across[AERO_AXES];
  float        norm;
  float        along;
  float        pushed;
  float        size;
  float        lean;
  const uint32_t whole = set((p->constraints >> AERO_WHOLE) & 1U) & ~lt(both, 1.0f);

  (void)out;
  refer_want(s, in->r, tx, tz, half, want);
  refer_stood(s, in->r, want, dt, wp, wr);
  /* the thrust for the collective along it in this air: the air's push taken out, across
     the axis as far as `lean` lets */
  pushed = (s->air[0] * s->stood[0]) + (s->air[1] * s->stood[1]) + (s->air[2] * s->stood[2]);
  along = most((wc * s->ask[AERO_THRUST]) - pushed, TINY);
  for (int j = 0; j < (int)AERO_AXES; j++)
  {
    across[j] = (pushed * s->stood[j]) - s->air[j];
  }
  size = sqrtf((across[0] * across[0]) + (across[1] * across[1]) + (across[2] * across[2]));
  lean = both * wc * least(1.0f, s->p.lean * along / most(size, TINY));
  for (int j = 0; j < (int)AERO_AXES; j++)
  {
    /* asked whole, the force less the air's push, the axis where that points */
    const float full = (wc * s->ask[AERO_THRUST] * s->stood[j]) - s->air[j];

    f[j] = pick(whole, (along * s->stood[j]) + (lean * across[j]), full);
    /* the axis leant as for a lift of the frame's weight at the least: with next to none
       asked a lean answers nothing, and the axis stood a tangent's angle off on any push */
    n[j] = pick(whole, (most(along, s->p.gravity) * want[j]) + (lean * across[j]), full);
  }
  s->lift = s->p.mass * wc * sqrtf((f[0] * f[0]) + (f[1] * f[1]) + (f[2] * f[2]));
  norm = most(sqrtf((n[0] * n[0]) + (n[1] * n[1]) + (n[2] * n[2])), TINY);
  for (int j = 0; j < (int)AERO_AXES; j++)
  {
    g[j] = ((in->r[j] * n[0]) + (in->r[3 + j] * n[1]) + (in->r[6 + j] * n[2])) / norm;
  }
  refer_tilt(s, g, wp, wr, both);
}

/** The turn asked about axis a, rad/s^2, on a miss and a rate about it: the payload's
    impedance inside the rotors' reach (`aero_turn`), the frame's and its reference's alike.
    `j` the jerk the reach turns, `swept` the rate the frame's turn about the rotors' axis
    carries a tilt round at, `wound` its rate's miss summed; `within` 1 where the ask is on
    the payload's own slope. */
static float asked_turn(const aero_t *s, int a, float j, float swept, float miss, float spin,
                        float wound, float *within)
{
  static const uint8_t RATE[AERO_AXES] = {AERO_PITCH_RATE, AERO_YAW_RATE, AERO_ROLL_RATE};
  static const float   WAY[AERO_AXES] = {-1.0f, 1.0f, -1.0f};
  const uint8_t att = ATTITUDE[a];
  const uint8_t rat = RATE[a];
  const float   wa = s->now[AERO_WEIGHT][att];
  const float   wr = s->now[AERO_WEIGHT][rat];
  const float   own = wr * (1.0f - wa);
  const float   d = (wa * s->now[AERO_DAMP][att]) + (wr * s->now[AERO_DAMP][rat]);
  const float   k = wa * s->now[AERO_STIFF][att];
  const float   kr = own * s->now[AERO_STIFF][rat];
  const float   slope = k / most(d, TINY);
  const float   knee = j / most(slope * slope * slope, TINY);
  const float   linear = j / most(d * d, TINY);
  const float   e = fabsf(miss);
  /* known(the cube-root approach at a jerk, tangent to its line: joined at 4/9 of the knee, from 4/27 of it on) */
  const float   bend = root3(most(e - (4.0f / 27.0f * knee), 0.0f));
  const float   cap = j / most(swept, TINY);
  /* known(the cube-root approach at a jerk) */
  const float   near = least(pick(lt(4.0f / 9.0f * knee, e), slope * e,
                                  root3(j) * bend * bend), sqrtf(2.0f * cap * e));
  const float   x = copysignf(near, miss) - spin
                    + (((wa * s->now[AERO_DAMP][att] * s->turns[a])
                        + (wr * s->now[AERO_DAMP][rat] * WAY[a] * s->ask[rat])
                        + (kr * wound)) / most(d, TINY));
  const float   far = sqrtf(2.0f * j * most(fabsf(x) - (0.5f * linear), 0.0f));
  const float   damped = copysignf(least(cap, pick(lt(linear, fabsf(x)), d * fabsf(x), far)), x);
  const float   bare = (k * miss) + (kr * wound);

  *within = one(~lt(linear, fabsf(x)));
  return pick(lt(0.0f, d), bare, damped);
}

/** The torque asked about each axis, the payload's impedance as far as the rotors render it.
    Each axis's attitude mode's stiffness on the miss and damping on the rate the axis asked itself
    has not (`turns`); its rate mode's damping on its rate's miss and stiffness on that miss
    summed, where no attitude is tracked there: one rate asked, d of its miss the
    acceleration. Past what the rotors' reach this pass turns - a jerk, j - the miss is
    closed at the fastest rate they stop from, (j e^2)^(1/3), and that rate come to at
    sqrt(2 j x): each curve met where its slope is the payload's. A tilt's torque the frame's
    turn about the rotors' axis carries round is asked no larger than the reach follows it
    round, j over that turn's rate, and its miss closed no faster than that stops. A rate's
    miss is summed inside the payload's own slopes and the rotors' reach alone. Less what the
    observer holds. Beside the frame its reference: the same law on what the payload asks
    alone, the turn it leads with (`led`) what the rotors' shares are learnt along. */
void aero_turn(aero_t *s, const aero_payload_t *p, const aero_in_t *in, aero_out_t *out)
{
  /** Each axis's rate mode, and the way a mode's sign turns the frame about it. */
  static const uint8_t RATE[AERO_AXES] = {AERO_PITCH_RATE, AERO_YAW_RATE, AERO_ROLL_RATE};
  static const float   WAY[AERO_AXES] = {-1.0f, 1.0f, -1.0f};
  const float dt = most(in->dt, TINY);
  const float *n = s->p.inertia;
  /* the frame's own inertia's turn, less what its turn about the rotors' axis carries its tilt's
     rates round by: a tilt is closed in the world, whatever the frame's heading does */
  const float carried[AERO_AXES] = {(n[2] - n[1] + n[0]) * in->spin[1] * in->spin[2],
                                    (n[0] - n[2]) * in->spin[2] * in->spin[0],
                                    (n[1] - n[0] - n[2]) * in->spin[0] * in->spin[1]};
  const float swept[AERO_AXES] = {fabsf(in->spin[1]), 0.0f, fabsf(in->spin[1])};
  float       reach[AERO_AXES] = {0.0f, 0.0f, 0.0f};

  (void)p;
  (void)out;
  for (int i = 0; i < (int)AERO_ROTORS; i++)
  {
    const float room = 0.5f * most(in->hi[i] - in->lo[i], 0.0f);

    reach[0] += SHARED * fabsf(s->p.at_z[i]) * room;
    reach[1] += s->p.kappa * room;
    reach[2] += SHARED * fabsf(s->p.at_x[i]) * room;
  }
  for (int a = 0; a < (int)AERO_AXES; a++)
  {
    const float wa = s->now[AERO_WEIGHT][ATTITUDE[a]];
    const float wr = s->now[AERO_WEIGHT][RATE[a]];
    const float own = wr * (1.0f - wa);
    const float miss = (WAY[a] * s->ask[RATE[a]]) - in->spin[a];
    const float j = most(reach[a] / (n[a] * dt), TINY);
    /* what is asked of the axis moves as its miss and the frame's rate about it do together:
       a push from outside moves the two against each other, and none of their sum */
    const float asked = ((s->miss[a] - s->missed[a]) / dt) + in->spin[a];
    const float live = one(lt(0.0f, s->sure));
    float       within;
    float       free;

    s->torque[a] = (n[a] * (asked_turn(s, a, j, swept[a], s->miss[a], in->spin[a], s->wound[a],
                                       &within) - s->turn_hat[a])) + carried[a];
    s->wound[a] = one(lt(0.0f, own)) * (s->wound[a] + own * miss * dt * (1.0f - s->held[a])
                                        * within);
    /* the reference: the same law on a frame nothing pushes, a pass on - on the floor where
       the frame is */
    s->led[a] = live * asked_turn(s, a, j, swept[a], s->model[0][a], s->model[1][a], 0.0f, &free);
    s->model[0][a] = (live * (s->model[0][a] + (dt * (asked - s->model[1][a]))))
                     + ((1.0f - live) * s->miss[a]);
    s->model[1][a] = (live * (s->model[1][a] + (dt * s->led[a])))
                     + ((1.0f - live) * in->spin[a]);
    s->missed[a] = s->miss[a];
  }
}
