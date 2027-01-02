/** A frame's core: each rotor's share of the thrust its speed gives as laid, learnt in flight. */
#include <math.h>
#include <stdint.h>

#include "aero.h"
#include "aero_bits.h"

/** A rotor's thrust is held within this of what its speed gives as laid, either way: the
    loop's gain is moved no further than the 6 dB a loop keeps of its own. */
#define MARGIN  2.0f

/** Each rotor's turn about each axis, of the turn the thrust the frame hovers on gives at the
    arms' sum: `row` of the thrust its speed gives (`in`, the reading with the shares on it),
    `r` of the thrust the reference's turns (`aero_turn`'s `led`) and the lift the payload
    asks take - a push's answer is in neither -, through the two lags the observer's
    disturbance comes through, so the two are of one time, and from where it has stood as long
    as a wind is told from a push: what stands is the disturbance's. At the first reading each
    is where that reading has it. */
static void rows(aero_t *s, const aero_in_t *in, const float *arms, float dt,
                 float row[AERO_AXES][AERO_ROTORS], float r[AERO_AXES][AERO_ROTORS])
{
  const float hover = s->p.mass * s->p.gravity / (float)AERO_ROTORS;
  const float come = pick(s->begun, 1.0f, least(1.0f, dt * s->p.wo_turn));
  const float stand = pick(s->begun, 1.0f, least(1.0f, dt * s->p.wo_wind));
  const float lift = s->p.mass * s->now[AERO_WEIGHT][AERO_THRUST] * s->ask[AERO_THRUST]
                     / (float)AERO_ROTORS;
  float       sq[AERO_AXES] = {0.0f, 0.0f, 0.0f};

  for (int i = 0; i < (int)AERO_ROTORS; i++)
  {
    sq[0] += s->p.at_z[i] * s->p.at_z[i];
    sq[1] += s->p.kappa * s->p.kappa;
    sq[2] += s->p.at_x[i] * s->p.at_x[i];
  }
  for (int i = 0; i < (int)AERO_ROTORS; i++)
  {
    const float lever[AERO_AXES] = {-s->p.at_z[i] / most(arms[0], TINY),
                                    s->p.spin[i] * s->p.kappa / most(arms[1], TINY),
                                    s->p.at_x[i] / most(arms[2], TINY)};
    const float raw = in->given[i] / (s->gives[i] * hover);
    const float own = (lift - ((s->p.inertia[0] * s->led[0] * s->p.at_z[i]) / most(sq[0], TINY))
                       + ((s->p.inertia[1] * s->led[1] * s->p.spin[i] * s->p.kappa)
                          / most(sq[1], TINY))
                       + ((s->p.inertia[2] * s->led[2] * s->p.at_x[i]) / most(sq[2], TINY)))
                      / (s->gives[i] * hover);

    for (int a = 0; a < (int)AERO_AXES; a++)
    {
      row[a][i] = raw * lever[a];
      s->whole[a][i] += stand * (row[a][i] - s->whole[a][i]);
      s->rowed[a][i] += come * ((own * lever[a]) - s->rowed[a][i]);
      s->came_to[a][i] += come * (s->rowed[a][i] - s->came_to[a][i]);
      s->rested[a][i] += stand * (s->came_to[a][i] - s->rested[a][i]);
      r[a][i] = s->came_to[a][i] - s->rested[a][i];
    }
  }
}

/** The rates' disturbance about each axis off where it has stood, of the turn `span` the
    thrust the frame hovers on gives: less what the rotors lose to the air along their axis -
    a thrust's root times that speed, the frame's own size: that turn is the air's, and known.
    The disturbance has stood where the observer has it once that has come to it (`sure`): till
    then what it comes through is the observer's own beginning, and no change of the frame's. */
static void left(aero_t *s, const aero_in_t *in, const float *axis, const float *span,
                 float live, float dt, float y[AERO_AXES])
{
  const float stand = pick(s->begun, 1.0f, least(1.0f, dt * s->p.wo_wind));
  const float through = (s->flow[0] * axis[0]) + (s->flow[1] * axis[1]) + (s->flow[2] * axis[2]);
  float       is[AERO_AXES] = {s->turn_hat[0], s->turn_hat[1], s->turn_hat[2]};

  s->sure = live * (s->sure + (least(1.0f, 0.5f * dt * s->p.wo_turn) * (1.0f - s->sure)));
  for (int i = 0; i < (int)AERO_ROTORS; i++)
  {
    const float lost = s->p.inflow * sqrtf(most(in->given[i], 0.0f)) * through;

    is[0] -= lost * s->p.at_z[i] / s->p.inertia[0];
    is[1] += lost * s->p.spin[i] * s->p.kappa / s->p.inertia[1];
    is[2] += lost * s->p.at_x[i] / s->p.inertia[2];
  }
  for (int a = 0; a < (int)AERO_AXES; a++)
  {
    s->lain[a] += (stand + ((1.0f - s->sure) * (1.0f - stand))) * (is[a] - s->lain[a]);
    y[a] = (is[a] - s->lain[a]) / span[a];
  }
}

/** The three `y` laid to the four by the least change that makes them: w = (I + adapt R R')^-1
    y by its cofactors, a rotor's part adapt R' w. */
static void laid(const float r[AERO_AXES][AERO_ROTORS], const float *y, float adapt, float *w)
{
  static const uint8_t NEXT[AERO_AXES] = {1U, 2U, 0U};
  static const uint8_t AFTER[AERO_AXES] = {2U, 0U, 1U};
  float m[AERO_AXES][AERO_AXES];
  float det;

  for (int a = 0; a < (int)AERO_AXES; a++)
  {
    for (int b = 0; b < (int)AERO_AXES; b++)
    {
      m[a][b] = adapt * ((r[a][0] * r[b][0]) + (r[a][1] * r[b][1]) + (r[a][2] * r[b][2])
                         + (r[a][3] * r[b][3]));
    }
    m[a][a] += 1.0f;
  }
  det = (m[0][0] * ((m[1][1] * m[2][2]) - (m[1][2] * m[2][1])))
        - (m[0][1] * ((m[1][0] * m[2][2]) - (m[1][2] * m[2][0])))
        + (m[0][2] * ((m[1][0] * m[2][1]) - (m[1][1] * m[2][0])));
  for (int a = 0; a < (int)AERO_AXES; a++)
  {
    w[a] = 0.0f;
    for (int b = 0; b < (int)AERO_AXES; b++)
    {
      w[a] += ((m[NEXT[b]][NEXT[a]] * m[AFTER[b]][AFTER[a]])
               - (m[NEXT[b]][AFTER[a]] * m[AFTER[b]][NEXT[a]])) * y[b];
    }
    w[a] /= most(det, TINY);
  }
}

/** What the rates' observer holds as its disturbance laid along what it may come of: each
    rotor's share of the thrust its speed gives as laid. The disturbance about each axis (`left`)
    by the reference's rows (`rows`), laid to the four (`laid`) at the rate a wind is told from
    a push by as much as that is by the observer's: a share is the machine's, and a push that
    comes as the thrusts change is no share. What a share takes the disturbance gives up in the
    same pass, as it is and as it has stood, and the speed's push what it takes of the lift, so
    the observers' readings are as they were; a rotor's share held within MARGIN, and none
    learnt on the floor (`live` 0) nor while the thrusts gave an axis its torque short (`held`,
    the pass before): what the reference asks past their reach is not what they gave - a cube of
    snaps, its rotors at their ends, read four as laid 1.06. `in` the reading with the shares on
    it. */
void aero_learn(aero_t *s, const aero_in_t *in, const float *arms, const float *axis,
                float live, float dt)
{
  const float hover = s->p.mass * s->p.gravity / (float)AERO_ROTORS;
  const float rate = live * (1.0f - most(s->held[0], most(s->held[1], s->held[2]))) * dt
                     * (s->p.wo_wind * s->p.wo_wind / most(s->p.wo_turn, TINY)) * s->p.adapt;
  const float span[AERO_AXES] = {most(hover * arms[0] / s->p.inertia[0], TINY),
                                 most(hover * arms[1] / s->p.inertia[1], TINY),
                                 most(hover * arms[2] / s->p.inertia[2], TINY)};
  float       row[AERO_AXES][AERO_ROTORS];
  float       r[AERO_AXES][AERO_ROTORS];
  float       y[AERO_AXES];
  float       w[AERO_AXES];

  rows(s, in, arms, dt, row, r);
  left(s, in, axis, span, live, dt, y);
  laid(r, y, s->p.adapt, w);
  for (int i = 0; i < (int)AERO_ROTORS; i++)
  {
    const float more = rate * ((r[0][i] * w[0]) + (r[1][i] * w[1]) + (r[2][i] * w[2]));
    const float held = least(MARGIN, most(1.0f / MARGIN, s->gives[i] + more));
    const float took = held - s->gives[i];

    for (int a = 0; a < (int)AERO_AXES; a++)
    {
      const float share_mass = most(s->gives[i] * s->p.mass, TINY);

      s->turn_hat[a] -= span[a] * row[a][i] * took;
      s->lain[a] -= span[a] * s->whole[a][i] * took;
      s->push_hat[a] -= axis[a] * in->given[i] * took / share_mass;
      s->air[a] -= axis[a] * in->given[i] * took / share_mass;
    }
    s->gives[i] = held;
  }
}
