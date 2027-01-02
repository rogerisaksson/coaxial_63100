/** thermal_ident.c - Identification: recursive least-squares, covariance judgement and doubt. */
#include "thermal_ident_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#ifdef THERMAL_IDENT_TRACE
#include <stdio.h>
#endif

/** What the scales start out believed to, one sigma each: the air path and
    the spread are the ones a situation or a layout can double, the
    laminate's capacity was measured (49 J/K off a settling) and the
    thermistor's seat comes off the pick and place. */
static const float PRIOR_SIGMA[THERMAL_IDENT_PARAMS] = { 0.5f, 0.2f, 0.5f,
                                                        0.3f, 10.0f };
/* The room's prior is ten kelvin, and it is a weight. */

/** Below what sigma each is STABLE: a tenth of a scale - but 0.15 for the air path, since
    with the room identified beside it one transient leaves the air path known to about
    0.12 (the two share a cooldown's evidence) and a motor that holds a steady current
    after a change has exactly one transient to learn from; at a tenth the rotor page
    never showed STABLE (bench). CONVERGING's are judge's own. */
static const float SIGMA_STABLE[THERMAL_IDENT_PARAMS] = { 0.15f, 0.10f, 0.10f,
                                                         0.10f, 3.0f };

/** Which scales the samples are allowed to move. */
static const bool ONLINE[THERMAL_IDENT_PARAMS] = { true, true, false, false,
                                                  true };

bool thermal_ident_online(thermal_ident_param_t which)
{
  return (which < THERMAL_IDENT_PARAMS) ? ONLINE[which] : false;
}

/** What an innovation is worth against the scales: the measurement noise the
    Kalman step divides by, as a multiple of the thermometers' floor. */
#define IDENT_NOISE_GAIN 3.0f

/** Below this much sensitivity squared a sample carries nothing about the
    scales and is not fed to the filter. */
#define IDENT_EXCITATION_MIN 1.0e-4f

/** The innovation filter: a fifth of the way to each new sample. */
#define IDENT_INNOVATION_FOLLOW 0.2f

/** Samples passed unjudged after the one that ends a blind gap. */
#define IDENT_SETTLE_SAMPLES 2U

/** An innovation beyond this many sigmas of what the scales' own uncertainty
    and the noise predict is not believed to that size: the measurement noise
    is inflated until it is exactly this far out. */
#define IDENT_GATE_SIGMAS 3.0f

/** How far a thermometer must have moved since the seat, as a multiple of
    the noise floor, for the sample to say anything about the scales. */
#define IDENT_STILL_GAIN 3.0f

/** The error is judged against what the thermometer did. */
#define IDENT_MOVE_SHARE 0.05f

/** What the states are: the innovation against the noise floor that says the
    model predicts (the sigmas are SIGMA_CONVERGING and SIGMA_STABLE above,
    one each). */
#define IDENT_RATIO_STABLE     2.0f
#define IDENT_RATIO_UNCERTAIN  3.0f
#define IDENT_STABLE_RUNS      5U

/** `x` within `lo` and `hi`, no number at `lo`. */
static float within(float x, float lo, float hi)
{
  const float low = (x >= lo) ? x : lo;

  return (low > hi) ? hi : low;
}

static void clamp_scales(thermal_ident_t *id)
{
  for (int k = 0; k < THERMAL_IDENT_RECORD; k++)
  {
    id->scale[k] = within(id->scale[k], THERMAL_IDENT_SCALE_MIN, THERMAL_IDENT_SCALE_MAX);
  }
  /* The room is degrees, not a scale, and its own range. */
  id->scale[THERMAL_IDENT_AMBIENT] = within(id->scale[THERMAL_IDENT_AMBIENT], THERMAL_IDENT_AMBIENT_MIN_C,
                                            THERMAL_IDENT_AMBIENT_MAX_C);
}

static void set_covariance(thermal_ident_t *id, float sigma)
{
  (void)memset(id->p, 0, sizeof(id->p));
  for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
  {
    /* The prior's own where a blanket sigma is wider than it; the room is as
       wide as its prior however the scales start. */
    const float s = ((sigma < PRIOR_SIGMA[k]) && (k != (int)THERMAL_IDENT_AMBIENT))
                    ? sigma : PRIOR_SIGMA[k];

    id->p[k][k] = s * s;
  }
}

void thermal_ident_init(thermal_ident_t *id, float ambient_c, float noise_k)
{
  if (id != NULL)
  {
    (void)memset(id, 0, sizeof(*id));
    for (int k = 0; k < THERMAL_IDENT_RECORD; k++)
    {
      id->scale[k] = 1.0f;
    }
    id->scale[THERMAL_IDENT_AMBIENT] = ambient_c;
    clamp_scales(id);
    set_covariance(id, 0.5f);
    id->noise_k = (noise_k > 0.0f) ? noise_k : 0.1f;
    id->innovation_k = id->noise_k;
    id->state = THERMAL_IDENT_UNCERTAIN;
  }
}

float thermal_ident_ambient(const thermal_ident_t *id)
{
  return (id != NULL) ? id->scale[THERMAL_IDENT_AMBIENT] : NAN;
}

/** How much of its prior each scale's sigma is floored at while the model is
    UNCERTAIN - kept free to move, since it is not predicting. */
static const float FLOOR_SHARE[THERMAL_IDENT_PARAMS] = { 0.5f, 0.25f, 0.25f,
                                                        0.25f, 0.5f };

static void update_covariance(thermal_ident_t *id, const float *ph, float denom)
{
  /** The covariance's ceiling on any diagonal: a scale is never less known
      than plus or minus its own size, the room than its prior. */
  static const float VAR_MAX[THERMAL_IDENT_PARAMS] = { 1.0f, 1.0f, 1.0f, 1.0f,
                                                      100.0f };

  for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
  {
    for (int j = 0; j < (int)THERMAL_IDENT_PARAMS; j++)
    {
      id->p[k][j] -= ph[k] * ph[j] / denom;
    }
    if (id->p[k][k] > VAR_MAX[k])
    {
      id->p[k][k] = VAR_MAX[k];
    }
  }
}

/** One recursive least-squares update on one thermometer's innovation. */
static bool update(thermal_ident_t *id, const float *h_all, float innovation)
{
  float excitation = 0.0f;
  float h[THERMAL_IDENT_PARAMS];
  bool fed = false;

  for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
  {
    /* A held scale has no regressor: the filter neither moves it nor learns
       a correlation through it. */
    h[k] = ONLINE[k] ? h_all[k] : 0.0f;
    excitation += h[k] * h[k];
  }
  /* Under IDENT_EXCITATION_MIN nothing about the scales is in it. */
  if (!(excitation < IDENT_EXCITATION_MIN))
  {
    float ph[THERMAL_IDENT_PARAMS];
    const float r = IDENT_NOISE_GAIN * id->noise_k;
    float hph = 0.0f;

    for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
    {
      ph[k] = 0.0f;
      for (int j = 0; j < (int)THERMAL_IDENT_PARAMS; j++)
      {
        ph[k] += id->p[k][j] * h[j];
      }
      hph += h[k] * ph[k];
    }
    /* The gate: an innovation further out than IDENT_GATE_SIGMAS of what the
       covariance and the noise predict has the noise inflated until it sits
       exactly there. */
    const float expected = hph + (r * r);
    const float far = IDENT_GATE_SIGMAS * IDENT_GATE_SIGMAS * expected;
    const float denom = ((innovation * innovation) > far)
                        ? (innovation * innovation / (IDENT_GATE_SIGMAS * IDENT_GATE_SIGMAS)) : expected;

    /* The gain, the move, then the covariance: one Kalman measurement update
       on the scales. */
    for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
    {
      const float gain = ph[k] / denom;

      id->scale[k] += gain * innovation;
    }
    update_covariance(id, ph, denom);
    clamp_scales(id);
    fed = true;
  }
  return fed;
}

/** Whether every online quantity is known to within its own threshold - a
    scale to a fraction, the room to kelvin. */
static bool known(const thermal_ident_t *id, const float *threshold)
{
  bool all = true;

  for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
  {
    if (ONLINE[k]
        && (thermal_ident_sigma(id, (thermal_ident_param_t)k) >= threshold[k]))
    {
      all = false;
      break;
    }
  }
  return all;
}

/** The room is reset when the model stops predicting. */
static void room_reset(thermal_ident_t *id)
{
  const int a = THERMAL_IDENT_AMBIENT;

  for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
  {
    id->p[a][k] = 0.0f;
    id->p[k][a] = 0.0f;
  }
  id->p[a][a] = PRIOR_SIGMA[a] * PRIOR_SIGMA[a];
}

static void floor_uncertain_var(thermal_ident_t *id)
{
  /* Not predicting, so not sure: while the innovation says the model
     is wrong the scales are kept free to move, each online variance
     floored at half its prior. */
  for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
  {
    const float floor_sigma = FLOOR_SHARE[k] * PRIOR_SIGMA[k];
    const float floor_var = floor_sigma * floor_sigma;

    if (ONLINE[k] && (id->p[k][k] < floor_var))
    {
      id->p[k][k] = floor_var;
    }
  }
}

static void judge_uncertain(thermal_ident_t *id, float ratio)
{
  /** Below what sigma each is CONVERGING: three tenths of a scale (SIGMA_STABLE says why the
      air path's STABLE is wider than a tenth). */
  static const float SIGMA_CONVERGING[THERMAL_IDENT_PARAMS] = { 0.30f, 0.30f,
                                                               0.30f, 0.30f,
                                                               6.0f };

  if (known(id, SIGMA_CONVERGING) && (ratio < IDENT_RATIO_UNCERTAIN))
  {
    id->state = THERMAL_IDENT_CONVERGING;
    id->stable_runs = 0U;
  }
  else if (ratio >= IDENT_RATIO_UNCERTAIN)
  {
    floor_uncertain_var(id);
  }
  else
  {
    /* Between the two: uncertain still, the scales as they are. */
  }
}

/** The state after a sample: what the covariance and the innovation say the
    model is worth, and the inflation that lets a model that has just stopped
    predicting move fast again. */
static void judge(thermal_ident_t *id)
{
  const float ratio = id->innovation_k / id->noise_k;

  switch (id->state)
  {
    case THERMAL_IDENT_STABLE:
      if (ratio > IDENT_RATIO_UNCERTAIN)
      {
        /* The situation changed under a model that was trusted: a box, a
           fan, a heat sink, a room. */
        id->state = THERMAL_IDENT_UNCERTAIN;
        id->stable_runs = 0U;
        for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
        {
          const float floor_sigma = FLOOR_SHARE[k] * PRIOR_SIGMA[k];

          id->p[k][k] += floor_sigma * floor_sigma;
        }
        room_reset(id);
      }
      break;

    case THERMAL_IDENT_CONVERGING:
      id->stable_runs = (known(id, SIGMA_STABLE) && (ratio < IDENT_RATIO_STABLE)) ? (id->stable_runs + 1U) : 0U;
      if (ratio > IDENT_RATIO_UNCERTAIN)
      {
        id->state = THERMAL_IDENT_UNCERTAIN;
        room_reset(id);
      }
      else if (id->stable_runs >= IDENT_STABLE_RUNS)
      {
        id->state = THERMAL_IDENT_STABLE;
      }
      else
      {
        /* Not stable for long enough yet. */
      }
      break;

    case THERMAL_IDENT_UNCERTAIN:
    default:
      judge_uncertain(id, ratio);
      break;
  }
}

/* How far any seated thermometer has moved since its seat. */
static float stirred(const thermal_ident_t *id, const float *readings)
{
  float most = 0.0f;

  for (int j = 0; j < 3; j++)
  {
    if (!isnan(readings[j]) && id->seated[j])
    {
      most = fmaxf(most, fabsf(readings[j] - id->seat_reading[j]));
    }
  }
  return most;
}

/* The shadow's reading of each thermometer - the NTC, the MCU's and the
   AFE's dies over their nodes - and its sensitivities to the scales. */
static void predict(const thermal_ident_t *id, const thermal_power_t *p,
                    float *predicted, float h[3][THERMAL_IDENT_PARAMS])
{
  static const thermal_node_t DIES[2] = { THERMAL_MCU, THERMAL_AFE };

  predicted[0] = id->shadow.ntc;
  (void)memcpy(h[0], id->s_ntc, sizeof(h[0]));
  for (int d = 0; d < 2; d++)
  {
    const thermal_node_t node = DIES[d];

    predicted[1 + d] = id->shadow.t[node]
                       + (p->watt[node] * id->shadow.cfg.rth_die[node]);
    for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
    {
      h[1 + d][k] = id->s[k][node];
    }
  }
}

/* One judged sample: each seated thermometer against the shadow, the scales
   updated unless the board is still, the innovation and the state judged.
   True when the scales moved. Judged only where the shadow was seated on
   that thermometer's reading, so the innovation is the reading's change
   over the interval against the model's, not the state's error at the seat. */
static void learn_drift(thermal_ident_t *id, bool still, float worst)
{
  /** The process noise a sample: a random walk of half a percent on a scale -
      a hundred samples without excitation grow a sigma by five percent, no
      more - and 22 mK on the room, a couple of kelvin an hour at thirty-second
      samples, which is what a room does. */
  static const float DRIFT_VAR[THERMAL_IDENT_PARAMS] = { 2.5e-5f, 2.5e-5f,
                                                        2.5e-5f, 2.5e-5f,
                                                        5.0e-4f };

  id->innovation_k += IDENT_INNOVATION_FOLLOW * (worst - id->innovation_k);
  /* The scales may drift between samples: the process noise. */
  for (int k = 0; (k < (int)THERMAL_IDENT_PARAMS) && !still; k++)
  {
    if (ONLINE[k])
    {
      id->p[k][k] += DRIFT_VAR[k];
    }
  }
  judge(id);
}

static bool learn(thermal_ident_t *id, const thermal_power_t *p,
                  const thermal_sense_t *seen)
{
  const float readings[3] = { seen->ntc_c, seen->mcu_c, seen->afe_c };
  bool moved = false;
  bool judged = false;
  float worst = 0.0f;
  float predicted[3];
  float h[3][THERMAL_IDENT_PARAMS];

  /* A still board teaches nothing. */
  const bool still = stirred(id, readings) < (IDENT_STILL_GAIN * id->noise_k);

  predict(id, p, predicted, h);
  for (int j = 0; j < 3; j++)
  {
    if (isnan(readings[j]) || !id->seated[j])
    {
      continue;
    }
    const float e = readings[j] - predicted[j];

    if (!still)
    {
      moved |= update(id, h[j], e);
    }
#ifdef THERMAL_IDENT_TRACE
    /* Host diagnostics only: never in the firmware build. */
    printf("TRACE %d e=%+.3f h=%+.3f %+.3f %+.3f %+.3f  s=%.2f %.2f %.2f %.2f\n",
           j, (double)e, (double)h[j][0], (double)h[j][1], (double)h[j][2],
           (double)h[j][3], (double)id->scale[0], (double)id->scale[1],
           (double)id->scale[2], (double)id->scale[3]);
    fflush(stdout);           /* the C and Python streams interleave */
#endif
    /* The judged error, in the floor's own units: the raw error over one
       plus the share of the movement, floors. */
    const float moved_j = fabsf(readings[j] - id->seat_reading[j]);
    const float allowed = id->noise_k + (IDENT_MOVE_SHARE * moved_j);

    worst = fmaxf(worst, fabsf(e) * id->noise_k / allowed);
    judged = true;
  }

  if (judged)
  {
    learn_drift(id, still, worst);
  }
  if (moved)
  {
    id->updates++;
  }
  return moved;
}

static bool ident_sample_route(thermal_ident_t *id, const thermal_t *th,
                               const thermal_cfg_t *base, const thermal_power_t *p,
                               const thermal_sense_t *seen, float speed, bool any, bool blind)
{
  bool moved = false;

  if (blind)
  {
    /* The sample that ends a blind run seats the shadow and nothing is
       judged from it: the observer has just been pulled onto the
       thermometers from a state ten minutes of the wrong scales made, and
       what it still carries in the nodes they do not reach is the state's
       error. */
    thermal_ident_reseat(id, th, base, p, speed, NULL);
    id->settle_left = IDENT_SETTLE_SAMPLES;
  }
  else if (any && (id->settle_left > 0U)
           && (id->horizon_s >= THERMAL_IDENT_MIN_HORIZON_S))
  {
    id->settle_left--;
    thermal_ident_reseat(id, th, base, p, speed, seen);
  }
  else if (any && (id->horizon_s >= THERMAL_IDENT_MIN_HORIZON_S))
  {
    moved = learn(id, p, seen);
    thermal_ident_reseat(id, th, base, p, speed, seen);
  }
  else if (id->horizon_s >= THERMAL_IDENT_MAX_HORIZON_S)
  {
    thermal_ident_reseat(id, th, base, p, speed, NULL);   /* nothing was read at this seat */
  }
  else
  {
    /* Inside the horizon with nothing to judge: the shadow runs on. */
  }
  return moved;
}

/** A primed filter's step: its shadow `dt_s` on, then what the thermometers read taken in; whether a scale moved. */
static bool ident_stepped(thermal_ident_t *id, const thermal_t *th,
                          const thermal_cfg_t *base, const thermal_power_t *p,
                          const thermal_sense_t *seen, float speed, float dt_s)
{
  thermal_ident_advance(id, base, p, speed, dt_s);
  id->horizon_s += dt_s;
  id->since_sample_s += dt_s;

  const bool any = !isnan(seen->ntc_c) || !isnan(seen->mcu_c)
                   || !isnan(seen->afe_c);
  /* Blind is measured from the last reading, not the last seat: the shadow
     is re-seated at THERMAL_IDENT_MAX_HORIZON_S whether or not anything was
     read, and a ten-minute run ends exactly there. */
  const bool blind = any && (id->since_sample_s > THERMAL_IDENT_BLIND_S);

  id->since_sample_s = any ? 0.0f : id->since_sample_s;
  return ident_sample_route(id, th, base, p, seen, speed, any, blind);
}

bool thermal_ident_step(thermal_ident_t *id, const thermal_t *th,
                        const thermal_cfg_t *base, const thermal_power_t *p,
                        const thermal_load_t *load,
                        const thermal_sense_t *seen, float dt_s)
{
  const bool given = (id != NULL) && (th != NULL) && (base != NULL) && (p != NULL)
                     && (seen != NULL) && (dt_s > 0.0f) && (isfinite(dt_s) != 0);
  const float speed = (given && (load != NULL)) ? thermal_air_rpm(base, load) : 0.0f;
  bool moved = false;

  if (!given)
  {
    /* Nothing to learn from. */
  }
  else if (id->primed)
  {
    moved = ident_stepped(id, th, base, p, seen, speed, dt_s);
  }
  else
  {
    thermal_ident_reseat(id, th, base, p, speed, seen);
    id->primed = true;
  }
  return moved;
}

float thermal_ident_sigma(const thermal_ident_t *id,
                          thermal_ident_param_t which)
{
  float sigma = NAN;

  if ((id != NULL) && (which < THERMAL_IDENT_PARAMS))
  {
    const float var = id->p[which][which];

    sigma = (var > 0.0f) ? sqrtf(var) : 0.0f;
  }
  return sigma;
}

static float unit(float x)
{
  return (x < 0.0f) ? 0.0f : ((x > 1.0f) ? 1.0f : x);
}

float thermal_ident_doubt(const thermal_ident_t *id)
{
  /* The innovation, normalised: none at the thermometers' floor, all of it
     at the ratio that says UNCERTAIN - the same three floors the state is
     judged on, so the two agree about what "not predicting" means. */
  const float ratio = (id != NULL) ? (id->innovation_k / id->noise_k) : IDENT_RATIO_UNCERTAIN;
  const int params = (id != NULL) ? (int)THERMAL_IDENT_PARAMS : 0;
  float doubt = (id != NULL) ? unit((ratio - 1.0f) / (IDENT_RATIO_UNCERTAIN - 1.0f)) : 1.0f;

  /* The covariance, the same way: each online quantity's sigma from
     where STABLE calls it known (none) up to its prior (all). */
  for (int k = 0; k < params; k++)
  {
    if (ONLINE[k])
    {
      const float sigma = thermal_ident_sigma(id, (thermal_ident_param_t)k);
      const float span = PRIOR_SIGMA[k] - SIGMA_STABLE[k];
      const float u = unit((sigma - SIGMA_STABLE[k]) / span);

      doubt = (u > doubt) ? u : doubt;
    }
  }
  return doubt;
}

float thermal_ident_margin(const thermal_ident_t *id, float floor)
{
  /* The policy, continuous: the spans to the ceilings multiplied by a number
     that is the floor while the model is doubted whole and one when it is
     doubted not at all, and the evidence between. */
  const float f = unit(floor);

  return f + (1.0f - f) * (1.0f - thermal_ident_doubt(id));
}
