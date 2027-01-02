/** thermal_ident_shadow.c - Open-loop shadow model and finite-difference sensitivities. */
#include "thermal_ident_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/** `out` = `base` with `scale` applied - the same rule for the observer's
    configuration and for the probes the sensitivities are taken with. */
static void apply(const float *scale, const thermal_cfg_t *base,
                  thermal_cfg_t *out)
{
  *out = *base;
  out->board_to_ambient = base->board_to_ambient * scale[THERMAL_IDENT_AIR];
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    if (out->area_share[i] > 0.0f)
    {
      out->to_ambient[i] = base->to_ambient[i] * scale[THERMAL_IDENT_AIR];
      out->capacity[i] = base->capacity[i] * scale[THERMAL_IDENT_CAPACITY];
    }
  }
  /* The sources' edges into their patches: the first ten of the table. */
  for (int e = 0; e < 10; e++)
  {
    out->r_edge[e] = base->r_edge[e] * scale[THERMAL_IDENT_SPREAD];
  }
  out->ntc_sees = base->ntc_sees * scale[THERMAL_IDENT_NTC];
}

void thermal_ident_apply(const thermal_ident_t *id, const thermal_cfg_t *base,
                         thermal_cfg_t *out)
{
  if ((id != NULL) && (base != NULL) && (out != NULL))
  {
    apply(id->scale, base, out);
  }
}

/** The rate of every node, K/s, at a state and configuration: the net flows
    over the capacities. */
static void rates(const thermal_t *th, const thermal_power_t *p,
                  float speed_rpm, float *out)
{
  float net[THERMAL_NODES];

  thermal_net_flows(th, p, speed_rpm, net);
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    const float c = th->cfg.capacity[i];

    out[i] = (c > 0.0f) ? (net[i] / c) : 0.0f;
  }
}

/** dS_k/dt: J S_k, the probe scaled to IDENT_EPS_T at S_k's largest
    component so the flows stay linear, plus df/ds_k - the room nudged
    half a kelvin, a scale by a fraction. `f0` is the shadow's rates. */
static void sensitivity_rate(thermal_ident_t *id,
                             const thermal_cfg_t *base,
                             const thermal_power_t *p, float speed_rpm,
                             const float *f0, int k, float *ds)
{
  thermal_t *pr = &id->probe;
  float f1[THERMAL_NODES];
  float largest = 0.0f;

  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    largest = fmaxf(largest, fabsf(id->s[k][i]));
  }
  const float eps = (largest > 1.0e-6f) ? (IDENT_EPS_T / largest) : 1.0f;

  *pr = id->shadow;
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    pr->t[i] += eps * id->s[k][i];
  }
  rates(pr, p, speed_rpm, f1);
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    ds[i] = (f1[i] - f0[i]) / eps;
  }

  float step;

  *pr = id->shadow;
  if (k == (int)THERMAL_IDENT_AMBIENT)
  {
    pr->ambient += IDENT_EPS_AMB;
    step = IDENT_EPS_AMB;
  }
  else
  {
    float nudged[THERMAL_IDENT_PARAMS];

    (void)memcpy(nudged, id->scale, sizeof(nudged));
    nudged[k] *= (1.0f + IDENT_EPS_S);
    apply(nudged, base, &pr->cfg);
    step = IDENT_EPS_S * id->scale[k];
  }
  rates(pr, p, speed_rpm, f1);
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    ds[i] += (f1[i] - f0[i]) / step;
  }
}

/** The shadow's thermistor and its sensitivities: the element follows the
    weighted average at the laminate's lag, and for the NTC scale the
    target itself moves. Held at a patch (the observer's own rule, bound
    included), the element reads that patch and so does its sensitivity. */
static void follow_ntc(thermal_ident_t *id, float dt_s)
{
  thermal_t *sh = &id->shadow;
  const float tau = sh->cfg.ntc_tau_s;
  const float share = (tau > 0.0f) ? fminf(dt_s / tau, 1.0f) : 1.0f;
  const float f = fminf(fmaxf(sh->cfg.ntc_sees, 0.0f), 1.0f);
  const int held = thermal_ntc_follow(sh, dt_s);

  for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
  {
    if (held >= 0)
    {
      id->s_ntc[k] = id->s[k][held];
      continue;
    }
    float target = ((1.0f - f) * id->s[k][THERMAL_BOARD])
                   + (f * id->s[k][THERMAL_NTC_PATCH]);

    if ((k == (int)THERMAL_IDENT_NTC) && (id->scale[k] > 0.0f))
    {
      target += (f / id->scale[k])
                * (sh->t[THERMAL_NTC_PATCH] - sh->t[THERMAL_BOARD]);
    }
    id->s_ntc[k] += (target - id->s_ntc[k]) * share;
  }
}

/** One slice of the shadow and its sensitivities. */
static void propagate(thermal_ident_t *id, const thermal_cfg_t *base,
                      const thermal_power_t *p, float speed_rpm, float dt_s)
{
  float f0[THERMAL_NODES];

  rates(&id->shadow, p, speed_rpm, f0);
  for (int k = 0; k < (int)THERMAL_IDENT_PARAMS; k++)
  {
    float ds[THERMAL_NODES];

    sensitivity_rate(id, base, p, speed_rpm, f0, k, ds);
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      id->s[k][i] += ds[i] * dt_s;
    }
  }
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    id->shadow.t[i] += f0[i] * dt_s;
  }
  follow_ntc(id, dt_s);
}

/** The shadow's thermistor seated on its reading, where it has one. */
static void seat_ntc(thermal_ident_t *id, float ntc_c)
{
  if (!isnan(ntc_c))
  {
    id->shadow.ntc = ntc_c;
    id->seated[0] = true;
    id->seat_reading[0] = ntc_c;
  }
}

/** Die `node`, the seat `seat`'s, and the patch under it seated on its reading, where it has one; `rate` its own K/s. */
static void seat_die(thermal_ident_t *id, const thermal_cfg_t *base, const thermal_power_t *p, thermal_node_t node,
                     int seat, float reading, float rate)
{
  thermal_t *sh = &id->shadow;
  const bool read = !isnan(reading);
  const int edge = thermal_sink_edge(node);
  const float at = reading - (p->watt[node] * sh->cfg.rth_die[node]);

  if (read)
  {
    sh->t[node] = at;
    id->seated[seat] = true;
    id->seat_reading[seat] = reading;
  }
  if (read && (edge >= 0))
  {
    const thermal_node_t patch = (thermal_node_t)thermal_edge(edge).b;
    /* The observer's own algebra for the patch under a die, lag term
       included: node - P R + C R dT/dt (thermal.c, anchor_die). */
    const float per_r = -p->watt[node] + (sh->cfg.capacity[node] * rate);

    sh->t[patch] = at + (per_r * sh->cfg.r_edge[edge]);
    /* The seat itself depends on the spread: the patch is placed the die's
       watts through a scaled edge below the node, so a sample judged from
       here already owes that much to the scale. */
    id->s[THERMAL_IDENT_SPREAD][patch] = per_r * base->r_edge[edge];
  }
}

/** Seat the shadow on the observer and forget the sensitivities: the next
    innovation is a prediction error from here. */
void thermal_ident_reseat(thermal_ident_t *id, const thermal_t *th,
                          const thermal_cfg_t *base, const thermal_power_t *p,
                          float speed_rpm, const thermal_sense_t *seen)
{
  float f0[THERMAL_NODES];

  id->shadow = *th;
  id->shadow.ambient = id->scale[THERMAL_IDENT_AMBIENT];   /* the room as identified */
  apply(id->scale, base, &id->shadow.cfg);
  rates(&id->shadow, p, speed_rpm, f0);   /* the nodes' own K/s here */
  (void)memset(id->s, 0, sizeof(id->s));
  (void)memset(id->s_ntc, 0, sizeof(id->s_ntc));
  id->horizon_s = 0.0f;
  for (int j = 0; j < 3; j++)
  {
    id->seated[j] = false;
  }
  if ((seen != NULL) && (p != NULL))
  {
    /* the seats' order: the thermistor's, the MCU's die's, the front end's */
    seat_ntc(id, seen->ntc_c);
    seat_die(id, base, p, THERMAL_MCU, 1, seen->mcu_c, f0[THERMAL_MCU]);
    seat_die(id, base, p, THERMAL_AFE, 2, seen->afe_c, f0[THERMAL_AFE]);
  }
}

/* The shadow forward over dt_s, in the core's own slices. */
void thermal_ident_advance(thermal_ident_t *id, const thermal_cfg_t *base,
                           const thermal_power_t *p, float speed_rpm,
                           float dt_s)
{
  if ((dt_s > 0.0f) && (isfinite(dt_s) != 0))
  {
    /* Sliced till none of the step is left, capped at one horizon to bound loop iterations. */
    const double cap = (double)THERMAL_IDENT_MAX_HORIZON_S;
    double left = ((double)dt_s > cap) ? cap : (double)dt_s;
    bool more = true;

    while (more)
    {
      const double step = (left > (double)IDENT_DT_SLICE) ? (double)IDENT_DT_SLICE : left;
      const double rest = left - step;

      propagate(id, base, p, speed_rpm, (float)step);
      more = (rest < left) && (rest > 0.0);
      left = rest;
    }
  }
}
