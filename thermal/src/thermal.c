/** thermal.c - Thermal observer: integrate the network, correct from thermometers. */
#include "thermal.h"
#include "board_units.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/** Longest step the integration is allowed to take, seconds. */
#define THERMAL_DT_MAX 2.0f

/** The longest slice one Euler step takes, seconds. */
#define THERMAL_DT_SLICE 0.25f

/** How hard the sensors pull the model per second, 1/s. */
#define THERMAL_ANCHOR_HZ 0.05f

/** The longest gap since the last sample over which an NTC miss is still
    read as the V patch's: three 30 s intervals. */
#define THERMAL_NTC_INVERT_MAX_S 90.0f

/** How close to the V patch the element, read or modelled, counts as held at
    it, kelvin. */
#define THERMAL_NTC_AT_LEG_K 2.0f

/** The 20 C room the board's radiation fit used, K, and the 300 K reference
    bracket for stator-to-board radiation, C. */
#define THERMAL_FIT_ROOM_K 293.15f
#define THERMAL_RAD_REF_C  26.85f

static const thermal_edge_t THERMAL_EDGE_ENDS[THERMAL_EDGES] =
{
  /* 0..9  each source into the laminate under it */
  { THERMAL_DRIVER_U,   THERMAL_PATCH_U },
  { THERMAL_DRIVER_V,   THERMAL_PATCH_V },
  { THERMAL_DRIVER_W,   THERMAL_PATCH_W },
  { THERMAL_PHASE_U,    THERMAL_PATCH_U },
  { THERMAL_PHASE_V,    THERMAL_PATCH_V },
  { THERMAL_PHASE_W,    THERMAL_PATCH_W },
  { THERMAL_MCU,        THERMAL_BOARD },
  { THERMAL_REGULATORS, THERMAL_PATCH_LEFT },
  { THERMAL_AFE,        THERMAL_PATCH_BOTTOM },
  { THERMAL_HOTSWAP,    THERMAL_PATCH_RIGHT },
  /* 10..21 the laminate's own graph: every pair of patches that share a
     boundary, in-plane */
  { THERMAL_PATCH_U,     THERMAL_PATCH_V },
  { THERMAL_PATCH_V,     THERMAL_PATCH_W },
  { THERMAL_PATCH_U,     THERMAL_PATCH_LEFT },
  { THERMAL_PATCH_W,     THERMAL_PATCH_RIGHT },
  { THERMAL_PATCH_LEFT,  THERMAL_BOARD },
  { THERMAL_BOARD,       THERMAL_PATCH_RIGHT },
  { THERMAL_PATCH_LEFT,  THERMAL_PATCH_BOTTOM },
  { THERMAL_BOARD,       THERMAL_PATCH_BOTTOM },
  { THERMAL_PATCH_RIGHT, THERMAL_PATCH_BOTTOM },
  { THERMAL_PATCH_V,     THERMAL_BOARD },
  { THERMAL_PATCH_U,     THERMAL_BOARD },
  { THERMAL_PATCH_W,     THERMAL_BOARD },
  /* 22..23  the motor */
  { THERMAL_WINDING,     THERMAL_STATOR },
  { THERMAL_STATOR,      THERMAL_ROTOR },
  /* 24..29 the mount: the stator's back into the rim patches through the
     standoffs, open on a bench */
  { THERMAL_STATOR,      THERMAL_PATCH_U },
  { THERMAL_STATOR,      THERMAL_PATCH_V },
  { THERMAL_STATOR,      THERMAL_PATCH_W },
  { THERMAL_STATOR,      THERMAL_PATCH_LEFT },
  { THERMAL_STATOR,      THERMAL_PATCH_BOTTOM },
  { THERMAL_STATOR,      THERMAL_PATCH_RIGHT },
};

thermal_edge_t thermal_edge(int e)
{
  if ((e < 0) || (e >= THERMAL_EDGES))
  {
    const thermal_edge_t none = { (uint8_t)THERMAL_NODES,
                                  (uint8_t)THERMAL_NODES };

    return none;
  }
  return THERMAL_EDGE_ENDS[e];
}

int thermal_sink_edge(thermal_node_t node)
{
  switch (node)
  {
    case THERMAL_DRIVER_U:   return 0;
    case THERMAL_DRIVER_V:   return 1;
    case THERMAL_DRIVER_W:   return 2;
    case THERMAL_PHASE_U:    return 3;
    case THERMAL_PHASE_V:    return 4;
    case THERMAL_PHASE_W:    return 5;
    case THERMAL_MCU:        return 6;
    case THERMAL_REGULATORS: return 7;
    case THERMAL_AFE:        return 8;
    case THERMAL_HOTSWAP:    return 9;
    case THERMAL_WINDING:    return THERMAL_EDGE_WINDING_STATOR;
    case THERMAL_STATOR:     return THERMAL_EDGE_STATOR_ROTOR;
    default:                 return -1;     /* the laminate and the rotor: air */
  }
}

float thermal_board_to_ambient_at(const thermal_cfg_t *cfg, float rise_k)
{
  if (cfg == NULL)
  {
    return 0.0f;
  }

  const float cal = cfg->board_cal_rise_k;

  if (!(cal > 0.0f) || !(rise_k > cal))
  {
    return cfg->board_to_ambient;
  }

  /* Convection, as the fourth root of the rise. */
  const float conv = sqrtf(sqrtf(rise_k / cal));

  /* Radiation, exactly. */
  const float t0 = THERMAL_FIT_ROOM_K;
  const float now = t0 + rise_k;
  const float was = t0 + cal;
  const float rad = ((now * now + t0 * t0) * (now + t0))
                    / ((was * was + t0 * t0) * (was + t0));

  float share = cfg->board_rad_share;

  if (share < 0.0f)
  {
    share = 0.0f;
  }
  if (share > 1.0f)
  {
    share = 1.0f;
  }
  /* The two carry in parallel, so their conductances add. */
  const float better = (1.0f - share) * conv + share * rad;

  return (better > 0.0f) ? (cfg->board_to_ambient / better)
                         : cfg->board_to_ambient;
}

float thermal_to_ambient_at(const thermal_cfg_t *cfg, thermal_node_t node,
                            float rise_k, float speed_rpm)
{
  if ((cfg == NULL) || (node >= THERMAL_NODES))
  {
    return 0.0f;
  }
  const thermal_node_cfg_t *n = &cfg->node[node];
  float r = n->to_ambient;

  if (!(r > 0.0f))
  {
    return 0.0f;
  }
  /* A patch carries the bulk's law - the same fourth root and the same
     bracket, at its own rise - scaled to its share of the face. */
  if (n->area_share > 0.0f)
  {
    const float bulk = thermal_board_to_ambient_at(cfg, rise_k);

    r = (cfg->board_to_ambient > 0.0f)
        ? (r * bulk / cfg->board_to_ambient) : r;
  }
  /* Forced convection with the rotor's speed: `Nu ~ Re^1/2`, so the air path
     improves with the square root of the speed. */
  if ((n->forced > 0.0f) && (speed_rpm > 0.0f))
  {
    r /= (1.0f + n->forced * sqrtf(speed_rpm / 1000.0f));
  }
  return r;
}

/** The bracket radiation carries with, `(T^2 + T0^2)(T + T0)`, kelvin. */
static float rad_bracket(float a_c, float b_c)
{
  const float a = a_c + KELVIN_AT_ZERO_C;
  const float b = b_c + KELVIN_AT_ZERO_C;

  return (a * a + b * b) * (a + b);
}

/** Net watts into every node at the present temperatures: what it makes,
    plus what flows in over the edges, less what it sheds to the air. */
static void net_flows(const thermal_t *th, const thermal_power_t *p,
                      float speed_rpm, float *net);

void thermal_net_flows(const thermal_t *th, const thermal_power_t *p,
                       float speed_rpm, float *net)
{
  if ((th != NULL) && (p != NULL) && (net != NULL))
  {
    net_flows(th, p, speed_rpm, net);
  }
}

static void net_flows(const thermal_t *th, const thermal_power_t *p,
                      float speed_rpm, float *net)
{
  const thermal_cfg_t *cfg = &th->cfg;

  for (int i = 0; i < THERMAL_NODES; i++)
  {
    net[i] = p->watt[i];
  }
  for (int e = 0; e < THERMAL_EDGES; e++)
  {
    const float r = cfg->r_edge[e];

    if (r > 0.0f)
    {
      const int a = THERMAL_EDGE_ENDS[e].a;
      const int b = THERMAL_EDGE_ENDS[e].b;
      const float flow = (th->t[a] - th->t[b]) / r;

      net[a] -= flow;
      net[b] += flow;
    }
  }
  /* The faces: each patch against the stator's back by its share, the
     bracket at the figure's room. */
  if (cfg->rad_board_stator > 0.0f)
  {
    const float at_room = rad_bracket(THERMAL_RAD_REF_C, THERMAL_RAD_REF_C);

    for (int i = 0; i < THERMAL_NODES; i++)
    {
      const float share = cfg->node[i].area_share;

      if (share > 0.0f)
      {
        const float g = cfg->rad_board_stator * share
                        * rad_bracket(th->t[i], th->t[THERMAL_STATOR])
                        / at_room;
        const float flow = g * (th->t[i] - th->t[THERMAL_STATOR]);

        net[i] -= flow;
        net[THERMAL_STATOR] += flow;
      }
    }
  }
  for (int i = 0; i < THERMAL_NODES; i++)
  {
    const float rise = th->t[i] - th->ambient;
    const float away = thermal_to_ambient_at(cfg, (thermal_node_t)i, rise,
                                             speed_rpm);

    if (away > 0.0f)
    {
      net[i] -= rise / away;
    }
  }
}

bool thermal_set_node(thermal_t *th, thermal_node_t node,
                      float k_per_w, float capacity)
{
  if ((th == NULL) || (node >= THERMAL_NODES)
      || !(k_per_w > 0.0f) || !(capacity > 0.0f))
  {
    return false;
  }
  const int edge = thermal_sink_edge(node);

  if (edge >= 0)
  {
    th->cfg.r_edge[edge] = k_per_w;
  }
  else
  {
    th->cfg.node[node].to_ambient = k_per_w;
  }
  th->cfg.node[node].capacity = capacity;
  return true;
}

bool thermal_set_edge(thermal_t *th, int edge, float k_per_w)
{
  if ((th == NULL) || (edge < 0) || (edge >= THERMAL_EDGES)
      || !(k_per_w >= 0.0f))
  {
    return false;
  }
  th->cfg.r_edge[edge] = k_per_w;
  return true;
}

bool thermal_set_board(thermal_t *th, float to_ambient, float capacity)
{
  if ((th == NULL) || !(to_ambient > 0.0f) || !(capacity > 0.0f))
  {
    return false;
  }
  th->cfg.board_to_ambient = to_ambient;
  /* Shared out by area, so the bulk's two numbers stay the bulk's. */
  for (int i = 0; i < THERMAL_NODES; i++)
  {
    thermal_node_cfg_t *n = &th->cfg.node[i];

    if (n->area_share > 0.0f)
    {
      n->to_ambient = to_ambient / n->area_share;
      n->capacity   = capacity * n->area_share;
    }
  }
  return true;
}

void thermal_init(thermal_t *th, const thermal_cfg_t *cfg, float celsius)
{
  if (th == NULL)
  {
    return;
  }
  memset(th, 0, sizeof(*th));
  if (cfg != NULL)
  {
    th->cfg = *cfg;
  }
  else
  {
    thermal_defaults(&th->cfg);
  }
  for (int i = 0; i < THERMAL_NODES; i++)
  {
    th->t[i] = celsius;
  }
  th->ambient = celsius;
  th->ntc = celsius;
}

/** Where the thermistor's element is heading: the weighted average of its
    two patches, `f` clamped to [0, 1] - a record is a bench's. */
static float ntc_target(const thermal_t *th)
{
  const float centre = th->t[THERMAL_BOARD];
  const float leg = th->t[THERMAL_NTC_PATCH];
  float f = th->cfg.ntc_sees;

  if (f < 0.0f)
  {
    f = 0.0f;
  }
  if (f > 1.0f)
  {
    f = 1.0f;
  }
  return centre + f * (leg - centre);
}

float thermal_expected_ntc(const thermal_t *th)
{
  if (th == NULL)
  {
    return NAN;
  }
  return (th->cfg.ntc_tau_s > 0.0f) ? th->ntc : ntc_target(th);
}

/** Pull one node to its die; the patch under it that implies, the node
    being patch + P * R. */
static float anchor_die(thermal_t *th, thermal_node_t node, float seen,
                        const thermal_power_t *p, float k, float rate)
{
  const thermal_node_cfg_t *n = &th->cfg.node[node];
  const int edge = thermal_sink_edge(node);
  /* The die reads the junction; the node is the package. */
  const float at = seen - p->watt[node] * n->rth_die;

  th->t[node] += k * (at - th->t[node]);
  if (edge < 0)
  {
    return at;
  }
  /* The node lags its patch. */
  const float r = th->cfg.r_edge[edge];

  return at - p->watt[node] * r + n->capacity * r * rate;
}

/** The patch a source sheds into, or the node itself. */
static thermal_node_t patch_under(thermal_node_t node)
{
  const int edge = thermal_sink_edge(node);

  return (edge >= 0) ? (thermal_node_t)THERMAL_EDGE_ENDS[edge].b : node;
}

/** One Euler slice over the whole graph. */
static void integrate(thermal_t *th, const thermal_power_t *p,
                      float speed_rpm, float dt_s)
{
  float net[THERMAL_NODES];

  net_flows(th, p, speed_rpm, net);
  for (int i = 0; i < THERMAL_NODES; i++)
  {
    const float c = th->cfg.node[i].capacity;

    if (c > 0.0f)
    {
      th->t[i] += net[i] * dt_s / c;
    }
  }
}

/** What the sensors say, folded in: each die corrects its node and the patch
    under it, the thermistor the V leg's patch; then ambient. */
/* The thermistor with dies answering: its miss moves the patch it sits on,
   through the share it sees and its lag, and the other legs with it. */
static void anchor_ntc(thermal_t *th, const thermal_sense_t *seen, float k,
                       float since_s, const bool *held)
{
  /* The thermistor is compared with the element as modelled, not with
     the average it is heading for. */
  const float miss = seen->ntc_c - th->ntc;
  const float leg = th->t[THERMAL_NTC_PATCH];
  const float centre = th->t[THERMAL_BOARD];
  /* At the leg the miss is the leg's patch's, one for one; between the
     patches, the share the V patch shows through. Within a band of the leg
     counts as at it: a hair under, the free gain overshot twelvefold every
     third sample. */
  const bool at_leg = (leg >= centre)
                      && ((seen->ntc_c >= leg - THERMAL_NTC_AT_LEG_K)
                          || (th->ntc >= leg - THERMAL_NTC_AT_LEG_K));
  /* Only a miss that grew over one interval is the patch's. */
  const bool fresh = since_s <= THERMAL_NTC_INVERT_MAX_S;
  /* Through the lag as well as the share. */
  float lag_gain = 1.0f;

  if ((th->cfg.ntc_tau_s > 0.0f) && (since_s > 0.0f))
  {
    lag_gain = 0.5f * th->cfg.ntc_tau_s / since_s;
    lag_gain = (lag_gain < 1.0f) ? 1.0f : (lag_gain > 8.0f) ? 8.0f : lag_gain;
  }
  const float through = at_leg ? 1.0f
                        : (fresh ? (lag_gain / th->cfg.ntc_sees) : 0.0f);
  const float move = k * miss * through;

  th->ntc += k * miss;
  /* The three legs are one layout, mirrored. */
  th->t[THERMAL_NTC_PATCH] += move;
  for (int leg_i = 0; leg_i < 3; leg_i++)
  {
    const thermal_node_t other = THERMAL_PATCH(leg_i);

    if ((other != THERMAL_NTC_PATCH) && !held[other])
    {
      th->t[other] += move;
    }
  }
}

/* No die answered: the thermistor moves the whole laminate. */
static void anchor_ntc_alone(thermal_t *th, const thermal_sense_t *seen, float k)
{
  /* Degraded: no die answered, so the V patch's rise cannot be separated
     from the centre's. */
  const float miss = seen->ntc_c - th->ntc;

  th->ntc += k * miss;
  for (int i = 0; i < (int)THERMAL_WINDING; i++)
  {
    if (th->cfg.node[i].capacity > 0.0f)
    {
      th->t[i] += k * miss;
    }
  }
  th->settled = false;
}

static void anchor(thermal_t *th, const thermal_power_t *p,
                   const thermal_sense_t *seen, float speed_rpm,
                   float since_s)
{
  static const thermal_node_t DIES[2] = { THERMAL_AFE, THERMAL_MCU };
  const float readings[2] = { seen->afe_c, seen->mcu_c };
  const float k = 1.0f - expf(-THERMAL_ANCHOR_HZ * since_s);
  int dies = 0;
  float common = 0.0f;
  bool held[THERMAL_NODES];
  float net[THERMAL_NODES];

  memset(held, 0, sizeof(held));
  net_flows(th, p, speed_rpm, net);      /* the dies' nodes' own rates */
  for (int d = 0; d < 2; d++)
  {
    const thermal_node_t die = DIES[d];

    if (isnan(readings[d]))
    {
      continue;
    }
    const float cap = th->cfg.node[die].capacity;
    const float rate = (cap > 0.0f) ? (net[die] / cap) : 0.0f;
    const float implied = anchor_die(th, die, readings[d], p, k, rate);
    const thermal_node_t patch = patch_under(die);

    common += implied - th->t[patch];
    th->t[patch] += k * (implied - th->t[patch]);
    held[die] = true;
    held[patch] = true;
    dies++;
  }
  if (dies == 0)
  {
    if (!isnan(seen->ntc_c))
    {
      anchor_ntc_alone(th, seen, k);
    }
    return;
  }
  /* The rest of the laminate moves with the dies. */
  common /= (float)dies;
  for (int i = 0; i < (int)THERMAL_WINDING; i++)
  {
    if (!held[i] && (th->cfg.node[i].capacity > 0.0f))
    {
      th->t[i] += k * common;
    }
  }
  /* Settled is about the laminate; the room is not estimated here. */
  th->settled = true;
  if (!isnan(seen->ntc_c) && (th->cfg.ntc_sees > 0.01f))
  {
    anchor_ntc(th, seen, k, since_s, held);
  }
}

float thermal_air_rpm(const thermal_cfg_t *cfg, const thermal_load_t *load)
{
  const float wash = cfg->wash_m_s_per_krpm;
  const float flown = (wash > 0.0f) ? (1000.0f * fmaxf(load->airspeed_m_s, 0.0f) / wash) : 0.0f;

  return sqrtf((load->speed_rpm * load->speed_rpm) + (flown * flown));
}

void thermal_step(thermal_t *th, const thermal_power_t *p,
                  const thermal_sense_t *seen, const thermal_load_t *load,
                  float dt_s)
{
  if ((th == NULL) || (p == NULL) || (seen == NULL) || !(dt_s > 0.0f))
  {
    return;
  }
  if (dt_s > THERMAL_DT_MAX)
  {
    dt_s = THERMAL_DT_MAX;
  }
  const float speed = (load != NULL) ? thermal_air_rpm(&th->cfg, load) : 0.0f;

  th->speed_rpm = speed;

  /* Sub-stepped. */
  float left = dt_s;

  while (left > 0.0f)
  {
    const float slice = (left > THERMAL_DT_SLICE) ? THERMAL_DT_SLICE : left;

    integrate(th, p, speed, slice);
    left -= slice;
  }

  th->since_seen_s += dt_s;
  if (!isnan(seen->ntc_c) || !isnan(seen->afe_c) || !isnan(seen->mcu_c))
  {
    anchor(th, p, seen, speed, th->since_seen_s);
    th->since_seen_s = 0.0f;
  }

  (void)thermal_ntc_follow(th, dt_s);

  th->steps++;
}

int thermal_ntc_follow(thermal_t *th, float dt_s)
{
  if (th == NULL)
  {
    return -1;
  }

  /* The thermistor follows, it does not jump. */
  if ((th->cfg.ntc_tau_s > 0.0f) && (dt_s > 0.0f))
  {
    const float share = fminf(dt_s / th->cfg.ntc_tau_s, 1.0f);

    th->ntc += (ntc_target(th) - th->ntc) * share;
  }
  else if (!(th->cfg.ntc_tau_s > 0.0f))
  {
    th->ntc = ntc_target(th);
  }

  /* Never outside the pair: a passive element between two nodes, whatever
     its lag (docs/papers, 2.3). */
  const float centre = th->t[THERMAL_BOARD];
  const float leg = th->t[THERMAL_NTC_PATCH];
  const thermal_node_t low_at = (centre < leg) ? THERMAL_BOARD
                                               : THERMAL_NTC_PATCH;
  const thermal_node_t high_at = (centre < leg) ? THERMAL_NTC_PATCH
                                                : THERMAL_BOARD;

  if (th->ntc < th->t[low_at])
  {
    th->ntc = th->t[low_at];
    return (int)low_at;
  }
  if (th->ntc > th->t[high_at])
  {
    th->ntc = th->t[high_at];
    return (int)high_at;
  }
  return -1;
}
