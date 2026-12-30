/** thermal.c - Thermal observer: integrate the network, correct from thermometers. */
#include "thermal.h"
#include "board_units.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/** A thermistor that sees less of its patch than this share says nothing of it: the share divides its reading. */
#define NTC_SEES_LEAST 0.01f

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
  thermal_edge_t ends;

  if ((e >= 0) && (e < THERMAL_EDGES))
  {
    ends = THERMAL_EDGE_ENDS[e];
  }
  else
  {
    const thermal_edge_t none = { (uint8_t)THERMAL_NODES, (uint8_t)THERMAL_NODES };

    ends = none;
  }
  return ends;
}

int thermal_sink_edge(thermal_node_t node)
{
  int edge;

  switch (node)
  {
    case THERMAL_DRIVER_U:   edge = 0; break;
    case THERMAL_DRIVER_V:   edge = 1; break;
    case THERMAL_DRIVER_W:   edge = 2; break;
    case THERMAL_PHASE_U:    edge = 3; break;
    case THERMAL_PHASE_V:    edge = 4; break;
    case THERMAL_PHASE_W:    edge = 5; break;
    case THERMAL_MCU:        edge = 6; break;
    case THERMAL_REGULATORS: edge = 7; break;
    case THERMAL_AFE:        edge = 8; break;
    case THERMAL_HOTSWAP:    edge = 9; break;
    case THERMAL_WINDING:    edge = THERMAL_EDGE_WINDING_STATOR; break;
    case THERMAL_STATOR:     edge = THERMAL_EDGE_STATOR_ROTOR; break;
    default:                 edge = -1; break;     /* the laminate and the rotor: air */
  }
  return edge;
}

float thermal_board_to_ambient_at(const thermal_cfg_t *cfg, float rise_k)
{
  const float cal = (cfg != NULL) ? cfg->board_cal_rise_k : 0.0f;
  float r = (cfg != NULL) ? cfg->board_to_ambient : 0.0f;

  if ((cfg != NULL) && (cal > 0.0f) && (rise_k > cal))
  {
    /* Convection, as the fourth root of the rise. */
    const float conv = sqrtf(sqrtf(rise_k / cal));

    /* Radiation, exactly. */
    const float t0 = THERMAL_FIT_ROOM_K;
    const float now = t0 + rise_k;
    const float was = t0 + cal;
    const float rad = (((now * now) + (t0 * t0)) * (now + t0))
                      / (((was * was) + (t0 * t0)) * (was + t0));

    float share = cfg->board_rad_share;

    share = (share < 0.0f) ? 0.0f : share;
    share = (share > 1.0f) ? 1.0f : share;
    /* The two carry in parallel, so their conductances add. */
    const float better = ((1.0f - share) * conv) + (share * rad);

    r = (better > 0.0f) ? (cfg->board_to_ambient / better)
                        : cfg->board_to_ambient;
  }
  return r;
}

float thermal_to_ambient_at(const thermal_cfg_t *cfg, thermal_node_t node,
                            float rise_k, float speed_rpm)
{
  const bool open = (cfg != NULL) && (node < THERMAL_NODES) && (cfg->to_ambient[node] > 0.0f);
  float r = open ? cfg->to_ambient[node] : 0.0f;

  /* A patch carries the bulk's law - the same fourth root and the same
     bracket, at its own rise - scaled to its share of the face. */
  if (open && (cfg->area_share[node] > 0.0f))
  {
    const float bulk = thermal_board_to_ambient_at(cfg, rise_k);

    r = (cfg->board_to_ambient > 0.0f)
        ? (r * bulk / cfg->board_to_ambient) : r;
  }
  /* Forced convection with the rotor's speed: `Nu ~ Re^1/2`, so the air path
     improves with the square root of the speed. */
  if (open && (cfg->forced[node] > 0.0f) && (speed_rpm > 0.0f))
  {
    r /= (1.0f + (cfg->forced[node] * sqrtf(speed_rpm / 1000.0f)));
  }
  return r;
}

/** The bracket radiation carries with, `(T^2 + T0^2)(T + T0)`, kelvin. */
static float rad_bracket(float a_c, float b_c)
{
  const float a = a_c + KELVIN_AT_ZERO_C;
  const float b = b_c + KELVIN_AT_ZERO_C;

  return ((a * a) + (b * b)) * (a + b);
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

  for (int i = 0; i < (int)THERMAL_NODES; i++)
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
  const float at_room = rad_bracket(THERMAL_RAD_REF_C, THERMAL_RAD_REF_C);
  const int faces = (cfg->rad_board_stator > 0.0f) ? (int)THERMAL_NODES : 0;

  for (int i = 0; i < faces; i++)
  {
    const float share = cfg->area_share[i];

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
  for (int i = 0; i < (int)THERMAL_NODES; i++)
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
  bool set = false;

  if ((th != NULL) && (node < THERMAL_NODES)
      && (k_per_w > 0.0f) && (capacity > 0.0f))
  {
    /* The node's way out: into what that sits on, or into the air. */
    const int edge = thermal_sink_edge(node);
    float *const way = (edge >= 0) ? &th->cfg.r_edge[edge] : &th->cfg.to_ambient[node];

    *way = k_per_w;
    th->cfg.capacity[node] = capacity;
    set = true;
  }
  return set;
}

bool thermal_set_edge(thermal_t *th, int edge, float k_per_w)
{
  bool set = false;

  if ((th != NULL) && (edge >= 0) && (edge < THERMAL_EDGES)
      && (k_per_w >= 0.0f))
  {
    th->cfg.r_edge[edge] = k_per_w;
    set = true;
  }
  return set;
}

bool thermal_set_board(thermal_t *th, float to_ambient, float capacity)
{
  const bool set = (th != NULL) && (to_ambient > 0.0f) && (capacity > 0.0f);
  const int nodes = set ? (int)THERMAL_NODES : 0;

  if (set)
  {
    th->cfg.board_to_ambient = to_ambient;
  }
  /* Shared out by area, so the bulk's two numbers stay the bulk's. */
  for (int i = 0; i < nodes; i++)
  {
    if (th->cfg.area_share[i] > 0.0f)
    {
      th->cfg.to_ambient[i] = to_ambient / th->cfg.area_share[i];
      th->cfg.capacity[i]   = capacity * th->cfg.area_share[i];
    }
  }
  return set;
}

/** `cfg` into `out`, the defaults where none is given. */
static void configured(thermal_cfg_t *out, const thermal_cfg_t *cfg)
{
  if (cfg != NULL)
  {
    *out = *cfg;
  }
  else
  {
    thermal_defaults(out);
  }
}

void thermal_init(thermal_t *th, const thermal_cfg_t *cfg, float celsius)
{
  if (th != NULL)
  {
    (void)memset(th, 0, sizeof(*th));
    configured(&th->cfg, cfg);
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      th->t[i] = celsius;
    }
    th->ambient = celsius;
    th->ntc = celsius;
  }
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
  return centre + (f * (leg - centre));
}

float thermal_expected_ntc(const thermal_t *th)
{
  float ntc = NAN;

  if (th != NULL)
  {
    ntc = (th->cfg.ntc_tau_s > 0.0f) ? th->ntc : ntc_target(th);
  }
  return ntc;
}

/** Pull one node to its die; the patch under it that implies, the node
    being patch + P * R. */
static float anchor_die(thermal_t *th, thermal_node_t node, float seen,
                        const thermal_power_t *p, float k, float rate)
{
  const int edge = thermal_sink_edge(node);
  /* The die reads the junction; the node is the package. */
  const float at = seen - (p->watt[node] * th->cfg.rth_die[node]);
  float implied = at;

  th->t[node] += k * (at - th->t[node]);
  if (edge >= 0)
  {
    /* The node lags its patch. */
    const float r = th->cfg.r_edge[edge];

    implied = at - (p->watt[node] * r) + (th->cfg.capacity[node] * r * rate);
  }
  return implied;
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
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    const float c = th->cfg.capacity[i];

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
                      && ((seen->ntc_c >= (leg - THERMAL_NTC_AT_LEG_K))
                          || (th->ntc >= (leg - THERMAL_NTC_AT_LEG_K)));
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
    const int other = THERMAL_PATCH_AT(leg_i);

    if ((other != (int)THERMAL_NTC_PATCH) && !held[other])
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
    if (th->cfg.capacity[i] > 0.0f)
    {
      th->t[i] += k * miss;
    }
  }
  th->settled = false;
}

/** The rest of the laminate moved `by` with the dies: every patch and node of it that `held` does not name. */
static void laminate_moved(thermal_t *th, const bool held[THERMAL_NODES], float by)
{
  for (int i = 0; i < (int)THERMAL_WINDING; i++)
  {
    if (!held[i] && (th->cfg.capacity[i] > 0.0f))
    {
      th->t[i] += by;
    }
  }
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

  (void)memset(held, 0, sizeof(held));
  net_flows(th, p, speed_rpm, net);      /* the dies' nodes' own rates */
  for (int d = 0; d < 2; d++)
  {
    const thermal_node_t die = DIES[d];

    if (isnan(readings[d]) != 0)
    {
      continue;
    }
    const float cap = th->cfg.capacity[die];
    const float rate = (cap > 0.0f) ? (net[die] / cap) : 0.0f;
    const float implied = anchor_die(th, die, readings[d], p, k, rate);
    const thermal_node_t patch = patch_under(die);

    common += implied - th->t[patch];
    th->t[patch] += k * (implied - th->t[patch]);
    held[die] = true;
    held[patch] = true;
    dies++;
  }
  /* The rest of the laminate moves with the dies. */
  const bool by_dies = dies != 0;

  if (by_dies)
  {
    laminate_moved(th, held, k * (common / (float)dies));
  }
  /* Settled is about the laminate; the room is not estimated here. */
  th->settled = th->settled || by_dies;
  if (isnan(seen->ntc_c) != 0)
  {
    /* No thermistor: the dies' word stands alone, or there is nothing to correct by. */
  }
  else if (!by_dies)
  {
    anchor_ntc_alone(th, seen, k);
  }
  else if (th->cfg.ntc_sees > NTC_SEES_LEAST)
  {
    anchor_ntc(th, seen, k, since_s, held);
  }
  else
  {
    /* A thermistor that sees next to nothing of its patch says nothing of it. */
  }
}

float thermal_air_rpm(const thermal_cfg_t *cfg, const thermal_load_t *load)
{
  const float wash = cfg->wash_m_s_per_krpm;
  const float flown = (wash > 0.0f) ? (1000.0f * fmaxf(load->airspeed_m_s, 0.0f) / wash) : 0.0f;

  return sqrtf((load->speed_rpm * load->speed_rpm) + (flown * flown));
}

/** What the thermometers read, where any does, taken in: the nodes moved toward it for the time since the last. */
static void sensed(thermal_t *th, const thermal_power_t *p, const thermal_sense_t *seen, float speed)
{
  if (!isnan(seen->ntc_c) || !isnan(seen->afe_c) || !isnan(seen->mcu_c))
  {
    anchor(th, p, seen, speed, th->since_seen_s);
    th->since_seen_s = 0.0f;
  }
}

void thermal_step(thermal_t *th, const thermal_power_t *p,
                  const thermal_sense_t *seen, const thermal_load_t *load,
                  float dt_s)
{
  if ((th != NULL) && (p != NULL) && (seen != NULL) && (dt_s > 0.0f))
  {
    float dt = dt_s;

    dt = (dt > THERMAL_DT_MAX) ? THERMAL_DT_MAX : dt;
    const float speed = (load != NULL) ? thermal_air_rpm(&th->cfg, load) : 0.0f;

    th->speed_rpm = speed;

    /* Sub-stepped till none of the step is left: a slice is a power of two of a second,
       so each one taken off is exact. */
    float left = dt;
    bool more = true;

    while (more)
    {
      const float slice = (left > THERMAL_DT_SLICE) ? THERMAL_DT_SLICE : left;

      integrate(th, p, speed, slice);
      left -= slice;
      more = (left > 0.0f);
    }

    th->since_seen_s += dt;
    sensed(th, p, seen, speed);

    (void)thermal_ntc_follow(th, dt);

    th->steps++;
  }
}

/** The thermistor on toward what it sees: it follows, it does not jump. */
static void ntc_lagged(thermal_t *th, float dt_s)
{
  if ((th->cfg.ntc_tau_s > 0.0f) && (dt_s > 0.0f))
  {
    const float share = fminf(dt_s / th->cfg.ntc_tau_s, 1.0f);

    th->ntc += (ntc_target(th) - th->ntc) * share;
  }
  else if (!(th->cfg.ntc_tau_s > 0.0f))
  {
    th->ntc = ntc_target(th);
  }
  else
  {
    /* A lag and no time past: the element stays where it is. */
  }
}

/** Never outside the pair: a passive element between two nodes, whatever its lag (docs/papers, 2.3). The node that
    holds it, -1 where neither does. */
static int ntc_held(thermal_t *th)
{
  const float centre = th->t[THERMAL_BOARD];
  const float leg = th->t[THERMAL_NTC_PATCH];
  const thermal_node_t low_at = (centre < leg) ? THERMAL_BOARD
                                               : THERMAL_NTC_PATCH;
  const thermal_node_t high_at = (centre < leg) ? THERMAL_NTC_PATCH
                                                : THERMAL_BOARD;
  int pinned = -1;

  if (th->ntc < th->t[low_at])
  {
    th->ntc = th->t[low_at];
    pinned = (int)low_at;
  }
  else if (th->ntc > th->t[high_at])
  {
    th->ntc = th->t[high_at];
    pinned = (int)high_at;
  }
  else
  {
    /* Between the two: held by neither. */
  }
  return pinned;
}

int thermal_ntc_follow(thermal_t *th, float dt_s)
{
  int pinned = -1;

  if (th != NULL)
  {
    ntc_lagged(th, dt_s);
    pinned = ntc_held(th);
  }
  return pinned;
}
