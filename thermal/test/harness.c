/** harness.c - A flat C API over thermal/, so test_thermal_core.py can run
    the observer and its envelope on the host through ctypes. */
#include "harness.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* BUDGET_ORDER: worst, worst_node, millis_to_limit, throttling, tripped,
   derate, then used[0..N-1], then soak_j[0..N-1]. */
#define BUDGET_SLOTS (6 + (2 * (int)THERMAL_NODES))

/* LOAD_ORDER: phase_amps[0..2], duty[0..2], link_volts, link_amps,
   switching, afe_on, phase_sq[0..2], speed_rpm, t_dead_s. */
#define LOAD_SLOTS 15

/* LOSS_ORDER: rds_on, rds_alpha, rds_beta, r_shunt, r_hotswap,
   switching_watt, switch_volts, driver_share, mcu_watt, ldo_watt, afe_watt,
   f_sw, coss_cjo, coss_m, coss_vj, t_switch_s, v_sd, q_g, v_drive, buck_eff,
   r_phase, k_iron, mcu_sleep_watt. */
#define LOSS_SLOTS 23

/* CFG_ORDER, per node: capacity, to_ambient, area_share, rth_die, forced. */
#define CFG_PER_NODE 5

API int thm_nodes(void)
{
  return (int)THERMAL_NODES;
}

API int thm_edges(void)
{
  return THERMAL_EDGES;
}

API int thm_budget_slots(void)
{
  return BUDGET_SLOTS;
}

API int thm_load_slots(void)
{
  return LOAD_SLOTS;
}

API int thm_loss_slots(void)
{
  return LOSS_SLOTS;
}

/** Which two nodes an edge joins; -1 for no such edge. */
API int thm_edge_end(int edge, int which)
{
  int node = -1;

  if ((edge >= 0) && (edge < THERMAL_EDGES))
  {
    node = (which != 0) ? (int)thermal_edge(edge).b : (int)thermal_edge(edge).a;
  }
  return node;
}

API thermal_t *thm_new(float celsius)
{
  thermal_t *th = (thermal_t *)calloc(1U, sizeof(*th));
  thermal_cfg_t cfg;

  if (th != NULL)
  {
    thermal_defaults(&cfg);
    thermal_init(th, &cfg, celsius);
    th->ambient = celsius;
  }
  return th;
}

API void thm_free(thermal_t *th)
{
  free(th);
}

API void thm_ambient(thermal_t *th, float celsius)
{
  if (th != NULL)
  {
    th->ambient = celsius;
  }
}

/** Put a node at a temperature outright: a test needs to stand the model
    somewhere, not drive it there. */
API void thm_place(thermal_t *th, int node, float celsius)
{
  if ((th != NULL) && (node >= 0) && (node < (int)THERMAL_NODES))
  {
    th->t[node] = celsius;
  }
}

API float thm_at(const thermal_t *th, int node)
{
  float t = NAN;

  if ((th != NULL) && (node >= 0) && (node < (int)THERMAL_NODES))
  {
    t = th->t[node];
  }
  return t;
}

API int thm_set_node(thermal_t *th, int node, float k_per_w, float capacity)
{
  int set = 0;

  if ((th != NULL) && (node >= 0) && (node < (int)THERMAL_NODES))
  {
    set = thermal_set_node(th, (thermal_node_t)node, k_per_w, capacity)
          ? 1 : 0;
  }
  return set;
}

API int thm_set_edge(thermal_t *th, int edge, float k_per_w)
{
  return ((th != NULL) && thermal_set_edge(th, edge, k_per_w)) ? 1 : 0;
}

API int thm_set_board(thermal_t *th, float to_ambient, float capacity)
{
  return ((th != NULL) && thermal_set_board(th, to_ambient, capacity)) ? 1 : 0;
}

API float thm_edge_r(const thermal_t *th, int edge)
{
  float r = NAN;

  if ((th != NULL) && (edge >= 0) && (edge < THERMAL_EDGES))
  {
    r = th->cfg.r_edge[edge];
  }
  return r;
}

/** The whole node table, CFG_ORDER per node, `out` CFG_PER_NODE * N long. */
API void thm_cfg(const thermal_t *th, float *out)
{
  if ((th != NULL) && (out != NULL))
  {
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      const thermal_node_cfg_t *n = &th->cfg.node[i];
      const int at = CFG_PER_NODE * i;

      out[at] = n->capacity;
      out[at + 1] = n->to_ambient;
      out[at + 2] = n->area_share;
      out[at + 3] = n->rth_die;
      out[at + 4] = n->forced;
    }
  }
}

/** The bulk's five scalars: board_to_ambient, board_cal_rise_k,
    board_rad_share, ntc_sees, ntc_tau_s. */
API void thm_bulk(const thermal_t *th, float *out)
{
  if ((th != NULL) && (out != NULL))
  {
    out[0] = th->cfg.board_to_ambient;
    out[1] = th->cfg.board_cal_rise_k;
    out[2] = th->cfg.board_rad_share;
    out[3] = th->cfg.ntc_sees;
    out[4] = th->cfg.ntc_tau_s;
  }
}

/** The model's network as `app` has it, in place (thermal_application). */
API void thm_application(thermal_t *th, int app)
{
  if (th != NULL)
  {
    thermal_application(&th->cfg, (thermal_app_t)app);
  }
}

API float thm_air_rpm(int app, float speed_rpm, float airspeed_m_s)
{
  thermal_cfg_t cfg;
  thermal_load_t load;

  thermal_defaults(&cfg);
  thermal_application(&cfg, (thermal_app_t)app);
  (void)memset(&load, 0, sizeof load);
  load.speed_rpm = speed_rpm;
  load.airspeed_m_s = airspeed_m_s;
  return thermal_air_rpm(&cfg, &load);
}

API void thm_set_rad_board_stator(thermal_t *th, float w_per_k)
{
  if (th != NULL)
  {
    th->cfg.rad_board_stator = w_per_k;
  }
}

/** The modelled thermistor reading - the lagged state, not the algebra. */
API float thm_ntc(const thermal_t *th)
{
  return (th == NULL) ? NAN : thermal_expected_ntc(th);
}

API float thm_capacity(const thermal_t *th, int node)
{
  float capacity = NAN;

  if ((th != NULL) && (node >= 0) && (node < (int)THERMAL_NODES))
  {
    capacity = th->cfg.node[node].capacity;
  }
  return capacity;
}

API float thm_to_ambient_at(const thermal_t *th, int node, float rise_k,
                            float speed_rpm)
{
  float r = NAN;

  if (th != NULL)
  {
    r = thermal_to_ambient_at(&th->cfg, (thermal_node_t)node, rise_k,
                              speed_rpm);
  }
  return r;
}

/** LOAD_ORDER into the struct - one place. */
static void load_from(thermal_load_t *in, const float *load)
{
  (void)memset(in, 0, sizeof(*in));
  in->phase_amps[0] = load[0];
  in->phase_amps[1] = load[1];
  in->phase_amps[2] = load[2];
  in->duty[0] = load[3];
  in->duty[1] = load[4];
  in->duty[2] = load[5];
  in->link_volts = load[6];
  in->link_amps = load[7];
  in->switching = (load[8] != 0.0f);
  in->afe_on = (load[9] != 0.0f);
  in->phase_sq[0] = load[10];
  in->phase_sq[1] = load[11];
  in->phase_sq[2] = load[12];
  in->speed_rpm = load[13];
  in->t_dead_s = load[14];
}

/** One integration step at a speed. */
API void thm_step_at(thermal_t *th, const float *watt,
                     float ntc_c, float afe_c, float mcu_c, float speed_rpm,
                     float dt_s)
{
  thermal_power_t p;
  thermal_sense_t seen;
  thermal_load_t load;
  const float ambient = (th != NULL) ? th->ambient : 0.0f;

  if ((th != NULL) && (watt != NULL))
  {
    (void)memset(&p, 0, sizeof(p));
    (void)memset(&load, 0, sizeof(load));
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      p.watt[i] = watt[i];
    }
    seen.ntc_c = ntc_c;
    seen.afe_c = afe_c;
    seen.mcu_c = mcu_c;
    load.speed_rpm = speed_rpm;
    thermal_step(th, &p, &seen, &load, dt_s);
    th->ambient = ambient;               /* the room does not drift here */
  }
}

static void soa_from(thermal_soa_t *soa, const float *limit_c,
                     const float *trip_c, float throttle_at,
                     float lookahead_s, const float *undriven)
{
  (void)memset(soa, 0, sizeof(*soa));
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    soa->limit_c[i] = limit_c[i];
    /* The record's ceiling the trip is judged on; NULL leaves it on
       `limit_c`, the struct's own default. */
    soa->trip_c[i] = (trip_c != NULL) ? trip_c[i] : 0.0f;
    /* Floats because nothing crosses this boundary as anything else - NULL
       is every node driven, which is the struct's own default. */
    soa->undriven[i] = (undriven != NULL) && (undriven[i] != 0.0f);
  }
  soa->throttle_at = throttle_at;
  soa->lookahead_s = lookahead_s;
}

/** The envelope, flattened. */
API void thm_budget_capped(const thermal_t *th, const float *watt,
                           const float *limit_c, const float *trip_c,
                           float throttle_at, float lookahead_s,
                           const float *undriven, float *out)
{
  thermal_power_t p;
  thermal_soa_t soa;
  thermal_budget_t b;

  if ((th != NULL) && (watt != NULL) && (limit_c != NULL) && (out != NULL))
  {
    (void)memset(&p, 0, sizeof(p));
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      p.watt[i] = watt[i];
    }
    soa_from(&soa, limit_c, trip_c, throttle_at, lookahead_s, undriven);
    thermal_budget(th, &p, &soa, &b);

    out[0] = (float)b.worst / 255.0f;
    out[1] = (float)b.worst_node;
    out[2] = (float)b.millis_to_limit;
    out[3] = b.throttling ? 1.0f : 0.0f;
    out[4] = b.tripped ? 1.0f : 0.0f;
    out[5] = b.derate;
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      out[6 + i] = (float)b.used[i] / 255.0f;
      out[6 + (int)THERMAL_NODES + i] = b.soak_j[i];
    }
  }
}

/** The envelope with the trip on `limit_c` itself: every caller before
    And the shape the suites' Model calls by default. */
API void thm_budget(const thermal_t *th, const float *watt,
                    const float *limit_c, float throttle_at,
                    float lookahead_s, const float *undriven, float *out)
{
  thm_budget_capped(th, watt, limit_c, NULL, throttle_at, lookahead_s,
                    undriven, out);
}

/** One node's own clamp factor under the same envelope. */
API float thm_node_derate(const thermal_t *th, const float *watt,
                          const float *limit_c, float throttle_at,
                          float lookahead_s, const float *undriven, int node)
{
  thermal_power_t p;
  thermal_soa_t soa;
  float derate = NAN;

  if ((th != NULL) && (watt != NULL) && (limit_c != NULL))
  {
    (void)memset(&p, 0, sizeof(p));
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      p.watt[i] = watt[i];
    }
    soa_from(&soa, limit_c, NULL, throttle_at, lookahead_s, undriven);
    derate = thermal_node_derate(th, &p, &soa, (thermal_node_t)node);
  }
  return derate;
}

/** The junction on a node at a power split. */
API float thm_junction(const thermal_t *th, const float *watt, int node)
{
  thermal_power_t p;
  float at = NAN;

  if ((th != NULL) && (watt != NULL))
  {
    (void)memset(&p, 0, sizeof(p));
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      p.watt[i] = watt[i];
    }
    at = thermal_junction(th, &p, (thermal_node_t)node);
  }
  return at;
}

/** The power estimator. */
API void thm_power_r(const float *load, const float *phase_c, float r_phase,
                     float *out)
{
  thermal_load_t in;
  thermal_loss_t loss;
  thermal_power_t p;

  if ((load != NULL) && (out != NULL))
  {
    load_from(&in, load);

    thermal_losses(&loss);
    if (r_phase > 0.0f)
    {
      loss.r_phase = r_phase;
    }
    thermal_power_estimate(&p, &in, &loss, phase_c);
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      out[i] = p.watt[i];
    }
  }
}

API float thm_coss_energy(float volts)
{
  thermal_loss_t loss;

  thermal_losses(&loss);
  return thermal_coss_energy(&loss, volts);
}

/* THE IDENTIFICATION beside an observer. */
struct ident_box
{
  thermal_ident_t id;
  thermal_cfg_t base;
};

API ident_box_t *thm_ident_new(const thermal_t *th, float noise_k)
{
  ident_box_t *box = (ident_box_t *)calloc(1U, sizeof(*box));

  if ((box != NULL) && (th != NULL))
  {
    box->base = th->cfg;
    thermal_ident_init(&box->id, th->ambient, noise_k);
  }
  return box;
}

API void thm_ident_free(ident_box_t *box)
{
  free(box);
}

/** One step of observer AND identifier: the scales applied to the observer,
    the observer stepped on the sensors, the identifier stepped beside it,
    the scales applied again if they moved. */
API int thm_ident_run(ident_box_t *box, thermal_t *th, const float *watt,
                      float ntc_c, float afe_c, float mcu_c, float speed_rpm,
                      float dt_s)
{
  thermal_power_t p;
  thermal_sense_t seen;
  thermal_load_t load;
  int moved_out = 0;

  if ((box != NULL) && (th != NULL) && (watt != NULL))
  {
    (void)memset(&p, 0, sizeof(p));
    (void)memset(&load, 0, sizeof(load));
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      p.watt[i] = watt[i];
    }
    seen.ntc_c = ntc_c;
    seen.afe_c = afe_c;
    seen.mcu_c = mcu_c;
    load.speed_rpm = speed_rpm;

    thermal_ident_apply(&box->id, &box->base, &th->cfg);
    thermal_step(th, &p, &seen, &load, dt_s);
    const bool moved = thermal_ident_step(&box->id, th, &box->base, &p, &load,
                                          &seen, dt_s);

    /* The room is the identification's: what the board's glue does after every
       step. */
    th->ambient = thermal_ident_ambient(&box->id);

    if (moved)
    {
      thermal_ident_apply(&box->id, &box->base, &th->cfg);
    }
    moved_out = moved ? 1 : 0;
  }
  return moved_out;
}

API float thm_ident_scale(const ident_box_t *box, int which)
{
  float scale = NAN;

  if ((box != NULL) && (which >= 0) && (which < (int)THERMAL_IDENT_PARAMS))
  {
    scale = box->id.scale[which];
  }
  return scale;
}

API float thm_ident_sigma(const ident_box_t *box, int which)
{
  float sigma = NAN;

  if (box != NULL)
  {
    sigma = thermal_ident_sigma(&box->id, (thermal_ident_param_t)which);
  }
  return sigma;
}

API int thm_ident_state(const ident_box_t *box)
{
  return (box == NULL) ? -1 : (int)box->id.state;
}

API float thm_ident_innovation(const ident_box_t *box)
{
  return (box == NULL) ? NAN : box->id.innovation_k;
}

API int thm_ident_updates(const ident_box_t *box)
{
  return (box == NULL) ? -1 : (int)box->id.updates;
}

API float thm_ident_margin(const ident_box_t *box, float floor)
{
  return (box != NULL) ? thermal_ident_margin(&box->id, floor) : NAN;
}

API float thm_ident_doubt(const ident_box_t *box)
{
  return (box != NULL) ? thermal_ident_doubt(&box->id) : NAN;
}

API float thm_ident_ambient(const ident_box_t *box)
{
  return (box != NULL) ? thermal_ident_ambient(&box->id) : NAN;
}

/** The loss constants, LOSS_ORDER, so a test can check the split against the
    parts rather than against a number typed twice. */
API void thm_losses(float *out)
{
  thermal_loss_t loss;

  if (out != NULL)
  {
    thermal_losses(&loss);
    out[0] = loss.rds_on;
    out[1] = loss.rds_alpha;
    out[2] = loss.rds_beta;
    out[3] = loss.r_shunt;
    out[4] = loss.r_hotswap;
    out[5] = loss.switching_watt;
    out[6] = loss.switch_volts;
    out[7] = loss.driver_share;
    out[8] = loss.mcu_watt;
    out[9] = loss.ldo_watt;
    out[10] = loss.afe_watt;
    out[11] = loss.f_sw;
    out[12] = loss.coss_cjo;
    out[13] = loss.coss_m;
    out[14] = loss.coss_vj;
    out[15] = loss.t_switch_s;
    out[16] = loss.v_sd;
    out[17] = loss.q_g;
    out[18] = loss.v_drive;
    out[19] = loss.buck_eff;
    out[20] = loss.r_phase;
    out[21] = loss.k_iron;
    out[22] = loss.mcu_sleep_watt;
  }
}
