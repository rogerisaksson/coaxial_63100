/** board_thermal_cal.c - Calibration-record builders and runtime configuration for thermal glue. */
#include "board_thermal_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* The greatest a record's field may hold: past any of its units, short of what a float loses whole. */
#define CAL_FINITE_CAP_F 2.0e6f

static bool signed_cal(float x)
{
  return isfinite(x) && (fabsf(x) <= CAL_FINITE_CAP_F);
}

static bool nonneg_cal(float x)
{
  return isfinite(x) && (x >= 0.0f) && (x <= CAL_FINITE_CAP_F);
}

/** The floor the margin rises from: the record's, ppm of the span. */
float board_thermal_margin_floor(void)
{
  const uint32_t ppm = Board_Cal()->soa_margin_floor_ppm;

  return (float)((ppm != 0U) ? ppm : BOARD_SOA_MARGIN_FLOOR_PPM) / PPM_PER_UNIT;
}

/** The envelope out of the calibration record into the run, untrimmed, and the ceilings
    trimmed by the margin now. */
void board_thermal_soa_from_cal(void)
{
  const board_cal_t *cal = Board_Cal();
  thermal_soa_t *rec = &board_thermal_s.run.record;

  (void)memset(rec, 0, sizeof(*rec));
  for (uint8_t i = 0U; i < (uint8_t)THERMAL_NODES; i++)
  {
    rec->limit_c[i] = (float)cal->soa_limit_centi[i] / CENTI_PER_UNIT;
    /* Which of them the clamp can cool - `board.h` has why the
       housekeeping nodes are judged but not throttled on. */
    rec->undriven[i] = ((cal->soa_undriven_mask >> i) & 1UL) != 0UL;
  }
  /* The winding's ceiling: its own field (op 6, id 48); zero disables it. */
  rec->limit_c[THERMAL_WINDING] = (float)cal->winding_limit_centi / CENTI_PER_UNIT;
  rec->throttle_at = (float)cal->soa_throttle_ppm / PPM_PER_UNIT;
  rec->lookahead_s = (float)cal->soa_lookahead_ms / MILLI_PER_UNIT;
  board_thermal_s.run.margin_floor = board_thermal_margin_floor();
  thermal_run_envelope(&board_thermal_s.run, board_thermal_s.millis);
}

/** The bulk: the laminate's air path, its radiated share, and what the
    thermistor sees of it. */
static void lay_bulk(thermal_cfg_t *cfg, const board_cal_t *cal)
{
  if (cal->thermal_to_ambient_milli != 0U)
  {
    cfg->board_to_ambient = (float)cal->thermal_to_ambient_milli / MILLI_PER_UNIT;
  }
  if (cal->thermal_rad_share_ppm != 0U)
  {
    cfg->board_rad_share = (float)cal->thermal_rad_share_ppm / PPM_PER_UNIT;
  }
  if (cal->thermal_ntc_sees_ppm != 0U)
  {
    cfg->ntc_sees = (float)cal->thermal_ntc_sees_ppm / PPM_PER_UNIT;
  }
  if (cal->thermal_ntc_tau_ms != 0U)
  {
    cfg->ntc_tau_s = (float)cal->thermal_ntc_tau_ms / MILLI_PER_UNIT;
  }
  cfg->rad_board_stator = (float)cal->thermal_rad_board_stator_micro / MICRO_PER_UNIT;
}

/** The bulk laminate shared out by area, as `thermal_set_board` does, before
    any patch's own entry overrides its share. */
static void share_bulk(thermal_cfg_t *cfg, const board_cal_t *cal)
{
  for (uint8_t i = 0U; i < (uint8_t)THERMAL_NODES; i++)
  {
    const bool shared = cfg->area_share[i] > 0.0f;

    if (shared && (cal->thermal_to_ambient_milli != 0U))
    {
      cfg->to_ambient[i] = cfg->board_to_ambient / cfg->area_share[i];
    }
    if (shared && (cal->thermal_capacity_milli != 0U))
    {
      cfg->capacity[i] = ((float)cal->thermal_capacity_milli / MILLI_PER_UNIT)
                    * cfg->area_share[i];
    }
  }
}

/** Every non-zero node entry over its own field. */
static void lay_nodes(thermal_cfg_t *cfg, const board_cal_t *cal)
{
  for (uint8_t i = 0U; i < (uint8_t)THERMAL_NODES; i++)
  {
    const board_cal_node_t *rec = &cal->thermal_node[i];
    if (rec->capacity_milli != 0U)
    {
      cfg->capacity[i] = (float)rec->capacity_milli / MILLI_PER_UNIT;
    }
    if (rec->to_ambient_milli != 0U)
    {
      cfg->to_ambient[i] = (float)rec->to_ambient_milli / MILLI_PER_UNIT;
    }
    if (rec->forced_milli != 0U)
    {
      cfg->forced[i] = (float)rec->forced_milli / MILLI_PER_UNIT;
    }
    if (rec->rth_milli != 0U)
    {
      cfg->rth_die[i] = (float)rec->rth_milli / MILLI_PER_UNIT;
    }
  }
}

/** Every edge the record names: OPEN cuts it, a value sets it, zero leaves
    the default. */
static void lay_edges(thermal_cfg_t *cfg, const board_cal_t *cal)
{
  for (uint8_t e = 0U; e < (uint8_t)THERMAL_EDGES; e++)
  {
    const uint32_t milli = cal->thermal_edge_milli[e];

    if (milli == BOARD_CAL_EDGE_OPEN)
    {
      cfg->r_edge[e] = 0.0f;
    }
    else if (milli != 0U)
    {
      cfg->r_edge[e] = (float)milli / MILLI_PER_UNIT;
    }
    else
    {
      /* Zero: the default stands. */
    }
  }
}

/** The winding, from its own three fields (CAL_VERSION 12): a quarter of the
    K/W into the iron, the rest the iron's air path. */
static void lay_winding(thermal_cfg_t *cfg, const board_cal_t *cal)
{
  thermal_run_winding(cfg, (float)cal->winding_k_per_w_milli / MILLI_PER_UNIT,
                      (float)cal->winding_j_per_k_milli / MILLI_PER_UNIT);
}

/** The network: the core's defaults with every non-zero record entry laid
    over its own field, in the order the overrides stack, then the application. */
void board_thermal_network_from_cal(thermal_cfg_t *cfg)
{
  const board_cal_t *cal = Board_Cal();

  thermal_defaults(cfg);
  lay_bulk(cfg, cal);
  share_bulk(cfg, cal);
  lay_nodes(cfg, cal);
  lay_edges(cfg, cal);
  lay_winding(cfg, cal);
  thermal_application(cfg, (thermal_app_t)cal->thermal_app);
}

/** The losses: the core's table with the record's phase resistance, the one
    loss constant the record carries. */
void board_thermal_losses_from_cal(thermal_loss_t *loss)
{
  thermal_losses(loss);
  loss->r_phase = (float)Board_Cal()->motor_r_uohm / MICRO_PER_UNIT;
  loss->k_iron = (float)Board_Cal()->thermal_k_iron_milli / MILLI_PER_UNIT;
}

/** The network the observer runs: the record's base with the identified
    scales on it. */
void board_thermal_network_refresh(void)
{
  board_thermal_network_from_cal(&board_thermal_s.run.base);
  thermal_run_refresh(&board_thermal_s.run);
}

bool Board_ThermalSetWinding(float limit_c, float k_per_w, float j_per_k)
{
  bool set = false;

  if (board_thermal_s.ready && signed_cal(limit_c) && nonneg_cal(k_per_w)
      && nonneg_cal(j_per_k))
  {
    if (Board_CalSetWinding((int32_t)(limit_c * CENTI_PER_UNIT),
                            (uint32_t)(k_per_w * MILLI_PER_UNIT),
                            (uint32_t)(j_per_k * MILLI_PER_UNIT)))
    {
      /* The estimate carries on: a ceiling or a constant moves the judge, not the winding. */
      board_thermal_network_refresh();
      board_thermal_soa_from_cal();
      set = true;
    }
  }
  return set;
}

bool Board_ThermalSetLimit(uint8_t node, float limit_c, float throttle_at)
{
  bool set = false;

  if (board_thermal_s.ready && (node < (uint8_t)THERMAL_NODES) && signed_cal(limit_c)
      && (isfinite(throttle_at) != 0))
  {
    /* Through the record, so a save persists it and one place holds the
       envelope. */
    const board_cal_t *cal = Board_Cal();
    const int32_t centi = (int32_t)(limit_c * CENTI_PER_UNIT);
    const bool kept = (node == (uint8_t)THERMAL_WINDING)
                      ? Board_CalSetWinding(centi, cal->winding_k_per_w_milli,
                                            cal->winding_j_per_k_milli)
                      : Board_CalSetLimit(node, centi);

    if (kept)
    {
      if ((throttle_at > 0.0f) && (throttle_at < 1.0f))
      {
        (void)Board_CalSetThrottle((uint32_t)(throttle_at * PPM_PER_UNIT));
      }
      board_thermal_soa_from_cal();
      set = true;
    }
  }
  return set;
}

bool Board_ThermalSetNode(uint8_t node, float k_per_w, float capacity)
{
  bool set = false;

  if (board_thermal_s.ready && nonneg_cal(k_per_w) && nonneg_cal(capacity))
  {
    if (thermal_set_node(&board_thermal_s.run.th, (thermal_node_t)node, k_per_w, capacity))
    {
      /* And into the record: what runs is what a save keeps. */
      const int edge = thermal_sink_edge((thermal_node_t)node);

      if (edge >= 0)
      {
        (void)Board_CalSetThermalEdge((uint8_t)edge,
                                      (uint32_t)(k_per_w * MILLI_PER_UNIT));
        (void)Board_CalSetThermalNode(node, (uint32_t)(capacity * MILLI_PER_UNIT),
                                      Board_Cal()->thermal_node[node]
                                          .to_ambient_milli);
      }
      else
      {
        (void)Board_CalSetThermalNode(node, (uint32_t)(capacity * MILLI_PER_UNIT),
                                      (uint32_t)(k_per_w * MILLI_PER_UNIT));
      }
      board_thermal_network_refresh();     /* the record is the base; the scales stay */
      set = true;
    }
  }
  return set;
}

bool Board_ThermalSetEdge(uint8_t edge, float k_per_w)
{
  bool ok = false;

  if (board_thermal_s.ready && (edge < (uint8_t)THERMAL_EDGES) && signed_cal(k_per_w))
  {
    const float r = (k_per_w < 0.0f) ? 0.0f : k_per_w;

    if (thermal_set_edge(&board_thermal_s.run.th, (int)edge, r))
    {
      ok = Board_CalSetThermalEdge(edge, (k_per_w < 0.0f)
                                   ? BOARD_CAL_EDGE_OPEN
                                   : (uint32_t)(k_per_w * MILLI_PER_UNIT));
      board_thermal_network_refresh();
    }
  }
  return ok;
}

bool Board_ThermalEdge(uint8_t edge, uint8_t *a, uint8_t *b, float *k_per_w)
{
  bool found = false;

  if (board_thermal_s.ready && (edge < (uint8_t)THERMAL_EDGES) && (a != NULL)
      && (b != NULL) && (k_per_w != NULL))
  {
    *a = thermal_edge((int)edge).a;
    *b = thermal_edge((int)edge).b;
    *k_per_w = board_thermal_s.run.th.cfg.r_edge[edge];
    found = true;
  }
  return found;
}

bool Board_ThermalNodeCfg(uint8_t node, float *capacity, float *to_ambient,
                          float *area_share, float *rth_die, float *forced)
{
  bool found = false;

  if (board_thermal_s.ready && (node < (uint8_t)THERMAL_NODES))
  {
    *capacity = board_thermal_s.run.th.cfg.capacity[node];
    *to_ambient = board_thermal_s.run.th.cfg.to_ambient[node];
    *area_share = board_thermal_s.run.th.cfg.area_share[node];
    *rth_die = board_thermal_s.run.th.cfg.rth_die[node];
    *forced = board_thermal_s.run.th.cfg.forced[node];
    found = true;
  }
  return found;
}

bool Board_ThermalSetBoard(float to_ambient, float capacity)
{
  bool ok = false;

  if (board_thermal_s.ready && nonneg_cal(to_ambient) && nonneg_cal(capacity))
  {
    if (thermal_set_board(&board_thermal_s.run.th, to_ambient, capacity))
    {
      ok = Board_CalSetThermalBulk((uint32_t)(to_ambient * MILLI_PER_UNIT),
                                   (uint32_t)(capacity * MILLI_PER_UNIT));
      board_thermal_network_refresh();
    }
  }
  return ok;
}

bool Board_ThermalIdent(board_thermal_ident_t *out)
{
  bool ready = false;

  if ((out != NULL) && board_thermal_s.ready)
  {
    const thermal_ident_t *ident = &board_thermal_s.run.ident;

    out->state = (uint8_t)ident->state;
    out->online_mask = 0U;
    for (int k = 0; k < THERMAL_IDENT_RECORD; k++)
    {
      if (thermal_ident_online((thermal_ident_param_t)k))
      {
        out->online_mask |= (uint8_t)(1U << (uint32_t)k);
      }
      out->scale[k] = ident->scale[k];
      out->sigma[k] = thermal_ident_sigma(ident, (thermal_ident_param_t)k);
    }
    out->innovation_k = ident->innovation_k;
    out->margin = board_thermal_s.run.margin;
    out->updates = ident->updates;
    out->ambient_c = thermal_ident_ambient(ident);
    out->ambient_sigma_k = thermal_ident_sigma(ident, THERMAL_IDENT_AMBIENT);
    out->margin_floor = board_thermal_margin_floor();
    out->trip_cap = thermal_run_trip_cap(&board_thermal_s.run, board_thermal_s.millis);
    out->application = (uint8_t)Board_Cal()->thermal_app;
    ready = true;
  }
  return ready;
}

bool Board_ThermalIdentReset(void)
{
  bool reset = false;

  if (board_thermal_s.ready)
  {
    board_thermal_network_from_cal(&board_thermal_s.run.base);
    thermal_run_identify(&board_thermal_s.run);
    board_thermal_soa_from_cal();
    reset = true;
  }
  return reset;
}

bool Board_ThermalSetApplication(uint8_t app)
{
  /* What was identified was the old network's. */
  return board_thermal_s.ready && (app < (uint8_t)THERMAL_APPS) && Board_CalSetApplication(app)
         && Board_ThermalIdentReset();
}

bool Board_ThermalSetMarginFloor(float floor)
{
  bool set = false;

  if (board_thermal_s.ready && (floor > 0.0f) && (floor <= 1.0f))
  {
    /* Through the record, so a save persists it and one place holds the
       envelope - the floor is a limit beside the ceilings. */
    const float ppm = (floor * PPM_PER_UNIT) + 0.5f;

    if (Board_CalSetMarginFloor((uint32_t)ppm))
    {
      board_thermal_soa_from_cal();
      set = true;
    }
  }
  return set;
}
