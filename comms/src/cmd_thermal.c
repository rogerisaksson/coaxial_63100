/** cmd_thermal.c - The thermal observer behind 0x6E, device 8. */
#include "board.h"
#include "board_limits.h"
#include "cmd.h"
#include "wire.h"
#include "board_units.h"

#include <math.h>

/** Nodes a page of op 7 carries: five i32 each, so ten fit a frame. */
#define NODES_A_PAGE    10U
#define SAT_I32_MIN_F   (-2147483648.0f)
#define SAT_I32_MAX_F   2147483520.0f

static int32_t sat_i32(float x)
{
  int32_t r;

  if (!isfinite(x))
  {
    r = 0;
  }
  else if (x <= SAT_I32_MIN_F)
  {
    r = INT32_MIN;
  }
  else if (x >= SAT_I32_MAX_F)
  {
    r = INT32_MAX;
  }
  else
  {
    r = (int32_t)x;
  }
  return r;
}

static cmd_status_t h_thermal_state(wr_t *out)
{
  board_thermal_t th;
  cmd_status_t st = CMD_ERR_DEVICE;

  if (Board_ThermalState(&th))
  {
    /* Measured first, with its flag. */
    wr_u8(out, th.ntc_measured ? 1U : 0U);
    wr_i32(out, th.ntc_centidegc);

    /* Then the estimates, in node order. */
    wr_u8(out, (uint8_t)BOARD_THERMAL_NODES);
    for (uint8_t i = 0U; i < (uint8_t)BOARD_THERMAL_NODES; i++)
    {
      wr_i32(out, th.node_centidegc[i]);
    }
    wr_i32(out, th.ambient_centidegc);
    wr_i32(out, th.expected_ntc_centidegc);
    wr_u32(out, th.seconds);
    wr_u8(out, th.settled ? 1U : 0U);

    uint32_t every_ms = 0U;
    uint32_t settle_ms = 0U;

    Board_ThermalSampling(&every_ms, &settle_ms);
    wr_u32(out, every_ms);
    wr_u32(out, settle_ms);

    /* The other two thermometers, each with its own flag. */
    wr_u8(out, th.afe_measured ? 1U : 0U);
    wr_i32(out, th.afe_centidegc);
    wr_u8(out, th.mcu_measured ? 1U : 0U);
    wr_i32(out, th.mcu_centidegc);
    wr_u32(out, th.seen_ms_ago);
    wr_u32(out, th.steps);

    /* MINOR 13, appended: each leg's FET junction over its node
       in centi-kelvin - what the datasheet's 175 C is against - and the rotor
       speed the air paths were evaluated at. */
    for (uint8_t leg = 0U; leg < 3U; leg++)
    {
      wr_i32(out, th.junction_over_centi[leg]);
    }
    wr_i32(out, th.speed_rpm);
    st = CMD_OK;
  }
  return st;
}

static cmd_status_t h_thermal_set_node(rd_t *in, wr_t *out)
{
  const uint8_t node = rd_u8(in);
  const int32_t k_per_w = rd_i32(in);
  const int32_t capacity = rd_i32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (node >= (uint8_t)BOARD_THERMAL_NODES)
  {
    wr_took(out, "there are twenty nodes, 0..19 - op 0 lists them");
  }
  else if ((k_per_w <= 0) || (capacity <= 0))
  {
    wr_took(out, "a K/W and a heat capacity are both positive; "
                  "milli-units, so 12000 is 12 K/W");
  }
  else if (!Board_ThermalSetNode(node, (float)k_per_w / MILLI_PER_UNIT,
                                 (float)capacity / MILLI_PER_UNIT))
  {
    wr_took(out, "the thermal observer is not running - it starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

static cmd_status_t h_thermal_set_board(rd_t *in, wr_t *out)
{
  const int32_t to_ambient = rd_i32(in);
  const int32_t capacity = rd_i32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if ((to_ambient <= 0) || (capacity <= 0))
  {
    wr_took(out, "both are positive; milli-units, so 8330 is 8.33 K/W and "
                  "49000 is 49 J/K");
  }
  else if (!Board_ThermalSetBoard((float)to_ambient / MILLI_PER_UNIT,
                                  (float)capacity / MILLI_PER_UNIT))
  {
    wr_took(out, "the thermal observer is not running - it starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

static cmd_status_t h_thermal_set_sample(rd_t *in, wr_t *out)
{
  const uint32_t every_ms = rd_u32(in);
  const uint32_t settle_ms = rd_u32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if ((every_ms != 0U)
           && ((settle_ms >= every_ms) || (settle_ms >= BOARD_POWER_LEASE_MS)))
  {
    wr_took(out, "the settle has to fit inside the period and the rail lease, "
                  "or the rail is never given back; 300 ms in 5000 is the default");
  }
  else if (!Board_ThermalSetSample(every_ms, settle_ms))
  {
    wr_took(out, "the thermal observer is not running - it starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

/** op 4 - what is left of the thermal budget. */
static cmd_status_t h_thermal_budget(wr_t *out)
{
  board_budget_t b;
  cmd_status_t st = CMD_ERR_DEVICE;

  if (Board_ThermalBudget(&b))
  {
    wr_u8(out, (uint8_t)BOARD_THERMAL_NODES);
    for (uint8_t i = 0U; i < (uint8_t)BOARD_THERMAL_NODES; i++)
    {
      wr_u8(out, b.used[i]);
    }
    wr_u8(out, b.worst);
    wr_u8(out, b.worst_node);
    wr_i32(out, b.millis_to_limit);
    wr_u8(out, b.throttling ? 1U : 0U);
    wr_u8(out, b.tripped ? 1U : 0U);
    wr_u32(out, b.trips);
    /* MINOR 11, appended. */
    wr_i32(out, sat_i32(b.derate * PPM_PER_UNIT));
    for (uint8_t i = 0U; i < (uint8_t)BOARD_THERMAL_NODES; i++)
    {
      wr_i32(out, sat_i32(b.soak_j[i] * MILLI_PER_UNIT));
    }
    for (uint8_t i = 0U; i < (uint8_t)BOARD_PWM_PHASES; i++)
    {
      wr_i32(out, sat_i32(b.duty[i] * PPM_PER_UNIT));
    }
    /* MINOR 12, appended: the winding - its estimate in centi-degrees, its
       spend as a byte like a node's, and its OWN clamp factor in micro. */
    wr_i32(out, sat_i32(b.winding_c * CENTI_PER_UNIT));
    wr_u8(out, b.winding_used);
    wr_i32(out, sat_i32(b.winding_derate * PPM_PER_UNIT));
    /* MINOR 32, appended: what the stage may carry now. */
    wr_i32(out, sat_i32(b.hold_amps * MILLI_PER_UNIT));
    st = CMD_OK;
  }
  return st;
}

/** op 6 - the winding's envelope: ceiling, K/W and J/K, milli-units. */
static cmd_status_t h_thermal_set_winding(rd_t *in, wr_t *out)
{
  const int32_t limit_milli = rd_i32(in);
  const int32_t k_per_w_milli = rd_i32(in);
  const int32_t j_per_k_milli = rd_i32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if ((limit_milli < 0) || (k_per_w_milli <= 0) || (j_per_k_milli <= 0))
  {
    wr_took(out, "milli-units: a ceiling of 120000 is 120 C and zero "
                  "disables it; 2200 is 2.2 K/W and 180000 is 180 J/K, "
                  "both positive");
  }
  else if (!Board_ThermalSetWinding((float)limit_milli / MILLI_PER_UNIT,
                                    (float)k_per_w_milli / MILLI_PER_UNIT,
                                    (float)j_per_k_milli / MILLI_PER_UNIT))
  {
    wr_took(out, "the thermal observer is not running - it starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

static cmd_status_t h_thermal_set_limit(rd_t *in, wr_t *out)
{
  const uint8_t node = rd_u8(in);
  const int32_t limit_milli = rd_i32(in);
  const int32_t throttle_ppm = rd_i32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (node >= (uint8_t)BOARD_THERMAL_NODES)
  {
    wr_took(out, "there are twenty nodes, 0..19 - op 0 lists them");
  }
  else if (!Board_ThermalSetLimit(node, (float)limit_milli / MILLI_PER_UNIT,
                                  (float)throttle_ppm / PPM_PER_UNIT))
  {
    wr_took(out, "a node's limit is over zero and at the most its part's own, "
                 "and the thermal observer runs - it starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

/** Node `i`'s row told: false, nothing told, where the board has none. */
static bool node_told(wr_t *out, uint8_t i)
{
  float capacity = 0.0f;
  float to_ambient = 0.0f;
  float share = 0.0f;
  float rth = 0.0f;
  float forced = 0.0f;
  const bool ok = Board_ThermalNodeCfg(i, &capacity, &to_ambient, &share, &rth, &forced);

  if (ok)
  {
    wr_i32(out, sat_i32(capacity * MILLI_PER_UNIT));
    wr_i32(out, sat_i32(to_ambient * MILLI_PER_UNIT));
    wr_i32(out, sat_i32(share * PPM_PER_UNIT));
    wr_i32(out, sat_i32(rth * MILLI_PER_UNIT));
    wr_i32(out, sat_i32(forced * MILLI_PER_UNIT));
  }
  return ok;
}

/** op 7 - the node table from `first`, NODES_A_PAGE at most: capacity in
    milli J/K, the air path in milli K/W (0: none), the area share in ppm,
    R_th in milli K/W, the forced-convection gain in milli. */
static cmd_status_t h_thermal_nodes(rd_t *in, wr_t *out)
{
  const uint8_t first = rd_u8(in);
  bool ok = true;
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (first >= (uint8_t)BOARD_THERMAL_NODES)
  {
    st = CMD_ERR_VALUE;
  }
  else
  {
    uint8_t count = (uint8_t)((uint8_t)BOARD_THERMAL_NODES - first);

    count = (count > NODES_A_PAGE) ? NODES_A_PAGE : count;
    wr_u8(out, (uint8_t)BOARD_THERMAL_NODES);
    wr_u8(out, first);
    wr_u8(out, count);
    for (uint8_t i = first; ok && (i < (uint8_t)(first + count)); i++)
    {
      ok = node_told(out, i);
    }
    st = ok ? CMD_OK : CMD_ERR_DEVICE;
  }
  return st;
}

/** op 8 - every edge: the two nodes it joins and the K/W across it in milli,
    zero for an open one. */
static cmd_status_t h_thermal_edges(wr_t *out)
{
  bool ok = true;

  wr_u8(out, (uint8_t)BOARD_THERMAL_EDGES);
  for (uint8_t e = 0U; ok && (e < (uint8_t)BOARD_THERMAL_EDGES); e++)
  {
    uint8_t a = 0U;
    uint8_t b = 0U;
    float r = 0.0f;

    ok = Board_ThermalEdge(e, &a, &b, &r);
    if (ok)
    {
      wr_u8(out, a);
      wr_u8(out, b);
      wr_i32(out, sat_i32(r * MILLI_PER_UNIT));
    }
  }
  return ok ? CMD_OK : CMD_ERR_DEVICE;
}

/** op 9 - one edge's K/W, milli; negative opens it. */
static cmd_status_t h_thermal_set_edge(rd_t *in, wr_t *out)
{
  const uint8_t edge = rd_u8(in);
  const int32_t k_per_w_milli = rd_i32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (edge >= (uint8_t)BOARD_THERMAL_EDGES)
  {
    wr_took(out, "there are thirty edges, 0..29 - op 8 lists them");
  }
  else if (k_per_w_milli == 0)
  {
    wr_took(out, "zero is no path at all - send a negative K/W to open an "
                  "edge, or a positive one in milli-units to set it");
  }
  else if (!Board_ThermalSetEdge(edge, (float)k_per_w_milli / MILLI_PER_UNIT))
  {
    wr_took(out, "the thermal observer is not running - it starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

/** op 10 - the identification beside the observer. */
static cmd_status_t h_thermal_ident(wr_t *out)
{
  board_thermal_ident_t id;
  cmd_status_t st = CMD_ERR_DEVICE;

  if (Board_ThermalIdent(&id))
  {
    wr_u8(out, id.state);
    wr_u8(out, id.online_mask);
    wr_u8(out, (uint8_t)BOARD_THERMAL_IDENT_SCALES);
    for (uint8_t k = 0U; k < (uint8_t)BOARD_THERMAL_IDENT_SCALES; k++)
    {
      wr_i32(out, sat_i32(id.scale[k] * MILLI_PER_UNIT));
      wr_i32(out, sat_i32(id.sigma[k] * MILLI_PER_UNIT));
    }
    wr_i32(out, sat_i32(id.innovation_k * MILLI_PER_UNIT));
    wr_i32(out, sat_i32(id.margin * PPM_PER_UNIT));
    wr_u32(out, id.updates);
    wr_u32(out, 0UL);                /* saves: none, the board keeps nothing */
    wr_u32(out, 0xFFFFFFFFUL);       /* since a save: never */
    /* MINOR 15, appended: the room as identified, centi-C, and
       its sigma in centi-kelvin. */
    wr_i32(out, sat_i32(id.ambient_c * CENTI_PER_UNIT));
    wr_i32(out, sat_i32(id.ambient_sigma_k * CENTI_PER_UNIT));
    /* MINOR 16, appended: the floor the margin rises from, micro. */
    wr_i32(out, sat_i32(id.margin_floor * PPM_PER_UNIT));
    /* MINOR 17, appended: the trip cap as it stands, micro; one with none. */
    wr_i32(out, sat_i32(id.trip_cap * PPM_PER_UNIT));
    /* MINOR 26, appended: the application, thermal_app_t. */
    wr_u8(out, id.application);
    st = CMD_OK;
  }
  return st;
}

/** op 11 - forget what was identified: the margin back at the floor. */
static cmd_status_t h_thermal_ident_reset(wr_t *out)
{
  if (Board_ThermalIdentReset())
  {
    wr_took(out, NULL);
  }
  else
  {
    wr_took(out, "the thermal observer is not running - it starts with the board");
  }
  return CMD_OK;
}

/** op 12 - the margin floor, ppm of every ceiling's span, into the record;
    cal op 2 is what persists it. */
static cmd_status_t h_thermal_set_margin(rd_t *in, wr_t *out)
{
  const int32_t floor_ppm = rd_i32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if ((floor_ppm <= 0) || (floor_ppm > 1000000L))
  {
    wr_took(out, "the floor is a fraction of the span, 1 .. 1 000 000 ppm - "
                  "800 000 is the default; zero would trip the stage at boot");
  }
  else if (!Board_ThermalSetMarginFloor((float)floor_ppm / PPM_PER_UNIT))
  {
    wr_took(out, "the thermal observer is not running - it starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

static cmd_status_t h_thermal_set_clock(rd_t *in, wr_t *out)
{
  const uint32_t haste = rd_u32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!Board_ThermalSetClock(haste))
  {
    wr_took(out, "the clock is thermal ms per wall ms, 1 .. 1000 - 1 on a bench, "
                  "a world's rate emulated - and the observer starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

/** op 14 - the clamp's thermal derate held at one `ms`, the trip standing (MINOR 25). */
static cmd_status_t h_thermal_wep(rd_t *in, wr_t *out)
{
  const uint32_t ms = rd_u32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!Board_ThermalWep(ms))
  {
    wr_took(out, "WEP is 0 .. 2000 ms, the trip standing - and the observer "
                  "starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

/** op 15 - what the board is mounted in, into the record; the identification starts over
    on its network (MINOR 26). */
static cmd_status_t h_thermal_application(rd_t *in, wr_t *out)
{
  const uint8_t app = rd_u8(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!Board_ThermalSetApplication(app))
  {
    wr_took(out, "an application is 0 .. 9: still air, airstream, enclosure, fan sink, "
                  "cold plate, PAO, transformer oil, joint holder, the heatsink in an airstream "
                  "or in still air - and the observer starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

/** op 16 - the frame's airspeed across the board, mm/s, held a second (MINOR 26). */
static cmd_status_t h_thermal_airspeed(rd_t *in, wr_t *out)
{
  const uint32_t mm_s = rd_u32(in);
  cmd_status_t st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!Board_ThermalAirspeed(mm_s))
  {
    wr_took(out, "an airspeed is 0 .. 100 000 mm/s, held a second - and the observer "
                  "starts with the board");
  }
  else
  {
    wr_took(out, NULL);
  }
  return st;
}

cmd_status_t cmd_thermal_op(uint8_t op, rd_t *in, wr_t *out)
{
  cmd_status_t answer;

  switch (op)
  {
    case THERMAL_OP_STATE:       answer = h_thermal_state(out);              break;
    case THERMAL_OP_SET_NODE:    answer = h_thermal_set_node(in, out);       break;
    case THERMAL_OP_SET_BOARD:   answer = h_thermal_set_board(in, out);      break;
    case THERMAL_OP_SET_SAMPLE:  answer = h_thermal_set_sample(in, out);     break;
    case THERMAL_OP_BUDGET:      answer = h_thermal_budget(out);             break;
    case THERMAL_OP_SET_LIMIT:   answer = h_thermal_set_limit(in, out);      break;
    case THERMAL_OP_SET_WINDING: answer = h_thermal_set_winding(in, out);    break;
    case THERMAL_OP_NODES:       answer = h_thermal_nodes(in, out);          break;
    case THERMAL_OP_EDGES:       answer = h_thermal_edges(out);              break;
    case THERMAL_OP_SET_EDGE:    answer = h_thermal_set_edge(in, out);       break;
    case THERMAL_OP_IDENT:       answer = h_thermal_ident(out);              break;
    case THERMAL_OP_IDENT_RESET: answer = h_thermal_ident_reset(out);        break;
    case THERMAL_OP_SET_MARGIN:  answer = h_thermal_set_margin(in, out);     break;
    case THERMAL_OP_SET_CLOCK:   answer = h_thermal_set_clock(in, out);      break;
    case THERMAL_OP_WEP:         answer = h_thermal_wep(in, out);            break;
    case THERMAL_OP_APPLICATION: answer = h_thermal_application(in, out);    break;
    case THERMAL_OP_AIRSPEED:    answer = h_thermal_airspeed(in, out);       break;
    default:                     answer = CMD_ERR_VALUE;                     break;
  }
  return answer;
}
