/** thermal_app.c - The applications a board is mounted in, over the still air's network. */
#include "thermal.h"

#include <math.h>
#include <stddef.h>

/* Ballpark, every figure: a reason each, a measurement none, until a test cycle runs in
   the application. Per application, thermal_app_t's order: still air,
   a rotor's wash, a sealed finned housing, a fan's finned sink, a liquid's plate, PAO,
   transformer oil, a joint's holder - an aluminium one under its legs, a third of its back,
   on its motor or gearbox, all in still air -, and a 17 g finned aluminium strip across the
   power stage (tools/render/boards.py: 70 x 25 x 7.9 mm, 6.16 cm^3, 154 cm^2 air-wetted fins,
   0.5 mm gap pad) in a rotor's wash and flight airstream. */

static float app_laminate(thermal_cfg_t *cfg, thermal_app_t app)
{
  /** The laminate's air path over the still air's: a sealed housing's air rides on the
      housing, three times; oil's natural convection 100-150 W/m^2 K against air's 7 with
      its radiation, a sixteenth and a twelfth. */
  static const float APP_LAMINATE_AIR[THERMAL_APPS] = { 1.0f, 1.0f, 3.0f, 1.0f, 1.0f,
                                                        0.06f, 0.08f, 1.0f, 1.0f };
  /** The laminate's forced gain per sqrt(krpm): behind the stator a third of the stator's;
      in the wash 1.9 - a hover's 1 470 rpm at 2.5 K/W, the slipstream going as the rotor's
      speed and h as its root; sealed none; the oil stirred. */
  static const float APP_LAMINATE_FORCED[THERMAL_APPS] = { 0.3f, 1.9f, 0.0f, 0.3f, 0.3f,
                                                           0.2f, 0.2f, 0.3f, 1.9f };
  /** A leg's switches into the laminate under them, K/W, 0 the still air's 12: pressed on
      the body through a pad, the vias straight under them. */
  static const float APP_LEG_INTO[THERMAL_APPS] = { 0.0f, 0.0f, 4.0f, 3.0f, 2.0f, 0.0f, 0.0f,
                                                    4.0f, 0.0f };
  /** Each leg's patch onto the body, K/W, 0 open: a gap pad under the leg. */
  static const float APP_LEG_MOUNT[THERMAL_APPS] = { 0.0f, 0.0f, 2.0f, 1.5f, 1.0f, 0.0f, 0.0f,
                                                     2.0f, 0.0f };
  /** The other rim patches onto the body, K/W, 0 open: their standoffs. */
  static const float APP_RIM_MOUNT[THERMAL_APPS] = { 0.0f, 0.0f, 20.0f, 20.0f, 20.0f,
                                                     0.0f, 0.0f, 20.0f, 0.0f };
  /** A rotor's wash over its speed, m/s per krpm, where the wash is the air: twice the induced
      speed, 6.35 m/s at a hover's 1 470 rpm; 0 where the air is not a rotor's. */
  static const float APP_WASH_M_S_PER_KRPM[THERMAL_APPS] = { 0.0f, 4.32f, 0.0f, 0.0f, 0.0f,
                                                             0.0f, 0.0f, 0.0f, 4.32f };

  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    thermal_node_cfg_t *n = &cfg->node[i];

    if (n->area_share > 0.0f)
    {
      n->to_ambient *= APP_LAMINATE_AIR[app];
      n->forced = APP_LAMINATE_FORCED[app];
    }
  }
  cfg->board_to_ambient *= APP_LAMINATE_AIR[app];
  cfg->wash_m_s_per_krpm = APP_WASH_M_S_PER_KRPM[app];
  float leg_share = 0.0f;

  for (int leg = 0; leg < 3; leg++)
  {
    leg_share += cfg->node[THERMAL_PATCH_AT(leg)].area_share;
    if (APP_LEG_INTO[app] > 0.0f)
    {
      cfg->r_edge[leg] = APP_LEG_INTO[app];      /* edges 0..2: a leg into its patch */
    }
    cfg->r_edge[THERMAL_EDGE_MOUNT_FIRST + leg] = APP_LEG_MOUNT[app];
    cfg->r_edge[THERMAL_EDGE_MOUNT_FIRST + 3 + leg] = APP_RIM_MOUNT[app];
  }
  return leg_share;
}

static void app_stage_body(thermal_cfg_t *cfg, thermal_app_t app, float leg_share)
{
  /** The body - the stator's iron and whatever it and the board are fixed to - its air path
      over the still air's, the J/K that adds and its forced gain: a finned housing 1 K/W and
      270 J/K of aluminium, a fan's sink 0.4 and 180, a plate 0.05 to its coolant and 100; in
      the wash the motor's own air forced harder; in oil as the laminate, a little less; a
      joint's holder and box 250 J/K, the holder's skin beside the motor's. */
  static const float APP_BODY_AIR[THERMAL_APPS] = { 1.0f, 1.0f, 0.6f, 0.25f, 0.03f,
                                                    0.1f, 0.12f, 0.8f, 1.0f };
  static const float APP_BODY_CAPACITY[THERMAL_APPS] = { 0.0f, 0.0f, 270.0f, 180.0f, 100.0f,
                                                         0.0f, 0.0f, 250.0f, 0.0f };
  static const float APP_BODY_FORCED[THERMAL_APPS] = { 0.5f, 1.5f, 0.0f, 0.0f, 0.0f,
                                                       0.2f, 0.2f, 0.5f, 1.5f };
  /** The bell's air path over the still air's: in oil as the body's. */
  static const float APP_BELL_AIR[THERMAL_APPS] = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.1f, 0.12f,
                                                    1.0f, 1.0f };
  /** Power-stage 17 g finned aluminium strip (boards.py: 154 cm^2 wetted fins, 6.0 K/W still air
      in parallel with the three leg patches' 23.7 K/W -> 0.22x; +17 J/K aluminium capacity split
      across patch_u/v/w; 1.5 mm base bar bridging U-V and V-W at 5.0 K/W instead of FR4's 39). */
  static const float APP_LEG_PATCH_AIR[THERMAL_APPS] = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
                                                         1.0f, 1.0f, 1.0f, 0.22f };
  static const float APP_LEG_PATCH_CAP[THERMAL_APPS] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                                         0.0f, 0.0f, 0.0f, 17.0f };
  static const float APP_LEG_BRIDGE[THERMAL_APPS] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                                      0.0f, 0.0f, 0.0f, 5.0f };

  if ((APP_LEG_PATCH_AIR[app] != 1.0f) || (APP_LEG_PATCH_CAP[app] > 0.0f))
  {
    for (int leg = 0; leg < 3; leg++)
    {
      thermal_node_cfg_t *p = &cfg->node[THERMAL_PATCH_AT(leg)];

      p->to_ambient *= APP_LEG_PATCH_AIR[app];
      if ((APP_LEG_PATCH_CAP[app] > 0.0f) && (leg_share > 0.0f))
      {
        p->capacity += APP_LEG_PATCH_CAP[app] * (p->area_share / leg_share);
      }
    }
  }
  if (APP_LEG_BRIDGE[app] > 0.0f)
  {
    cfg->r_edge[THERMAL_EDGE_LEG_BRIDGE_FIRST] = APP_LEG_BRIDGE[app];
    cfg->r_edge[THERMAL_EDGE_LEG_BRIDGE_FIRST + 1] = APP_LEG_BRIDGE[app];
  }
  thermal_node_cfg_t *body = &cfg->node[THERMAL_STATOR];

  body->to_ambient *= APP_BODY_AIR[app];
  body->capacity += APP_BODY_CAPACITY[app];
  body->forced = APP_BODY_FORCED[app];
  cfg->node[THERMAL_ROTOR].to_ambient *= APP_BELL_AIR[app];
}

void thermal_application(thermal_cfg_t *cfg, thermal_app_t app)
{
  /* Still air is the network as it is. */
  if ((cfg != NULL) && ((int)app > (int)THERMAL_APP_STILL) && (app < THERMAL_APPS))
  {
    app_stage_body(cfg, app, app_laminate(cfg, app));
  }
}
