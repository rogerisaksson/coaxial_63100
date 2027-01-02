/** thermal_power.c - Thermal defaults, safe-operating-area budget and power-loss estimation. */
#include "thermal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/** The bulk figures every laminate default is shared out of: the passive
    state's 1.2 W over 10 K and its 6.8 minute constant. A 300 s burst heats
    21 J/K of it. */
#define BULK_TO_AMBIENT        8.33f
#define BULK_CAPACITY          49.0f
#define CAL_RISE_K             10.0f
#define CAL_RAD_SHARE          0.35f
#define PATCH_FORCED_GAIN      0.3f
#define DRIVER_CAP_TOTAL       0.35f
#define PHASE_CAP_TOTAL        1.20f
#define DRIVER_RTH_JC          0.69f
#define WINDING_CAP_DEFAULT    180.0f
#define WINDING_STATOR_R       0.55f
#define STATOR_CAP_DEFAULT     360.0f
#define STATOR_TO_AMBIENT      1.65f
#define STATOR_FORCED_GAIN     0.5f
#define STATOR_ROTOR_R         2.0f
#define ROTOR_CAP_DEFAULT      180.0f
#define ROTOR_TO_AMBIENT       4.0f
#define ROTOR_FORCED_GAIN      1.0f
#define NTC_SEES_DEFAULT       0.56f
#define NTC_TAU_DEFAULT_S      0.5f

/* The longest time to a limit told, ms, under an int32's; a budget used whole; where RDS(on) is stated, C; a sine's
   mean over its rms. */
#define THERMAL_MILLIS_CAP_F   2.0e9f
#define THERMAL_MILLIS_CAP     2000000000
#define THERMAL_USED_FULL      255U
#define RDS_REF_TEMP_C         25.0f
#define FET_SHARE              0.5f    /* of its leg's node's watts: a leg is two FETs */
#define RDS_FACTOR_LEAST       0.5f    /* the fit in temperature is held over half of Rds(on) at 25 C */
#define DIODE_MEAN_PER_RMS     0.9f

typedef struct
{
  thermal_node_t node;
  float          share;
} patch_share_t;

typedef struct
{
  thermal_node_t node;
  float          cap;
  float          rth;
} house_node_t;

static void defaults_laminate(thermal_cfg_t *cfg)
{
  static const patch_share_t PATCHES[] =
  {
    { THERMAL_BOARD,        0.199f }, { THERMAL_PATCH_U,      0.109f },
    { THERMAL_PATCH_V,      0.134f }, { THERMAL_PATCH_W,      0.109f },
    { THERMAL_PATCH_LEFT,   0.126f }, { THERMAL_PATCH_BOTTOM, 0.197f },
    { THERMAL_PATCH_RIGHT,  0.126f },
  };
  /* In-plane: `G = k_sheet * L / d`, the shared boundary over the centre
     distance, one sheet conductance for the whole laminate. */
  static const float PATCH_R[12] =
  {
    39.0f,  /* U-V */         39.0f,  /* V-W */
    62.0f,  /* U-left */      62.0f,  /* W-right */
    48.0f,  /* left-centre */ 48.0f,  /* centre-right */
    109.0f, /* left-bottom */ 32.0f,  /* centre-bottom */
    109.0f, /* right-bottom */ 67.0f, /* V-centre */
    263.0f, /* U-centre */    263.0f, /* W-centre */
  };
  /* The sources into their patches. */
  static const float SOURCE_R[10] =
  {
    12.0f, 12.0f, 12.0f,
    8.0f,  8.0f,  8.0f,
    22.5f, 15.0f, 41.5f, 12.0f
  };

  /* The laminate as seven patches. */
  for (unsigned i = 0U; i < sizeof(PATCHES) / sizeof(PATCHES[0]); i++)
  {
    cfg->area_share[PATCHES[i].node] = PATCHES[i].share;
    cfg->capacity[PATCHES[i].node]   = BULK_CAPACITY * PATCHES[i].share;
    cfg->to_ambient[PATCHES[i].node] = BULK_TO_AMBIENT / PATCHES[i].share;
    /* The rotor's air on the face behind the stator: a third of the
       stator's gain, an estimate; none on a bench. */
    cfg->forced[PATCHES[i].node]     = PATCH_FORCED_GAIN;
  }
  for (int e = 0; e < 12; e++)
  {
    cfg->r_edge[10 + e] = PATCH_R[e];
  }
  for (int e = 0; e < 10; e++)
  {
    cfg->r_edge[e] = SOURCE_R[e];
  }
}

static void defaults_motor(thermal_cfg_t *cfg)
{
  /* The motor. */
  cfg->capacity[THERMAL_WINDING]  = WINDING_CAP_DEFAULT;
  cfg->r_edge[THERMAL_EDGE_WINDING_STATOR] = WINDING_STATOR_R;
  cfg->capacity[THERMAL_STATOR]   = STATOR_CAP_DEFAULT;
  cfg->to_ambient[THERMAL_STATOR] = STATOR_TO_AMBIENT;
  cfg->forced[THERMAL_STATOR]     = STATOR_FORCED_GAIN;
  cfg->r_edge[THERMAL_EDGE_STATOR_ROTOR] = STATOR_ROTOR_R;
  cfg->capacity[THERMAL_ROTOR]    = ROTOR_CAP_DEFAULT;
  cfg->to_ambient[THERMAL_ROTOR]  = ROTOR_TO_AMBIENT;
  cfg->forced[THERMAL_ROTOR]      = ROTOR_FORCED_GAIN;
  /* The mount and the faces: open on the bench, where the board lies in
     still air and nothing faces it. */
  for (int m = 0; m < THERMAL_EDGE_MOUNTS; m++)
  {
    cfg->r_edge[THERMAL_EDGE_MOUNT_FIRST + m] = 0.0f;
  }
  cfg->rad_board_stator = 0.0f;

  /* The thermistor beside the V driver, as two dry runs' cooldowns have it. */
  cfg->ntc_sees  = NTC_SEES_DEFAULT;
  cfg->ntc_tau_s = NTC_TAU_DEFAULT_S;
}

void thermal_defaults(thermal_cfg_t *cfg)
{
  /* Junction over package per watt for the two reporting a die; the MCU's
     reads its package (46.0 C at the camera's 47). */
  static const house_node_t HOUSE[] =
  {
    { THERMAL_MCU,        0.90f, 0.0f },
    { THERMAL_REGULATORS, 0.80f, 0.0f },
    { THERMAL_AFE,        0.30f, 3.8f },
    { THERMAL_HOTSWAP,    0.50f, 0.0f },   /* two TDSON-8, an MSOP, a fuse */
  };

  if (cfg != NULL)
  {
    (void)memset(cfg, 0, sizeof(*cfg));

    /* Calibrated against a thermal camera, four states against a
       dead patch of soldermask (emissivity ~0.95, room 20 C). */
    cfg->board_to_ambient = BULK_TO_AMBIENT;
    cfg->board_cal_rise_k = CAL_RISE_K;     /* the passive state: 1.2 W, +10 K */
    cfg->board_rad_share  = CAL_RAD_SHARE;  /* docs/papers: 30-40 % at passive */

    defaults_laminate(cfg);

    /* Heat capacity and junction-to-case resistances. */
    for (int leg = 0; leg < 3; leg++)
    {
      cfg->capacity[THERMAL_DRIVER_AT(leg)] = DRIVER_CAP_TOTAL / 3.0f;
      cfg->capacity[THERMAL_PHASE_AT(leg)]  = PHASE_CAP_TOTAL / 3.0f;
      /* R_th,JC of the IAUCN10S7N021, datasheets/mosfet: what the datasheet's
         175 C is against. */
      cfg->rth_die[THERMAL_DRIVER_AT(leg)]  = DRIVER_RTH_JC;
    }
    for (unsigned i = 0U; i < sizeof(HOUSE) / sizeof(HOUSE[0]); i++)
    {
      cfg->capacity[HOUSE[i].node] = HOUSE[i].cap;
      cfg->rth_die[HOUSE[i].node]  = HOUSE[i].rth;
    }
    defaults_motor(cfg);
  }
}

/** A node against its ceiling: its die where it has one, itself where not. */
static float judged(const thermal_t *th, const thermal_power_t *p, int node)
{
  float at = th->t[node];

  if ((p != NULL) && (th->cfg.rth_die[node] > 0.0f))
  {
    at = thermal_junction(th, p, (thermal_node_t)node);
  }
  return at;
}

/** How long this node can stay at this power before its ceiling, seconds:
    the soak divided by what is going into it. */
static float hold_seconds(const thermal_t *th, const thermal_power_t *p,
                          const float *net, const thermal_soa_t *soa,
                          thermal_node_t node)
{
  const float gain = net[node];
  const float capacity = th->cfg.capacity[node];
  const float togo = soa->limit_c[node] - judged(th, p, node);
  float hold = -1.0f;                  /* not heading anywhere warmer */

  if ((gain > 0.0f) && (capacity > 0.0f))
  {
    hold = (togo <= 0.0f) ? 0.0f : (togo * capacity / gain);   /* 0: already there */
  }
  return hold;
}

/** The clamp's factor for a spend: one below the throttle point, falling to
    zero at the ceiling, linear between. */
static float derate_of(float spent, const thermal_soa_t *soa)
{
  const bool told = (isfinite(spent) != 0) && (isfinite(soa->throttle_at) != 0);
  const float band = 1.0f - soa->throttle_at;
  float derate = told ? 1.0f : 0.0f;

  if (told && !(spent <= soa->throttle_at) && (band > 0.0f))
  {
    const float over = (spent - soa->throttle_at) / band;

    derate = (over >= 1.0f) ? 0.0f : (1.0f - over);
  }
  return derate;
}

/** A node's place between ambient and its ceiling as the wire carries it,
    0-255 - or -1 with no ceiling above ambient. */
static int used_of(const thermal_t *th, const thermal_power_t *p,
                   const thermal_soa_t *soa, int node)
{
  const float span = soa->limit_c[node] - th->ambient;
  int used = -1;

  if (span > 0.0f)
  {
    const float part = (judged(th, p, node) - th->ambient) / span;
    const float byte = fminf(fmaxf(part, 0.0f), 1.0f) * 255.0f;

    used = (int)(uint8_t)byte;
  }
  return used;
}

/** A node's spend: where it is between ambient and its ceiling, and how far
    into the reaction window its hold has come - the bigger. */
static float spend_of(const thermal_t *th, const thermal_power_t *p,
                      const float *net, const thermal_soa_t *soa,
                      thermal_node_t node)
{
  const int used = used_of(th, p, soa, node);
  /* `used` as the wire says it, a byte: the clamp applied and the spend
     reported agree to it. */
  const float part = (used >= 0) ? ((float)used / (float)THERMAL_USED_FULL) : -1.0f;
  const bool ahead = (used >= 0) && (soa->lookahead_s > 0.0f);
  const float hold = ahead ? hold_seconds(th, p, net, soa, node) : -1.0f;
  const float pressed = (hold >= 0.0f) ? (1.0f - (hold / soa->lookahead_s)) : part;
  const float most = (pressed > 1.0f) ? 1.0f : pressed;

  return (pressed > part) ? most : part;
}

static void budget_node(const thermal_t *th, const thermal_power_t *p,
                        const thermal_soa_t *soa, const float *net, int i,
                        thermal_budget_t *out, float *spent)
{
  const bool bad_soa = !isfinite(soa->limit_c[i]) || !isfinite(soa->trip_c[i]);

  /* A node no number tells is spent whole; one with no ceiling (`used` under 0) is no part of the budget. */
  const bool blind = bad_soa
                     || ((soa->limit_c[i] > 0.0f)
                         && (!isfinite(th->ambient) || !isfinite(judged(th, p, i)) || !isfinite(net[i])));
  const int used = blind ? (int)THERMAL_USED_FULL : used_of(th, p, soa, i);
  const bool counted = used >= 0;
  const bool driven = counted && !soa->undriven[i];

  if (counted)
  {
    /* The trip, on the record's own ceiling - any node at it, driven or not - and what is left in it, in joules. */
    const float limit = soa->limit_c[i];
    const float top = (soa->trip_c[i] > 0.0f) ? soa->trip_c[i] : limit;
    const float at = judged(th, p, i);
    const float left = limit - at;

    out->used[i] = (uint8_t)used;
    out->tripped = out->tripped || blind || (at >= top);
    out->soak_j[i] = (!blind && (left > 0.0f)) ? (th->cfg.capacity[i] * left) : 0.0f;
  }
  if (driven)
  {
    *spent = blind ? 1.0f : fmaxf(*spent, spend_of(th, p, net, soa, (thermal_node_t)i));
  }
  if (driven && (blind || (out->used[i] >= out->worst)))
  {
    out->worst = out->used[i];
    out->worst_node = (uint8_t)i;
  }
}

void thermal_budget(const thermal_t *th, const thermal_power_t *p,
                    const thermal_soa_t *soa, thermal_budget_t *out)
{
  if ((th != NULL) && (p != NULL) && (soa != NULL) && (out != NULL))
  {
    (void)memset(out, 0, sizeof(*out));

    float net[THERMAL_NODES];

    thermal_net_flows(th, p, th->speed_rpm, net);

    /* The clamp's factor, on the worse of where a node is and how long it has,
       over every node it reaches. */
    const bool untold = !isfinite(soa->throttle_at) || !isfinite(soa->lookahead_s);
    float spent = untold ? 1.0f : 0.0f;

    out->tripped = untold;
    for (int i = 0; i < (int)THERMAL_NODES; i++)
    {
      budget_node(th, p, soa, net, i, out, &spent);
    }
    out->derate = derate_of(spent, soa);
    out->throttling = out->derate < 1.0f;

    /* Time left, for the node that has least of it - the same hold the
       throttle acts on. */
    const float left = hold_seconds(th, p, net, soa,
                                    (thermal_node_t)out->worst_node);

    const float millis = 1000.0f * left;

    out->millis_to_limit = !(left >= 0.0f) ? -1
                           : ((millis > THERMAL_MILLIS_CAP_F) ? THERMAL_MILLIS_CAP : (int32_t)millis);
  }
}

float thermal_node_derate(const thermal_t *th, const thermal_power_t *p,
                          const thermal_soa_t *soa, thermal_node_t node)
{
  const bool given = (th != NULL) && (p != NULL) && (soa != NULL) && (node < THERMAL_NODES);
  float net[THERMAL_NODES];
  float derate = 1.0f;

  (void)memset(net, 0, sizeof(net));
  if (given)
  {
    thermal_net_flows(th, p, th->speed_rpm, net);
  }
  if (!given)
  {
    /* No such node: nothing to hold back. */
  }
  else if (!isfinite(soa->limit_c[node]) || !isfinite(soa->throttle_at) || !isfinite(soa->lookahead_s)
           || ((soa->limit_c[node] > 0.0f)
               && (!isfinite(th->ambient) || !isfinite(judged(th, p, (int)node)) || !isfinite(net[node]))))
  {
    derate = 0.0f;
  }
  else
  {
    const float spent = spend_of(th, p, net, soa, node);

    derate = (spent < 0.0f) ? 1.0f : derate_of(spent, soa);
  }
  return derate;
}

float thermal_junction(const thermal_t *th, const thermal_power_t *p,
                       thermal_node_t node)
{
  float at = NAN;

  if ((th != NULL) && (p != NULL) && (node < THERMAL_NODES))
  {
    float watt = p->watt[node];

    /* A leg's node is two FETs and a driver; each FET carries half. */
    watt = (node <= THERMAL_DRIVER_W) ? (watt * FET_SHARE) : watt;
    at = th->t[node] + (watt * th->cfg.rth_die[node]);
  }
  return at;
}

void thermal_losses(thermal_loss_t *loss)
{
  /* IAUCN10S7N021: 1.8 mOhm at 25 C, x2.24 at 175 - Fig. 8 (Rev 1.2) to
     1.2 %; RU1||RU2 two Vishay WSHM28187L000FEA of 7 mOhm; LM5069 pass FETs
     two IAUCN10S7N021 in series; C_oss dump calibrated across 24..44 V;
     static rails consistent with 50 mA idle supply. */
  static const thermal_loss_t DEFAULT_LOSSES =
  {
    .rds_on         = 1.8e-3f,
    .rds_alpha      = 5.55e-3f,
    .rds_beta       = 1.78e-5f,
    .r_shunt        = 3.5e-3f,
    .r_hotswap      = 3.6e-3f,
    .switching_watt = 1.20f,
    .switch_volts   = 24.6f,
    .driver_share   = 1.0f,
    .mcu_watt       = 0.666f,
    .ldo_watt       = 0.534f,
    .afe_watt       = 0.13f,
    .f_sw           = 50.0e3f,
    .coss_cjo       = 15.6e-9f,
    .coss_m         = 0.45f,
    .coss_vj        = 0.7f,
    .t_switch_s     = 14.0e-9f,
    .v_sd           = 0.85f,
    .q_g            = 267.0e-9f,
    .v_drive        = 15.0f,
    .buck_eff       = 0.85f,
    .r_phase        = 0.05f,
    .k_iron         = 0.0f,
    .mcu_sleep_watt = 0.49f,
  };

  if (loss != NULL)
  {
    *loss = DEFAULT_LOSSES;
  }
}

float thermal_coss_energy(const thermal_loss_t *loss, float volts)
{
  float energy = 0.0f;

  if ((loss != NULL) && (volts > 0.0f) && (loss->coss_cjo > 0.0f)
      && (loss->coss_vj > 0.0f) && (loss->coss_m < 1.0f))
  {
    /* E = integral of v C(v) dv with C = CJO / (1 + v/VJ)^M. */
    const float u = 1.0f + (volts / loss->coss_vj);
    const float m = loss->coss_m;
    const float e = loss->coss_cjo * loss->coss_vj * loss->coss_vj
                    * ((powf(u, 2.0f - m) - 1.0f) / (2.0f - m)
                       - (powf(u, 1.0f - m) - 1.0f) / (1.0f - m));

    energy = (e > 0.0f) ? e : 0.0f;
  }
  return energy;
}

/* The no-load switching figure's scale from its calibration link to this
   one: the C_oss energy's law, or linear without a law. */
static float switch_scale(const thermal_loss_t *loss, float link)
{
  const float e_cal = thermal_coss_energy(loss, loss->switch_volts);
  float scale;

  if (e_cal > 0.0f)
  {
    scale = thermal_coss_energy(loss, link) / e_cal;
  }
  else
  {
    scale = (loss->switch_volts > 0.0f) ? (link / loss->switch_volts) : 1.0f;
  }
  return scale;
}

/* A leg's Rds(on) at its node's temperature: second order, floored at half. */
static float leg_rds(const thermal_loss_t *loss, const float *phase_c, int leg)
{
  float rds = loss->rds_on;

  if ((phase_c != NULL) && !isnan(phase_c[leg]))
  {
    const float d = phase_c[leg] - RDS_REF_TEMP_C;
    float factor = 1.0f + (loss->rds_alpha * d) + (loss->rds_beta * d * d);

    factor = (factor < RDS_FACTOR_LEAST) ? RDS_FACTOR_LEAST : factor;
    rds *= factor;
  }
  return rds;
}

/* A switching leg's losses: the C_oss dump (FET and buck), the V I overlap,
   the body diode over both dead times, the gate charge and its buck. */
static void leg_switching(thermal_power_t *out, const thermal_loss_t *loss,
                          const thermal_load_t *load, int leg, float link,
                          float irms, float per_leg)
{
  out->watt[THERMAL_DRIVER_AT(leg)] += per_leg * loss->driver_share;
  out->watt[THERMAL_REGULATORS]  += per_leg * (1.0f - loss->driver_share);
  const float overlap = link * irms * loss->t_switch_s * loss->f_sw;
  const float diode = 2.0f * loss->v_sd * (DIODE_MEAN_PER_RMS * irms)
                      * load->t_dead_s * loss->f_sw;
  const float gate = 2.0f * loss->q_g * loss->v_drive * loss->f_sw;

  out->watt[THERMAL_DRIVER_AT(leg)] += overlap + diode + gate;
  if (loss->buck_eff > 0.0f)
  {
    out->watt[THERMAL_REGULATORS] += gate * ((1.0f / loss->buck_eff) - 1.0f);
  }
}

/** Each node's watts at `load` into `out`, by `loss`; `phase_c` the legs' temperatures, NULL untold. */
static void estimated(thermal_power_t *out, const thermal_load_t *load, const thermal_loss_t *loss, const float *phase_c)
{
  (void)memset(out, 0, sizeof(*out));

  float link_from_phases = 0.0f;
  float sq_total = 0.0f;

  /* The no-load switching a driven leg: calibrated, scaled to this link by
     the C_oss energy's law. */
  const float link = (load->link_volts > 0.0f) ? load->link_volts
                                               : loss->switch_volts;
  const float per_leg = (loss->switching_watt / 3.0f) * switch_scale(loss, link);

  /* Each leg's loss goes to that leg. */
  for (int leg = 0; leg < 3; leg++)
  {
    const float a = load->phase_amps[leg];
    const float rds = leg_rds(loss, phase_c, leg);
    /* The mean square where there is one. */
    const float sq = (load->phase_sq[leg] > 0.0f) ? load->phase_sq[leg]
                                                  : (a * a);
    const float irms = sqrtf(sq);

    /* Split where the heat is made: the FET's watts on the driver node, the
       shunt's on the phase node. */
    out->watt[THERMAL_DRIVER_AT(leg)] += sq * rds;
    out->watt[THERMAL_PHASE_AT(leg)] = sq * loss->r_shunt;
    link_from_phases += load->duty[leg] * a;
    sq_total += sq;

    if (load->switching && (load->duty[leg] > 0.0f))
    {
      leg_switching(out, loss, load, leg, link, irms, per_leg);
    }
  }

  /* Hot swap: it is in the link, so it sees link current, squared through
     its two FETs. */
  const float link_a = (load->link_amps >= 0.0f) ? load->link_amps
                                                 : link_from_phases;
  out->watt[THERMAL_HOTSWAP] += link_a * link_a * loss->r_hotswap;

  /* The winding: the three mean squares through the record's phase
     resistance - the same measurement the conduction rests on. */
  out->watt[THERMAL_WINDING] += sq_total * loss->r_phase;
  if ((loss->k_iron > 0.0f) && (load->speed_rpm > 0.0f))
  {
    const float krpm = load->speed_rpm / 1000.0f;

    out->watt[THERMAL_STATOR] += loss->k_iron * krpm * krpm;
  }

  /* Static; asleep with AFE_ON low, the stage off. */
  out->watt[THERMAL_MCU]        += (load->afe_on || load->switching)
                                   ? loss->mcu_watt : loss->mcu_sleep_watt;
  out->watt[THERMAL_REGULATORS] += loss->ldo_watt;
  out->watt[THERMAL_AFE]        += load->afe_on ? loss->afe_watt : 0.0f;
}

void thermal_power_estimate(thermal_power_t *out, const thermal_load_t *load,
                            const thermal_loss_t *loss,
                            const float *phase_c)
{
  if ((out != NULL) && (load != NULL) && (loss != NULL))
  {
    estimated(out, load, loss, phase_c);
  }
}
