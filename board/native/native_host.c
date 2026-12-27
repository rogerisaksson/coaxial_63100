/** native_host.c - Host ctypes bridge, bootloader handover and lockstep clock runners. */
#include "native_internal.h"

#include <math.h>
#include <string.h>

/** The front end's phase transfer and spread (coaxial_63100_afe.repl), this board's errors
    drawn from `seed`. */
void native_afe(double volts_per_amp, double zero_volts, double gain_sigma, double zero_sigma,
                double bus_sigma, uint32_t seed)
{
  world_afe_configure(&native_afe_state, volts_per_amp, zero_volts, gain_sigma, zero_sigma,
                      bus_sigma, seed);
}

/** This board a node of a world (world/src/world_emu.c's step and shaft), its motor's pole
    pairs to turn the shaft's electrical angle mechanical. */
void native_world(void *step, void *shaft, int node, double pole_pairs)
{
  native_w.step = (native_step_t)step;
  native_w.shaft = (native_shaft_t)shaft;
  native_w.node = node;
  native_w.pole_pairs = (pole_pairs > 0.0) ? pole_pairs : 1.0;
  native_w.electrical = 0.0;
  native_w.mechanical = 0.0;
}

/** What the three thermometers sit at in the world, C: the NTC's element, the MCU's die, the
    A1335's - the truth a board's readings are held to. */
void native_temperatures(double *out)
{
  out[0] = (double)native_n.seen.ntc_c;
  out[1] = (double)native_n.seen.mcu_c;
  out[2] = (double)native_n.seen.afe_c;
}

/** The world's A^2 s a leg and the seconds they cover since the last call: a window's mean
    square the host divides out. */
void native_squares(double *out)
{
  for (uint8_t k = 0U; k <= BOARD_PWM_PHASES; k++)
  {
    out[k] = native_n.window[k];
    native_n.window[k] = 0.0;
  }
}

/** The world's nodes, C, thermal.h's order: the truth an observer is held to. */
void native_nodes(double *out)
{
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    out[i] = (double)native_n.heat.th.t[i];
  }
}

/** The heat's clock, thermal s per virtual s: 1 until the rig sets the world's
    (coaxial.model.thermal.HASTE) with the board's observer's (thermal op 13). */
/** The world's room under this board: its ambient, C, air path and capacity scaled - a
    situation, laid on as the stand-in lays its own. */
void native_room(double ambient, double air, double capacity)
{
  world_heat_room(&native_n.heat, (float)ambient, (float)air, (float)capacity);
}

/** This board's heat mounted in `app`, thermal_app_t. */
void native_application(int app)
{
  world_heat_application(&native_n.heat, (thermal_app_t)app);
}

/** The frame flown through the air at `m_s`, m/s: this board's heat's truth in it. */
void native_airspeed(double m_s)
{
  native_n.airspeed = (float)m_s;
}

void native_haste(double haste)
{
  native_n.haste = (isfinite(haste) && (haste > 0.0) && (haste <= 1e4)) ? (float)haste : 1.0f;
}

/** The master's common-mode pilot on the bus: its amplifier's amplitude, V (0 none), and Hz;
    the far end's 100 kHz common mode, V. */
void native_pilot(double volts, double hz, double noise)
{
  native_sto_to();
  native_n.pilot[0] = (float)volts;
  native_n.pilot[1] = (float)hz;
  native_n.pilot[2] = (float)noise;
}

/** The link a board without a world sits on, V: a world's plant sets its own. */
void native_link(double volts)
{
  native_afe_state.dc = volts;
}

/** The magnet's angle as the host puts it, degrees, the plant's no longer. */
void native_angle(double degrees)
{
  native_w.degrees = degrees;
  native_w.set = true;
}

/* The handover slot a bootloader leaves (boot_hand_t), native_hand's; board_boot.c's reading
   of it below - its image header takes the linker's addresses. */
static struct
{
  bool    assigned;
  uint8_t unit;
  uint8_t position;
  uint8_t flags;
} h;

/** What a bootloader leaves this board in the slot, before native_open: its unit, its
    position down the limb, its flags (BOOT_FLAG_TERMINATE). */
void native_hand(uint8_t unit, uint8_t position, uint8_t flags)
{
  h.assigned = true;
  h.unit = unit;
  h.position = position;
  h.flags = flags;
}

void Board_BootInit(void)
{
  if (h.assigned)                    /* else no bootloader assigned anything */
  {
    (void)modbus_map_set_unit_id(h.unit);
    Board_SetTermination((h.flags & BOOT_FLAG_TERMINATE) != 0U);
  }
}

board_identity_t Board_Identity(void)
{
  board_identity_t id;

  (void)memset(&id, 0, sizeof id);
  id.assigned = h.assigned;
  id.type = BOARD_BOOT_TYPE;
  id.unit = modbus_map_unit_id();
  id.position = h.assigned ? h.position : 0U;
  id.flags = h.assigned ? h.flags : 0U;
  return id;
}

/** Power on: the fake board's stack, TIM1 as CubeMX leaves it, then the board's init in
    main()'s order. */
void native_open(void)
{
  (void)memset(&native_n, 0, sizeof native_n);
  (void)memset(&native_w, 0, sizeof native_w);
  native_body_clear();
  (void)memset(&native_tim1, 0, sizeof native_tim1);
  (void)memset(&native_tim7, 0, sizeof native_tim7);
  (void)memset(&native_rcc, 0, sizeof native_rcc);
  native_adc_open();
  native_primask = 0U;
  world_afe_init(&native_afe_state);
  world_heat_init(&native_n.heat, HEAT_AMBIENT_C);
  world_sto_init(&native_n.sto);
  native_n.pilot[0] = PILOT_V;
  native_n.pilot[1] = PILOT_HZ;
  native_n.haste = 1.0f;
  native_n.seen.afe_c = HEAT_AMBIENT_C;
  native_n.seen.mcu_c = HEAT_AMBIENT_C;
  native_n.seen.ntc_c = HEAT_AMBIENT_C;
  native_afe_state.die_c = HEAT_AMBIENT_C;
  native_afe_state.ntc_c = HEAT_AMBIENT_C;
  native_ts_cal[0] = (uint16_t)lround(world_afe_die_volts(&native_afe_state, (double)TEMPSENSOR_CAL1_TEMP)
                                      / native_afe_state.ref * NATIVE_FULL_CODE);
  native_ts_cal[1] = (uint16_t)lround(world_afe_die_volts(&native_afe_state, (double)TEMPSENSOR_CAL2_TEMP)
                                      / native_afe_state.ref * NATIVE_FULL_CODE);
  native_n.tick_at = native_cycles_per_ms();
  native_io_open();
  a1335_open();
  bno085_open();

  fake_open();
  RCC->APB2ENR = RCC_APB2ENR_TIM1EN;
  TIM1->CR1 = TIM_CR1_CMS | TIM_CR1_ARPE;
  TIM1->ARR = NATIVE_ARR;
  TIM1->RCR = NATIVE_RCR;
  TIM1->BDTR = NATIVE_DTG | TIM_BDTR_BKE;
  native_n.rep = NATIVE_RCR;
  (void)Board_PwmInit();
  native_reconcile();
  native_n.edge = EDGE_OVERFLOW;
  native_n.edge_at = (uint64_t)NATIVE_ARR * NATIVE_TICK_CYCLES;
  (void)Board_PwmSetDeadTime(Board_Cal()->deadtime_ns);
  (void)Board_PwmSetDeadTimeSkew((int8_t)Board_Cal()->deadtime_skew);
  Board_DriveInit();
  (void)Board_SyncDisarm();
}

/** `us` of the board's time. */
void native_run(uint32_t us)
{
  fake_advance(us);
}

/** The board's clock on to `us` since native_open, if it stands short of it: a limb's boards
    run to one time, none drifting by what its own reads added. */
void native_run_to(uint64_t us)
{
  const uint64_t per_us = native_cycles_per_us();
  const uint64_t at = (us <= (UINT64_MAX / per_us)) ? (us * per_us) : UINT64_MAX;

  if (at > native_n.cycles)
  {
    uint64_t rem = (at - native_n.cycles + per_us - 1U) / per_us;
    while (rem > 0U)
    {
      const uint32_t chunk = (rem > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)rem;
      fake_advance(chunk);
      rem -= (uint64_t)chunk;
    }
  }
}

/** A limb's boards - each its own copy of this library, `run_to` their native_run_to - from
    `from` to `to` us together, `step` us at a time, in one call: a call a step held a board
    to 21 % of real time. */
void native_lockstep(void (*const *run_to)(uint64_t us), int boards, uint64_t from, uint64_t to,
                     uint64_t step)
{
  uint64_t at = from;

  if (step == 0U)
  {
    step = (to > from) ? (to - from) : 1U;
  }
  while (at < to)
  {
    at = ((to - at) > step) ? (at + step) : to;
    for (int k = 0; k < boards; k++)
    {
      run_to[k](at);
    }
  }
}

/** The board's clock since native_open, s. */
double native_seconds(void)
{
  return (double)__atomic_load_n(&native_n.cycles, __ATOMIC_RELAXED) / (double)SystemCoreClock;
}

void native_body_set_motor(double pole_pairs, double vdc)
{
  native_w.pole_pairs = (pole_pairs > 0.0) ? pole_pairs : 1.0;
  native_afe_state.dc = vdc;
}

void native_body_set_kinematics(double theta_mech, double omega_mech, double vdc)
{
  native_w.mechanical = theta_mech;
  native_w.speed = omega_mech;
  native_w.posed = true;
  native_afe_state.dc = vdc;
}

double native_afe_v_per_a(void)
{
  return native_afe_state.v_per_a;
}

double native_ntc_celsius(void)
{
  return (double)native_n.seen.ntc_c;
}
