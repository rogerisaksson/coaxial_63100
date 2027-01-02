/** world_emu.c - One world and a plant a board, flat, for the emulator's bridge to call. */

/* A process's world: board/emu/Coaxial63100_Plant.cs loads this library once per Renode and
   each emulated board steps its own plant on it, so a limb's boards share one body. Scalars,
   rows of floats and world.h's own structs in, their bytes as C lays them: nothing for P/Invoke
   to marshal. */
#include "world.h"
#include "world_heat.h"
#include "world_parts.h"
#include "world_sto.h"

#include <math.h>
#include <string.h>

/* m/s2, machine/library/world.toml's g_m_s2, till a world's file states its own. */
#define EMU_DEFAULT_GRAVITY 9.81f

uint32_t emu_mirror_bytes(uint32_t which);
void    emu_world_reset(int motors);
void    emu_world_body(const world_body_t *body);
void    emu_world_load(int i, const world_load_t *load);
void    emu_world_drag(int i, float k_drag, float torque);
void    emu_world_model(int i, float j, float b, float load);
void    emu_plant_reset(int i);
void    emu_plant_attach(int i, const world_pmsm_t *motor);
void    emu_plant_step(int i, float d0, float d1, float d2, int driven, float ts, float *out);
void    emu_world_motor(int i, float shaft, float speed);
void    emu_world_advance(double t);
void    emu_plant_state(int i, float *out);
void    emu_world_state(float *out);
void    emu_heat_reset(int i, float ambient);
void    emu_heat_room(int i, float ambient, float air, float capacity);
void    emu_heat_application(int i, int app);
void    emu_heat_step(int i, float dt, const float *in, float *out);
void    emu_sto_reset(int i);
void    emu_sto_step(int i, float dt, const float *in, int edges, const float *at, float *out);
int     emu_sto_held(int i);
void    emu_afe_init(int i);
void    emu_afe_reset(int i);
void    emu_afe_draw(int i, uint32_t seed);
void    emu_afe_set(int i, int field, double value);
double  emu_afe_volts(int i, int pin);
double  emu_afe_die_volts(int i, double celsius);
void    emu_a1335_open(int i);
void    emu_a1335_reset(int i);
void    emu_a1335_select(int i, int level, int powered, double degrees, double celsius);
uint8_t emu_a1335_transmit(int i, uint8_t word, int powered);
void    emu_a1335_gauss(int i, double gauss);
void    emu_bno085_open(int i);
void    emu_bno085_reset(int i);
void    emu_bno085_pin(int i, int which, int level, int powered);
uint8_t emu_bno085_transmit(int i, uint8_t byte);
int     emu_bno085_interrupt(int i, int powered);
int     emu_bno085_active(int i);
void    emu_bno085_tick(int i, int powered);
double  emu_bno085_read(int i, int index);
void    emu_bno085_pipe(int i, int index, double value);
void    emu_bno085_rates(int i, double roll, double pitch, double yaw, int piped);

static struct
{
  world_t        world;
  world_load_t   load0[WORLD_MOTORS];
  float          j0[WORLD_MOTORS];
  float          b0[WORLD_MOTORS];
  world_plant_t  plant[WORLD_MOTORS];
  double         t[WORLD_MOTORS];     /* each plant's own time, s */
  bool           attached[WORLD_MOTORS];
  world_heat_t   heat[WORLD_MOTORS];
  world_sto_t    sto[WORLD_MOTORS];
  world_afe_t    afe[WORLD_MOTORS];
  world_a1335_t  a1335[WORLD_MOTORS];
  world_bno085_t bno085[WORLD_MOTORS];
} s;

/** How many bytes a host's mirror `which` has here: the body, a load, a motor; 0 past them. */
uint32_t emu_mirror_bytes(uint32_t which)
{
  static const uint32_t bytes[] = { (uint32_t)sizeof(world_body_t), (uint32_t)sizeof(world_load_t),
                                    (uint32_t)sizeof(world_pmsm_t) };

  return (which < (sizeof(bytes) / sizeof(bytes[0]))) ? bytes[which] : 0U;
}

/** A fresh world of `motors` loads, all free, on the ground. */
void emu_world_reset(int motors)
{
  (void)memset(&s.world, 0, sizeof(s.world));
  (void)memset(s.load0, 0, sizeof(s.load0));
  (void)memset(s.j0, 0, sizeof(s.j0));
  (void)memset(s.b0, 0, sizeof(s.b0));
  (void)memset(s.plant, 0, sizeof(s.plant));
  (void)memset(s.t, 0, sizeof(s.t));
  (void)memset(s.attached, 0, sizeof(s.attached));
  const int clamped = (motors < 0) ? 0 : ((motors > (int)WORLD_MOTORS) ? (int)WORLD_MOTORS : motors);
  s.world.motors = (uint8_t)clamped;
  s.world.body.gravity = EMU_DEFAULT_GRAVITY;
  world_init(&s.world);
}

/** The body the loads carry. */
void emu_world_body(const world_body_t *body)
{
  s.world.body = *body;
}

/** Board `i`'s load as it stands, no torque laid on it yet: what emu_world_model goes back to. */
void emu_world_load(int i, const world_load_t *load)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    s.load0[i] = *load;
    s.load0[i].torque = 0.0f;
    s.world.load[i] = s.load0[i];
  }
}

/** Board `i`'s load laid live: its drag, N m per (rad/s)^2, and a torque against its turning,
    N m - a page's propeller and its stage. */
void emu_world_drag(int i, float k_drag, float torque)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    s.world.load[i].mass = (k_drag == 0.0f) ? 0.0f : s.world.load[i].mass;
    s.world.load[i].k_drag = k_drag;
    s.world.load[i].torque = torque;
  }
}

/** Board `i`'s motor and its load as they were built. */
static void model_as_built(int i)
{
  s.world.load[i] = s.load0[i];
  s.plant[i].j_motor = s.j0[i];
  s.plant[i].motor.p.j = s.j0[i];
  s.plant[i].motor.p.b = s.b0[i];
  s.plant[i].motor.p.load = 0.0f;
}

/** Board `i`'s model parameters laid live: J, b, and load torque - the ones told, or as built where none is or J is
    none a motor has. */
void emu_world_model(int i, float j, float b, float load)
{
  const bool here = (i >= 0) && (i < (int)WORLD_MOTORS);
  const bool built = (isnan(j) && isnan(b) && isnan(load)) || (!isnan(j) && (j <= 0.0f));
  const bool laid = here && !built;

  if (here && built)
  {
    model_as_built(i);
  }
  if (laid && !isnan(j) && (j > 0.0f))
  {
    s.plant[i].j_motor = j;
    s.plant[i].motor.p.j = j;
    s.world.load[i].inertia = 0.0f;
  }
  if (laid && !isnan(b) && (b >= 0.0f))
  {
    s.plant[i].motor.p.b = b;
    s.world.load[i].damping = 0.0f;
  }
  if (laid && !isnan(load))
  {
    s.world.load[i].mass = 0.0f;
    s.world.load[i].k_drag = 0.0f;
    s.world.load[i].torque = load;
    s.plant[i].motor.p.load = load;
  }
}

/** Board `i`'s rotor back to rest at theta0. */
void emu_plant_reset(int i)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS) && s.attached[i])
  {
    drive_model_init(&s.plant[i].motor);
    s.plant[i].theta_was = s.plant[i].motor.theta;
    s.plant[i].shaft = s.plant[i].motor.theta / s.plant[i].motor.p.pole_pairs;
    world_motor(&s.world, (uint8_t)i, s.plant[i].shaft, 0.0f);
  }
}

/** Board `i`'s motor, in drive_model's terms: its PMSM, the link it runs from. */
void emu_plant_attach(int i, const world_pmsm_t *motor)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    drive_model_params_t p;

    drive_model_defaults(&p);
    p.r = motor->r;
    p.ld = motor->ld;
    p.lq = motor->lq;
    p.lambda = motor->lambda;
    p.pole_pairs = motor->pole_pairs;
    p.j = motor->j;
    p.b = motor->b;
    p.vdc = motor->vdc;
    p.noise = motor->noise;
    s.j0[i] = motor->j;
    s.b0[i] = motor->b;
    world_plant_init(&s.plant[i], &s.world, (uint8_t)i, &p);
    s.attached[i] = true;
  }
}

/** Board `i`'s period: the phase currents and the link into `out` (i_a, i_b, i_c, vdc). */
void emu_plant_step(int i, float d0, float d1, float d2, int driven, float ts, float *out)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS) && s.attached[i])
  {
    const float duty[DRIVE_PHASES] = { d0, d1, d2 };
    drive_sample_t sample;

    world_plant_step(&s.plant[i], duty, driven != 0, ts, &sample);
    s.t[i] += (double)ts;
    world_advance(&s.world, s.t[i]);
    out[0] = sample.i[0];
    out[1] = sample.i[1];
    out[2] = sample.i[2];
    out[3] = sample.vdc;
  }
  else
  {
    out[3] = 0.0f;
    out[2] = 0.0f;
    out[1] = 0.0f;
    out[0] = 0.0f;
  }
}

/** A load's motion set from outside, a board's plant not stepping it: a test, a script. */
void emu_world_motor(int i, float shaft, float speed)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_motor(&s.world, (uint8_t)i, shaft, speed);
  }
}

/** The body brought to `t`, s. */
void emu_world_advance(double t)
{
  world_advance(&s.world, t);
}

/** Board `i`'s shaft: [angle rad electrical, speed rad/s mechanical, load's output]. */
void emu_plant_state(int i, float *out)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    const world_plant_t *p = &s.plant[i];

    out[0] = p->motor.theta;
    out[1] = (p->motor.p.pole_pairs > 0.0f) ? (p->motor.omega / p->motor.p.pole_pairs) : 0.0f;
    out[2] = world_output(&s.world, (uint8_t)i);
  }
  else
  {
    out[0] = 0.0f;
    out[1] = 0.0f;
    out[2] = 0.0f;
  }
}

/** The body: [height m, climb m/s, velocity m/s, distance m, time s]. */
void emu_world_state(float *out)
{
  out[0] = s.world.height;
  out[1] = s.world.climb;
  out[2] = s.world.velocity;
  out[3] = s.world.distance;
  out[4] = (float)s.world.t;
}

/** Board `i`'s heat, every node at `ambient`, C. */
void emu_heat_reset(int i, float ambient)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_heat_init(&s.heat[i], ambient);
  }
}

/** Board `i`'s room: `ambient`, C, its air path and laminate capacity scaled - a situation's
    (world_heat_room). */
void emu_heat_room(int i, float ambient, float air, float capacity)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_heat_room(&s.heat[i], ambient, air, capacity);
  }
}

/** Board `i`'s heat mounted in `app`, thermal_app_t (world_heat_application). */
void emu_heat_application(int i, int app)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_heat_application(&s.heat[i], (thermal_app_t)app);
  }
}

/** Board `i`'s heat on `dt` s. in, its thermal_load_t a row of EMU_HEAT_IN: AFE_ON, MOE, the
    three duties, the legs' mean squares (A^2), the link (V), the shaft (rpm), the frame's airspeed
    (m/s), the link's amps (<0 off the legs'), the dead time (s), the legs' amps (A); out: the
    NTC's element, the MCU's die, the A1335's die (C). */
void emu_heat_step(int i, float dt, const float *in, float *out)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    thermal_load_t load;
    thermal_sense_t seen;

    (void)memset(&load, 0, sizeof(load));
    load.afe_on = in[0] != 0.0f;
    load.switching = in[1] != 0.0f;
    for (int k = 0; k < 3; k++)
    {
      load.duty[k] = in[2 + k];
      load.phase_sq[k] = in[5 + k];
    }
    load.link_volts = in[8];
    load.speed_rpm = in[9];
    load.airspeed_m_s = in[10];
    load.link_amps = in[11];
    load.t_dead_s = in[12];
    for (int k = 0; k < 3; k++)
    {
      load.phase_amps[k] = in[13 + k];
    }
    world_heat_step(&s.heat[i], &load, dt, &seen);
    out[0] = seen.ntc_c;
    out[1] = seen.mcu_c;
    out[2] = seen.afe_c;
  }
}

/** Board `i`'s STO chain at rest: its bus just powered, the master's coupling caps charged. */
void emu_sto_reset(int i)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_sto_init(&s.sto[i]);
  }
}

/** Board `i`'s STO chain on `dt` s. in: the master's pilot, amplitude V and Hz, the far end's
    100 kHz common mode (V), the link (V), +5 (AFE_ON), PA10 at the step's start; `edges` PA10's
    edges within the step at `at`, s from its start (NULL: spread); out: Cinj, Clevel, RESET,
    FAULTOUT, +15V7 (V). */
void emu_sto_step(int i, float dt, const float *in, int edges, const float *at, float *out)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    const world_sto_in_t chain =
    {
      in[0], in[1], in[2], in[3], in[4] != 0.0f, in[5] != 0.0f,
      (edges > 0) ? (uint32_t)edges : 0U, at
    };
    world_sto_out_t pins;

    world_sto_step(&s.sto[i], &chain, dt, &pins);
    out[0] = pins.cinj;
    out[1] = pins.clevel;
    out[2] = pins.reset;
    out[3] = pins.faultout;
    out[4] = pins.vgate;
  }
}

/** Whether board `i`'s STO chain is held: its last step's outputs its windows' means, and a step
    on its regime skips its substeps. */
int emu_sto_held(int i)
{
  int held = 0;

  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    held = s.sto[i].held ? 1 : 0;
  }
  return held;
}

/** Board `i`'s analog front end: init, reset, seed draw, field write and pin read. */
void emu_afe_init(int i)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_afe_init(&s.afe[i]);
  }
}

void emu_afe_reset(int i)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_afe_reset(&s.afe[i]);
  }
}

void emu_afe_draw(int i, uint32_t seed)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_afe_draw(&s.afe[i], seed);
  }
}

/* The front end's fields by number, in the order board/emu/Coaxial63100_AFE.cs sets them. */
enum
{
  AFE_POWERED = 0,
  AFE_AMPS_U,
  AFE_AMPS_V,
  AFE_AMPS_W,
  AFE_DC,
  AFE_NTC_C,
  AFE_DIE_C,
  AFE_RAIL5,
  AFE_GATE,
  AFE_CLEVEL,
  AFE_CINJ,
  AFE_REF,
  AFE_V_PER_A,
  AFE_ZERO_V,
  AFE_GAIN_SIGMA,
  AFE_ZERO_SIGMA,
  AFE_BUS_SIGMA,
  AFE_BUS_TOP,
  AFE_BUS_BOTTOM,
  AFE_NTC_R25,
  AFE_NTC_BETA,
  AFE_NTC_FIXED,
  AFE_R5_TOP,
  AFE_R5_BOTTOM,
  AFE_GATE_TOP,
  AFE_GATE_BOTTOM,
  AFE_DIE_AT30,
  AFE_DIE_PER_K,
  AFE_NOISE
};

void emu_afe_set(int i, int field, double value)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_afe_t *a = &s.afe[i];

    switch (field)
    {
      case AFE_POWERED: a->powered = (value != 0.0); break;
      case AFE_AMPS_U: a->amps[0] = value; break;
      case AFE_AMPS_V: a->amps[1] = value; break;
      case AFE_AMPS_W: a->amps[2] = value; break;
      case AFE_DC: a->dc = value; break;
      case AFE_NTC_C: a->ntc_c = value; break;
      case AFE_DIE_C: a->die_c = value; break;
      case AFE_RAIL5: a->rail5 = value; break;
      case AFE_GATE: a->gate = value; break;
      case AFE_CLEVEL: a->clevel = value; break;
      case AFE_CINJ: a->cinj = value; break;
      case AFE_REF: a->ref = value; break;
      case AFE_V_PER_A: a->v_per_a = value; break;
      case AFE_ZERO_V: a->zero_v = value; break;
      case AFE_GAIN_SIGMA: a->gain_sigma = value; world_afe_draw(a, a->seed); break;
      case AFE_ZERO_SIGMA: a->zero_sigma = value; world_afe_draw(a, a->seed); break;
      case AFE_BUS_SIGMA: a->bus_sigma = value; world_afe_draw(a, a->seed); break;
      case AFE_BUS_TOP: a->bus_top = value; break;
      case AFE_BUS_BOTTOM: a->bus_bottom = value; break;
      case AFE_NTC_R25: a->ntc_r25 = value; break;
      case AFE_NTC_BETA: a->ntc_beta = value; break;
      case AFE_NTC_FIXED: a->ntc_fixed = value; break;
      case AFE_R5_TOP: a->r5_top = value; break;
      case AFE_R5_BOTTOM: a->r5_bottom = value; break;
      case AFE_GATE_TOP: a->gate_top = value; break;
      case AFE_GATE_BOTTOM: a->gate_bottom = value; break;
      case AFE_DIE_AT30: a->die_at30 = value; break;
      case AFE_DIE_PER_K: a->die_per_k = value; break;
      case AFE_NOISE: a->noise = value; break;
      default: break;
    }
  }
}

double emu_afe_volts(int i, int pin)
{
  return ((i >= 0) && (i < (int)WORLD_MOTORS)) ? world_afe_volts(&s.afe[i], (world_pin_t)pin) : 0.0;
}

double emu_afe_die_volts(int i, double celsius)
{
  return ((i >= 0) && (i < (int)WORLD_MOTORS)) ? world_afe_die_volts(&s.afe[i], celsius) : 0.0;
}

/** Board `i`'s A1335 on SPI4. */
void emu_a1335_open(int i)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_a1335_open(&s.a1335[i]);
  }
}

void emu_a1335_reset(int i)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_a1335_reset(&s.a1335[i]);
  }
}

void emu_a1335_select(int i, int level, int powered, double degrees, double celsius)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_a1335_select(&s.a1335[i], level != 0, powered != 0, degrees, celsius);
  }
}

uint8_t emu_a1335_transmit(int i, uint8_t word, int powered)
{
  return ((i >= 0) && (i < (int)WORLD_MOTORS)) ? world_a1335_transmit(&s.a1335[i], word, powered != 0) : 0U;
}

void emu_a1335_gauss(int i, double gauss)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    s.a1335[i].gauss = gauss;
  }
}

/** Board `i`'s BNO085 on SPI2. */
void emu_bno085_open(int i)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_bno085_open(&s.bno085[i]);
  }
}

void emu_bno085_reset(int i)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_bno085_reset(&s.bno085[i]);
  }
}

void emu_bno085_pin(int i, int which, int level, int powered)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_bno085_pin(&s.bno085[i], (uint8_t)which, level != 0, powered != 0);
  }
}

uint8_t emu_bno085_transmit(int i, uint8_t byte)
{
  return ((i >= 0) && (i < (int)WORLD_MOTORS)) ? world_bno085_transmit(&s.bno085[i], byte) : 0U;
}

int emu_bno085_interrupt(int i, int powered)
{
  int line = 1;

  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    line = world_bno085_interrupt(&s.bno085[i], powered != 0) ? 1 : 0;
  }
  return line;
}

int emu_bno085_active(int i)
{
  int active = 0;

  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    active = world_bno085_active(&s.bno085[i]) ? 1 : 0;
  }
  return active;
}

void emu_bno085_tick(int i, int powered)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_bno085_tick(&s.bno085[i], powered != 0);
  }
}

double emu_bno085_read(int i, int index)
{
  return ((i >= 0) && (i < (int)WORLD_MOTORS)) ? world_bno085_read(&s.bno085[i], index) : 0.0;
}

void emu_bno085_pipe(int i, int index, double value)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    world_bno085_pipe(&s.bno085[i], index, value);
  }
}

void emu_bno085_rates(int i, double roll, double pitch, double yaw, int piped)
{
  if ((i >= 0) && (i < (int)WORLD_MOTORS))
  {
    s.bno085[i].roll_rate = roll;
    s.bno085[i].pitch_rate = pitch;
    s.bno085[i].yaw_rate = yaw;
    s.bno085[i].piped = (piped != 0);
  }
}

