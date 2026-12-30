/** world.c - The loads a machine's motors turn and the body they carry, stepped with them. */
#include "world.h"
#include "board_units.h"

#include <math.h>
#include <string.h>

/* The body's integration step, s: a lift's height and a vehicle's distance change slowly
   against a PWM period, so they are stepped at most this long at a time. */
#define WORLD_STEP_S 0.001

static float sign_of(float x)
{
  return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
}

static float gear_of(const world_load_t *l)
{
  return (l->gear > 0.0f) ? l->gear : 1.0f;
}

/* The wheels sharing the vehicle. */
static uint8_t wheels(const world_t *w)
{
  const uint8_t nm = (w->motors <= WORLD_MOTORS) ? w->motors : WORLD_MOTORS;
  uint8_t       n = 0U;

  for (uint8_t i = 0U; i < nm; i++)
  {
    n = (uint8_t)(n + ((w->load[i].kind == (uint8_t)WORLD_WHEEL) ? 1U : 0U));
  }
  return n;
}

/* The rider's push now: steady, or a kick for `duty` of every `period`. */
static float rider(const world_t *w)
{
  const world_body_t *b = &w->body;
  float               push;

  if (b->period <= 0.0f)
  {
    push = b->rider;
  }
  else
  {
    const float into = (float)fmod(w->t, (double)b->period);

    push = (into < (b->duty * b->period)) ? b->rider : 0.0f;
  }
  return push;
}

/* What holds the vehicle back at `v`, N: the slope, the rolling, the air, less the rider. */
static float resistance(const world_t *w, float v)
{
  const world_body_t *b = &w->body;

  return (b->mass * b->gravity * (sinf(b->slope) + (b->crr * cosf(b->slope) * sign_of(v))))
         + (0.5f * b->rho * b->cda * v * fabsf(v)) - rider(w);
}

void world_init(world_t *w)
{
  w->t = 0.0;
  (void)memset(w->shaft, 0, sizeof(w->shaft));
  (void)memset(w->speed, 0, sizeof(w->speed));
  w->climb = 0.0f;
  w->height = 0.0f;
  w->distance = 0.0f;
  w->velocity = 0.0f;
}

/** A wheel rigid on the road: its share of the vehicle's resistance and of its mass, through its gear `g`, at the
    motor's speed `wm`. */
static void wheel_load(const world_t *w, const world_load_t *l, float wm, float g, float *torque, float *inertia)
{
  const float n = (float)wheels(w);
  const float v = wm / g * l->radius;

  if (n > 0.0f)
  {
    *torque = (resistance(w, v) * l->radius / (g * n)) + (l->damping * wm / (g * g));
    *inertia = (l->inertia + (w->body.mass * l->radius * l->radius / n)) / (g * g);
  }
  else
  {
    *torque = l->damping * wm / (g * g);
    *inertia = l->inertia / (g * g);
  }
}

void world_load(const world_t *w, uint8_t i, float *torque, float *inertia)
{
  *torque = 0.0f;
  *inertia = 0.0f;
  if (i < WORLD_MOTORS)
  {
    const world_load_t *l = &w->load[i];
    const float g = gear_of(l);
    const float wm = w->speed[i];
    switch (l->kind)
    {
      case WORLD_JOINT:
      {
        /* Gravity turns the link back towards hanging; the gear divides it at the shaft. */
        const float q = l->angle + (w->shaft[i] / g);

        *torque = ((l->mass * w->body.gravity * l->arm * sinf(q)) + (l->damping * wm / g)) / g;
        *inertia = l->inertia / (g * g);
        break;
      }
      case WORLD_ROTOR:
        *torque = (l->k_drag * wm * fabsf(wm)) + (l->damping * wm);
        *inertia = l->inertia;
        break;
      case WORLD_WHEEL:
        wheel_load(w, l, wm, g, torque, inertia);
        break;
      default:
        break;
    }
    *torque += l->torque;
  }
}

void world_motor(world_t *w, uint8_t i, float shaft, float speed)
{
  if (i < WORLD_MOTORS)
  {
    w->shaft[i] = shaft;
    w->speed[i] = speed;
  }
}

static float thrust(const world_t *w, uint8_t i)
{
  const world_load_t *l = &w->load[i];

  return (l->kind == (uint8_t)WORLD_ROTOR) ? (l->k_thrust * w->speed[i] * w->speed[i]) : 0.0f;
}

static float vehicle_speed(const world_t *w)
{
  const uint8_t nm = (w->motors <= WORLD_MOTORS) ? w->motors : WORLD_MOTORS;
  float         sum = 0.0f;
  uint8_t       n = 0U;

  for (uint8_t i = 0U; i < nm; i++)
  {
    if (w->load[i].kind == (uint8_t)WORLD_WHEEL)
    {
      sum += w->speed[i] / gear_of(&w->load[i]) * w->load[i].radius;
      n++;
    }
  }
  return (n > 0U) ? (sum / (float)n) : 0.0f;
}

/** The lifted body's climb over `dt`: on the ground, the ground holds the weight until the thrust lifts it. */
static void body_lifted(world_t *w, float dt)
{
  const uint8_t nm = (w->motors <= WORLD_MOTORS) ? w->motors : WORLD_MOTORS;
  float         up = 0.0f;

  for (uint8_t i = 0U; i < nm; i++)
  {
    up += thrust(w, i);
  }
  const float a = ((w->body.mass > 0.0f) ? (up / w->body.mass) : 0.0f) - w->body.gravity;

  w->climb += a * dt;
  w->height += w->climb * dt;
  if (w->height <= 0.0f)
  {
    w->height = 0.0f;
    w->climb = (w->climb > 0.0f) ? w->climb : 0.0f;
  }
}

/** The body moved over `dt`, by its kind: of a body on the ground nothing moves but the loads. */
static void body_moved(world_t *w, float dt)
{
  if (w->body.kind == (uint8_t)WORLD_LIFT)
  {
    body_lifted(w, dt);
  }
  else if (w->body.kind == (uint8_t)WORLD_VEHICLE)
  {
    w->velocity = vehicle_speed(w);
    w->distance += w->velocity * dt;
  }
  else
  {
    /* a ground body */
  }
}

void world_advance(world_t *w, double t)
{
  const bool told = isfinite(t) != 0;

  while (told && (w->t < t))
  {
    const double left = t - w->t;
    const double step = (left < (double)WORLD_STEP_S) ? left : (double)WORLD_STEP_S;

    body_moved(w, (float)step);
    /* a step under the clock's own resolution: there at once */
    w->t = ((w->t + step) > w->t) ? (w->t + step) : t;
  }
}

float world_output(const world_t *w, uint8_t i)
{
  float out = 0.0f;

  if (i < WORLD_MOTORS)
  {
    const world_load_t *l = &w->load[i];

    switch (l->kind)
    {
      case WORLD_JOINT:
        out = l->angle + (w->shaft[i] / gear_of(l));
        break;
      case WORLD_ROTOR:
        out = thrust(w, i);
        break;
      case WORLD_WHEEL:
        out = w->speed[i] / gear_of(l) * l->radius;
        break;
      default:
        out = w->shaft[i];
        break;
    }
  }
  return out;
}

/* ---- a board's motor on its load ------------------------------------- */

/* A turn's difference folded into (-pi, pi]: how far the rotor went in one period. */
static float moved(float now, float was)
{
  const float d = now - was;

  return d - (TWO_PI_F * nearbyintf(d * (1.0f / TWO_PI_F)));
}

void world_plant_init(world_plant_t *p, world_t *w, uint8_t index,
                      const drive_model_params_t *motor)
{
  (void)memset(p, 0, sizeof(*p));
  p->motor.p = *motor;
  drive_model_init(&p->motor);
  p->world = w;
  p->index = index;
  p->j_motor = motor->j;
  p->theta_was = p->motor.theta;
  if ((index < WORLD_MOTORS) && (index >= w->motors))
  {
    w->motors = (uint8_t)(index + 1U);
  }
}

void world_plant_step(world_plant_t *p, const float *duty, bool driven, float ts,
                      drive_sample_t *out)
{
  float torque;
  float inertia;

  world_load(p->world, p->index, &torque, &inertia);
  p->motor.p.load = torque;
  p->motor.p.j = p->j_motor + inertia;

  /* The shunts at the top of the period, then the period at what the firmware wrote. */
  drive_model_sample(&p->motor, out);
  if (driven)
  {
    drive_model_advance(&p->motor, duty, ts);
  }
  else
  {
    drive_model_coast(&p->motor, ts);
  }

  p->shaft += moved(p->motor.theta, p->theta_was) / p->motor.p.pole_pairs;
  p->theta_was = p->motor.theta;
  world_motor(p->world, p->index, p->shaft, p->motor.omega / p->motor.p.pole_pairs);
}
