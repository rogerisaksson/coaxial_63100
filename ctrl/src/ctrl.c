/** ctrl.c - machine.rig.parts and a feedback, step for step (ctrl.h). */
#include "ctrl.h"
#include "board_units.h"

#include <math.h>
#include <string.h>

const char *const ctrl_kind_names[CTRL_KINDS] = {
  "", "Gain", "Slew", "Wrap", "LowPass", "SpeedKalman", "PI", "AngleHold", "Direct", "SpeedPI",
  "Eso", "Rate"
};

const uint8_t ctrl_kind_params[CTRL_KINDS] = { 0U, 1U, 1U, 1U, 1U, 5U, 3U, 5U, 1U, 7U, 2U, 1U };

static float clamp(float v, float limit)
{
  return (v > limit) ? limit : ((v < -limit) ? -limit : v);
}

bool ctrl_part_set(ctrl_part_t *part, uint8_t kind, const float *params)
{
  bool known = false;

  if (kind < (uint8_t)CTRL_KINDS)
  {
    (void)memset(part, 0, sizeof(*part));
    part->kind = kind;
    if (params != NULL)
    {
      (void)memcpy(part->p, params, (size_t)ctrl_kind_params[kind] * sizeof(float));
    }
    ctrl_part_reset(part);
    known = true;
  }
  return known;
}

void ctrl_part_reset(ctrl_part_t *part)
{
  part->x = 0.0f;
  part->y = 0.0f;
  part->at = 0.0f;
  part->was = (part->kind == (uint8_t)CTRL_SPEED_KALMAN) ? part->p[4] : 0.0f;
  part->primed = false;
}

/* ---- the steps: one a kind, its part's own state and nothing else ---------------------- */

static float gain(ctrl_part_t *part, float dt, float x)
{
  (void)dt;
  return part->p[0] * x;
}

static float slew(ctrl_part_t *part, float dt, float x)
{
  part->y += clamp(x - part->y, part->p[0] * dt);
  return part->y;
}

static float wrap(ctrl_part_t *part, float dt, float x)
{
  float m = fmodf(x - part->p[0] + 180.0f, 360.0f);

  (void)dt;
  return ((m < 0.0f) ? (m + 360.0f) : m) - 180.0f;
}

static float low_pass(ctrl_part_t *part, float dt, float x)
{
  const float den = part->p[0] + dt;
  if (den > 0.0f)
  {
    part->y += (dt / den) * (x - part->y);
  }
  return part->y;
}

static float rate(ctrl_part_t *part, float dt, float x)
{
  if (part->primed && (dt > 0.0f))
  {
    part->y = part->p[0] * (x - part->was) / dt;
  }
  part->was = x;
  part->primed = true;
  return part->y;
}

static float speed_kalman(ctrl_part_t *part, float dt, float measured, float command)
{
  const float *p = part->p;     /* kt j b q r */
  float gain_k;

  if (part->primed)
  {
    if (fabsf(p[1]) > 0.0f)
    {
      part->y += (dt * ((p[0] * command) - (p[2] * part->y))) / p[1];
    }
    part->was += p[3] * dt;
    const float den = part->was + p[4];
    gain_k = (den > 0.0f) ? (part->was / den) : 0.0f;
    part->y += gain_k * (measured - part->y);
    part->was *= 1.0f - gain_k;
  }
  else
  {
    part->primed = true;
    part->y = measured;
  }
  return part->y;
}

/** machine.rig.parts.Eso: y the angle, x the speed, was the disturbance, rad/s^2; j was out. */
static float eso(ctrl_part_t *part, float dt, float measured, float command)
{
  const float *p = part->p;     /* j wo */
  const float  wo = p[1];
  float        out = 0.0f;

  if (part->primed)
  {
    const float e = measured - part->y;

    part->y += dt * (part->x + (3.0f * wo * e));
    part->x += dt * (command + part->was + (3.0f * wo * wo * e));
    part->was += dt * wo * wo * wo * e;
    out = p[0] * part->was;
  }
  else
  {
    part->primed = true;
    part->y = measured;
  }
  return out;
}

static float pi(ctrl_part_t *part, float dt, float setpoint, float measured, float accel,
                bool held, float most)
{
  const float *p = part->p;     /* kp ki limit */
  const float room = fminf(p[2], most);
  const float e = setpoint - measured;
  float raw;
  float u;

  (void)accel;
  (void)held;
  part->x = fminf(fmaxf(part->x, -room), room);
  raw = (p[0] * e) + part->x;
  u = clamp(raw, p[2]);
  if (u == raw)
  {
    part->x = fminf(fmaxf(part->x + (p[1] * e * dt), -room), room);
  }
  return u;
}

static float angle_hold(ctrl_part_t *part, float dt, float setpoint, float measured, float accel,
                        bool held, float most)
{
  const float *p = part->p;     /* poles theta0 ki trim most */

  (void)accel;
  (void)held;
  (void)most;
  part->x = clamp(part->x + p[2] * (setpoint - measured) * dt, p[3]);
  part->at += clamp(setpoint + part->x - part->at, p[4]);
  return p[1] + (part->at * DEG_TO_RAD_F * p[0]);
}

static float direct(ctrl_part_t *part, float dt, float setpoint, float measured, float accel,
                    bool held, float most)
{
  (void)dt;
  (void)measured;
  (void)accel;
  (void)held;
  (void)most;
  return clamp(setpoint, part->p[0]);
}

static float speed_pi(ctrl_part_t *part, float dt, float setpoint, float measured, float accel,
                      bool held, float most)
{
  const float *p = part->p;     /* hz limit kt j b load_k scale */
  const float room = fminf(p[1], most);
  const float set = setpoint * p[6];
  const float meas = measured * p[6];
  float acc;
  float w0;
  float err;
  float damp;
  float rest;
  float ff;
  float raw;
  float u;

  if (isnan(accel) != 0)
  {
    acc = (dt > 0.0f) ? ((set - part->was) / dt) : 0.0f;
  }
  else
  {
    acc = accel * p[6];
  }
  part->was = set;
  w0 = TWO_PI_F * p[0];
  err = set - meas;
  damp = p[4] + (2.0f * p[5] * fabsf(set));
  /* The sum and the current that turns the rotor as asked, within what the sink carries:
     wound past a drive's clamp - 61 A asked of one holding 45 - a rotor's ask fell 39 rad/s
     in 0.18 s before its current did. */
  rest = ((p[4] * set) + (p[5] * set * fabsf(set))) / p[2];
  part->x = fminf(fmaxf(part->x, -room - rest), room - rest);
  ff = ((p[3] * acc) + (p[4] * set) + (p[5] * set * fabsf(set))) / p[2];
  raw = (((w0 * p[3]) / p[2]) * err) + part->x + ff;
  u = clamp(raw, p[1]);
  if ((u == raw) && !held)
  {
    part->x += ((w0 * damp) / p[2]) * err * dt;
  }
  return u;
}

/* ---- the tables: a slot's step by kind, NULL where the kind passes its input through ------ */

typedef float (*ctrl_filter_fn)(ctrl_part_t *part, float dt, float x);
typedef float (*ctrl_estimate_fn)(ctrl_part_t *part, float dt, float measured, float command);
typedef float (*ctrl_regulate_fn)(ctrl_part_t *part, float dt, float setpoint, float measured,
                                  float accel, bool held, float most);

float ctrl_filter(ctrl_part_t *part, float dt, float x)
{
  static const ctrl_filter_fn FILTERS[CTRL_KINDS] = {
    [CTRL_GAIN] = gain, [CTRL_SLEW] = slew, [CTRL_WRAP] = wrap, [CTRL_LOW_PASS] = low_pass,
    [CTRL_RATE] = rate
  };
  const ctrl_filter_fn step = (part->kind < (uint8_t)CTRL_KINDS) ? FILTERS[part->kind] : NULL;

  return (step != NULL) ? step(part, dt, x) : x;
}

float ctrl_estimate(ctrl_part_t *part, float dt, float measured, float command)
{
  static const ctrl_estimate_fn ESTIMATORS[CTRL_KINDS] = {
    [CTRL_SPEED_KALMAN] = speed_kalman, [CTRL_ESO] = eso
  };
  const ctrl_estimate_fn step = (part->kind < (uint8_t)CTRL_KINDS) ? ESTIMATORS[part->kind]
                                                                  : NULL;

  return (step != NULL) ? step(part, dt, measured, command) : measured;
}

float ctrl_regulate(ctrl_part_t *part, float dt, float setpoint, float measured, float accel,
                    bool held, float most)
{
  static const ctrl_regulate_fn REGULATORS[CTRL_KINDS] = {
    [CTRL_PI] = pi, [CTRL_ANGLE_HOLD] = angle_hold, [CTRL_DIRECT] = direct,
    [CTRL_SPEED_PI] = speed_pi
  };
  const ctrl_regulate_fn step = (part->kind < (uint8_t)CTRL_KINDS) ? REGULATORS[part->kind]
                                                                  : NULL;

  return (step != NULL) ? step(part, dt, setpoint, measured, accel, held, most) : setpoint;
}

void ctrl_feedback_reset(ctrl_feedback_t *f)
{
  ctrl_part_reset(&f->prefilter);
  ctrl_part_reset(&f->measure);
  ctrl_part_reset(&f->estimator);
  ctrl_part_reset(&f->regulator);
  f->command = 0.0f;
  f->estimate = 0.0f;
  f->value = 0.0f;
  f->ref = 0.0f;
}

float ctrl_feedback_step(ctrl_feedback_t *f, float dt, float setpoint, float measured,
                         float most)
{
  f->ref = ctrl_filter(&f->prefilter, dt, setpoint);
  f->value = ctrl_filter(&f->measure, dt, measured);
  f->estimate = ctrl_estimate(&f->estimator, dt, f->value, f->command);
  f->command = ctrl_regulate(&f->regulator, dt, f->ref, f->estimate, NAN, false, most);
  return f->command;
}

uint16_t ctrl_rows_free(const ctrl_runner_t *r)
{
  uint16_t used = (uint16_t)((r->head + CTRL_ROWS - r->tail) % CTRL_ROWS);

  return (uint16_t)(CTRL_ROWS - 1U - used);
}

bool ctrl_rows_push(ctrl_runner_t *r, uint16_t ms, float setpoint)
{
  const uint16_t head = r->head;
  bool           room = false;

  if (ctrl_rows_free(r) != 0U)
  {
    r->row[head].ms = ms;
    r->row[head].setpoint = setpoint;
    r->head = (uint16_t)((head + 1U) % CTRL_ROWS);   /* the row first, then the index */
    room = true;
  }
  return room;
}

float ctrl_rows_seconds(const ctrl_runner_t *r)
{
  float s = (r->playing && (r->left_s > 1e-6f)) ? r->left_s : 0.0f;

  for (uint16_t i = r->tail; i != r->head; i = (uint16_t)((i + 1U) % CTRL_ROWS))
  {
    s += (float)r->row[i].ms * 0.001f;
  }
  return s;
}

void ctrl_rows_clear(ctrl_runner_t *r)
{
  r->tail = r->head;
  r->left_s = 0.0f;
  r->playing = false;
}

float ctrl_runner_step(ctrl_runner_t *r, float dt, float measured, float most)
{
  if (r->left_s <= 1e-6f)
  {
    if (r->playing)
    {
      r->played++;
      r->playing = false;
    }
    if (r->tail != r->head)
    {
      const ctrl_row_t *row = &r->row[r->tail];

      r->setpoint = row->setpoint;
      r->left_s = ((r->left_s < -1e-6f) ? r->left_s : 0.0f) + ((float)row->ms * 0.001f);
      r->playing = true;
      r->tail = (uint16_t)((r->tail + 1U) % CTRL_ROWS);
    }
    else
    {
      r->left_s = 0.0f;
    }
  }
  if (r->playing)
  {
    r->left_s -= dt;
  }
  else
  {
    r->idle++;
  }
  return ctrl_feedback_step(&r->f, dt, r->setpoint, measured, most);
}
