/** world_servo.c - Model servos as bought, a bank stepped as columns (machine/body/servo.py the twin). */
#include "world_servo.h"

#include <math.h>
#include <stdbool.h>

void world_servo_init(world_servo_t *s, unsigned count, const float *rate, const float *stall,
                      const float *band, const float *frame, const float *at)
{
  s->count = (count < WORLD_SERVOS) ? count : WORLD_SERVOS;
  for (unsigned i = 0U; i < s->count; i++)
  {
    s->pos[i] = at[i];
    s->held[i] = at[i];
    s->since[i] = frame[i];
    s->rate[i] = rate[i];
    s->stall[i] = stall[i];
    s->band[i] = band[i];
    s->frame[i] = frame[i];
  }
}

void world_servo_step(world_servo_t *s, float dt, const float *cmd, const float *load, float *out)
{
  for (unsigned i = 0U; i < s->count; i++)
  {
    const float since = s->since[i] + dt;
    const bool due = since >= s->frame[i];
    s->held[i] = due ? cmd[i] : s->held[i];
    s->since[i] = due ? (since - s->frame[i]) : since;
    const float e = s->held[i] - s->pos[i];
    const float share = (s->stall[i] > 0.0f) ? (1.0f - (fabsf(load[i]) / s->stall[i])) : 0.0f;
    const float speed = s->rate[i] * fmaxf(0.0f, share);
    const float reach = speed * dt;
    const float step = fminf(fmaxf(e, -reach), reach);
    s->pos[i] = s->pos[i] + ((fabsf(e) > (0.5f * s->band[i])) ? step : 0.0f);
    out[i] = s->pos[i];
  }
}
