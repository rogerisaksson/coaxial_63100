/** world_servo.h - Model servos as bought: each its PWM frame held, its dead band, its speed under load. */
#ifndef WORLD_SERVO_H
#define WORLD_SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

/** The most servos one bank holds: a craft's surfaces, swashplate and tail. */
#define WORLD_SERVOS 16U

/** A bank of servos, a column each, by its index (machine/body/servo.py the twin). */
typedef struct
{
  float pos[WORLD_SERVOS];   /**< the output's angle, rad */
  float held[WORLD_SERVOS];  /**< the command its last frame brought, rad */
  float since[WORLD_SERVOS]; /**< s since that frame */
  float rate[WORLD_SERVOS];  /**< its no-load speed on its bus, rad/s */
  float stall[WORLD_SERVOS]; /**< its stall torque on its bus, N m */
  float band[WORLD_SERVOS];  /**< its dead band's width, rad */
  float frame[WORLD_SERVOS]; /**< its PWM frame, s */
  unsigned count;
} world_servo_t;

/** `count` servos (at most WORLD_SERVOS) at `at`, rad, each as `rate`, `stall`, `band` and
    `frame` name it; the first step takes the command then. */
void world_servo_init(world_servo_t *s, unsigned count, const float *rate, const float *stall,
                      const float *band, const float *frame, const float *at);

/** `dt` s on: a frame due takes `cmd`, rad; an output off its command by more than half its band
    turns toward it at its speed under `load`, N m either way, on the line from no-load to stall;
    the outputs into `out`, rad. */
void world_servo_step(world_servo_t *s, float dt, const float *cmd, const float *load, float *out);

#ifdef __cplusplus
}
#endif

#endif /* WORLD_SERVO_H */
