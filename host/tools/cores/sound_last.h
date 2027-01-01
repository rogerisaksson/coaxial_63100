/** sound_last.h - the last step of every sound: what lies under and over what is heard, softly let go. */
#ifndef SOUND_LAST_H
#define SOUND_LAST_H

#include <stddef.h>
#include <stdint.h>

/* The two sides, and the pairs of poles one after another: two under what is heard, two over it. */
#define SL_SIDES 2U
#define SL_PAIRS 4U
#define SL_LANES (SL_SIDES * SL_PAIRS)

/** Every pair of both sides at once, each of what the one before it let through a sample ago. */
typedef struct
{
  float turn[SL_LANES]; /* its turn a sample, its half's tangent */
  float damp[SL_LANES]; /* one over its Q */
  float part[SL_LANES]; /* one over its whole */
  float over[SL_LANES]; /* whether it gives what is over it, one, or what is under it, none */
  float low1[SL_LANES];
  float low2[SL_LANES];
  float passed[SL_LANES];
} sl_last_t;

size_t sl_bytes(void);
/** The step begun, silent, at `rate` samples a second. */
void sl_begin(sl_last_t *last, double rate);
/** `frames` samples, left and right each, let through it in their place, within one either way. */
void sl_let(sl_last_t *last, float *x, size_t frames);

#endif
