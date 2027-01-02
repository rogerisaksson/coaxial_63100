/** filter.c - The decimating anti-alias chain. */
#include "filter.h"

#include <string.h>

void filter_reset(filter_channel_t *ch)
{
  if (ch != NULL)
  {
    (void)memset(ch, 0, sizeof(*ch));
  }
}

void filter_prime(const filter_design_t *design, filter_channel_t *ch,
                  float value)
{
  if (filter_valid(design) && (ch != NULL))
  {
    ch->box_sum = 0;
    ch->box_n = 0U;
    ch->out_n = 0U;
    ch->taken = 0U;

    float x = value;

    for (uint8_t i = 0U; i < design->sections; i++)
    {
      const filter_biquad_t *s = &design->biquad[i];
      const float den = 1.0f + s->a1 + s->a2;
      /* A section whose poles sum to -1 has no DC gain to solve for; it cannot
         be primed, and zero is what it would settle to anyway. */
      const float y = (den != 0.0f)
                      ? (x * ((s->b0 + s->b1 + s->b2) / den)) : 0.0f;

      ch->s2[i] = (s->b2 * x) - (s->a2 * y);
      ch->s1[i] = (s->b1 * x) - (s->a1 * y) + ch->s2[i];
      x = y;
    }
  }
}

void filter_pass_through(filter_design_t *design)
{
  if (design != NULL)
  {
    (void)memset(design, 0, sizeof(*design));
    design->boxcar = 1U;
    design->decimate = 1U;
    design->sections = 0U;
  }
}

bool filter_valid(const filter_design_t *design)
{
  return (design != NULL) && (design->boxcar > 0U) &&
         (design->decimate > 0U) && (design->sections <= FILTER_MAX_SECTIONS);
}

uint32_t filter_ratio(const filter_design_t *design)
{
  return filter_valid(design) ? ((uint32_t)design->boxcar * (uint32_t)design->decimate) : 1U;
}

/** One section, transposed direct form II. */
static float section_run(const filter_biquad_t *s, float *s1, float *s2,
                         float x)
{
  const float y = (s->b0 * x) + *s1;

  *s1 = (s->b1 * x) - (s->a1 * y) + *s2;
  *s2 = (s->b2 * x) - (s->a2 * y);
  return y;
}

/* The biquads, then the decimation: only now is a sample thrown away -
   after something shaped what would otherwise have folded on top of the
   answer. */
static bool shaped(const filter_design_t *design, filter_channel_t *ch,
                   float x, float *out)
{
  float y = x;
  bool emitted = false;

  for (uint8_t i = 0U; i < design->sections; i++)
  {
    y = section_run(&design->biquad[i], &ch->s1[i], &ch->s2[i], y);
  }
  ch->out_n++;
  if (ch->out_n >= design->decimate)
  {
    ch->out_n = 0U;
    *out = y;
    emitted = true;
  }
  return emitted;
}

bool filter_push_value(const filter_design_t *design, filter_channel_t *ch,
                       float value, float *out)
{
  bool emitted = false;

  if ((ch != NULL) && (out != NULL) && filter_valid(design))
  {
    emitted = shaped(design, ch, value, out);
  }
  return emitted;
}

bool filter_push(const filter_design_t *design, filter_channel_t *ch,
                 int32_t sample, float *out)
{
  const bool taken = (ch != NULL) && (out != NULL) && filter_valid(design);
  bool emitted = false;

  if (taken)
  {
    ch->taken++;

    /* STAGE 1, the only thing that can run at the converter's rate: one add. */
    ch->box_sum += sample;
    ch->box_n++;
  }
  if (taken && (ch->box_n >= design->boxcar))
  {
    const float x = (float)ch->box_sum / (float)design->boxcar;

    ch->box_sum = 0;
    ch->box_n = 0U;

    /* STAGE 2, on the thinned stream where there is time for it. */
    emitted = shaped(design, ch, x, out);
  }
  return emitted;
}
