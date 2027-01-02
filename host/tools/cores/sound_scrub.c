/** sound_scrub.c - what of a craft slides on the ground and falls on it heard. */
#include "sound.h"

#include <math.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* A swell is half a turn. */
#define SD_SUNK 0.5f
/* The low half of a word of the dice. */
#define SD_LOW_WORD 0xFFFFU
/* A slide's swells: how far through one a stretch goes, turns, the least and what the shortest has more; what is left between two, and what a swell has over that. */
#define SD_ROCKS  0.009f
#define SD_SOONER 0.012f
#define SD_LIES   0.4f
#define SD_SWELLS 0.6f
#define SD_DEEPER 0.8f
#define SD_COMES  0.17f
#define SD_GIVES  0.3f
#define SD_BITES  0.6f
/* A slide's pitch by its speed: its least, the speed its skin's beats are as laid at, m/s, and its most. */
#define SD_CREEPS 0.5
#define SD_STRIDE 3.0
#define SD_SHRILL 1.6
/* What is loose in a craft knocks its hull once a state, a printed box. A belt that is whipped round in its housing, assumed. */
#define SD_THUMPS 0.5f
/* So little of it is none, Pa. So many stretches after its last a slide may be on its way yet. */
#define SD_NO_HISS 1e-5f
#define SD_UNDERWAY 400U

/** How loud what slides is a stretch on, toward `loud` of a state that meets `often` tops a sample. */
static bool sd_rides(sd_field_t *f, float often, float loud)
{
  const bool slides = often > 0.0f;
  const bool begins = slides && (f->hiss[0] <= 0.0f);
  const bool anew = begins || (slides && (f->swell[0] >= SD_SUNK));
  uint32_t   x = f->dice;
  if (anew)
  {
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    f->swell[0] = begins ? SD_COMES : 0.0f;
    f->swell[1] = SD_ROCKS + (SD_SOONER * ((float)(x & SD_LOW_WORD) / (float)SD_LOW_WORD));
    f->swell[2] = SD_SWELLS + (SD_DEEPER * ((float)x * SD_A_WORD));
  }
  f->dice = x;
  const float up = sd_sin_turn(f->swell[0]);
  const float lies = SD_LIES + (f->swell[2] * (up * up));
  f->swell[0] += slides ? f->swell[1] : 0.0f;
  f->hiss[1] = slides ? often : f->hiss[1];
  f->hiss[0] += (begins ? SD_BITES : SD_GIVES) * ((slides ? (loud * lies) : 0.0f) - f->hiss[0]);
  f->hiss[0] = (f->hiss[0] > SD_NO_HISS) ? f->hiss[0] : 0.0f;
  return f->hiss[0] > 0.0f;
}

/** What is loose in the craft knocks its hull, `loud` Pa a metre off. */
static void sd_clattered(sd_engine_t *e, float loud, bool slides)
{
  static const float sd_clatters[SD_SKINS] = {1.0f, 0.9f, 0.6f, 0.35f};
  sd_field_t        *f = &e->field;
  uint32_t    x = f->dice;
  x ^= x << 13U;
  x ^= x >> 17U;
  x ^= x << 5U;
  f->dice = x;
  if (!slides)
  {
    f->hiss[2] = 1.0f;
    sd_skinned(e);
  }
  f->thud[0] += SD_THUMPS * loud;
  for (uint32_t k = 0U; k < SD_SKINS; k++)
  {
    f->loose.blows[(x >> (4U * k)) % SD_STRETCH][SD_SKINNED + k] += sd_clatters[k] * loud;
  }
}

/** What bears on the ground over the stretch from end `a`: a knock a top, on its skin's beats. */
bool sd_scrubbed(sd_engine_t *e, uint32_t a)
{
  sd_field_t   *f = &e->field;
  const double *about = &e->states[e->heard_row][SD_ABOUT];
  const float   often = (float)(about[SD_B_SCRUBS] / e->air[SD_A_RATE]);
  const float   was = f->hiss[0];
  const bool    hisses = sd_rides(f, often, (float)about[SD_B_SCRUBBED]);
  const float   goes = (f->hiss[0] - was) / (float)SD_STRETCH;
  const bool    fresh = e->heard_row != f->fell_in;
  const float   falls = fresh ? (float)about[SD_B_FALLS] : 0.0f;
  const float   loose = fresh ? (float)about[SD_B_LOOSE] : 0.0f;
  uint32_t      drums = 0U;
  if (often > 0.0f)
  {
    f->hiss[2] = (float)(about[SD_B_SKIN] * fmin(SD_SHRILL, SD_CREEPS + ((1.0 - SD_CREEPS) * (about[SD_B_SLIDES] / SD_STRIDE))));
    sd_skinned(e);
  }
  if (hisses)
  {
    const float many = f->hiss[1];
    uint32_t    x = f->dice;
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      x ^= x << 13U;
      x ^= x >> 17U;
      x ^= x << 5U;
      const float word = (float)x * SD_A_WORD;
      const float size = (word < many) ? (word / many) : 0.0f;
      const float loud = was + (goes * (float)i);
      f->loose.blows[i][SD_SKINNED + ((x >> 3U) % SD_SKINS)] += (size * size) * (((x & 4U) != 0U) ? loud : -loud);
    }
    f->dice = x;
  }
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    const double   beat = floor(e->told[a][0][h][SD_T_TURN] / TWO_PI);
    const uint32_t diff_b = (beat != f->beats[h]) ? 1U : 0U;
    const uint32_t drum_b = (about[SD_B_DRUMS] > 0.0) ? 1U : 0U;
    const uint32_t comes = diff_b & drum_b;
    f->thud[0] += (comes != 0U) ? (float)about[SD_B_DRUMS] : 0.0f;
    f->beats[h] = beat;
    drums |= comes;
  }
  f->thud[0] += falls;
  if (loose > 0.0f)
  {
    sd_clattered(e, loose, often > 0.0f);
  }
  f->fell_in = e->heard_row;
  f->rubs = hisses ? SD_UNDERWAY : (f->rubs - ((f->rubs > 0U) ? 1U : 0U));
  return hisses || (falls > 0.0f) || (loose > 0.0f) || (drums != 0U);
}

/** What slides on the ground, into what comes straight this stretch from end `a`. */
void sd_dragged(sd_engine_t *e, uint32_t a)
{
  if (e->field.rubs > 0U)
  {
    const double ways[4] = {e->frame[a - 1U][0][SD_F_FAR], e->frame[a][0][SD_F_FAR], e->frame[a + 1U][0][SD_F_FAR], e->frame[a + 2U][0][SD_F_FAR]};
    sd_smooth(e->into, ways, e->far, SD_STRETCH);
    sd_behind(e, e->far);
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      e->env[i] = 1.0f / e->far[i];
    }
    sd_lagged(e, e->rubbed, e->env, &e->pressed[0][e->from]);
  }
}
