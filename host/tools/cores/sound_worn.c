/** sound_worn.c - a drive heard turn after turn, no tooth of it like the next. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
#define TWO_PI 6.283185307179586
/* A line told: its sound, its cycles in all the turns laid, how loud, where it begins. */
#define SD_OF_LINE 4U
/* A knock told: its sound, where in all the turns laid, how loud, half of it, places; laid so many of those out. */
#define SD_OF_KNOCK 4U
#define SD_LAID_BY  4.5
/* A beat told, the bell's or the frame's: its Hz, one over its Q, how loud. */
#define SD_OF_RING 3U
/* What rushes told: how much of each sound is that, what it is heard over and, its hub at so many rad/s, under, Hz. */
#define SD_R_OVER  SD_WEARS
#define SD_R_UNDER (SD_WEARS + 1U)
#define SD_R_OWN   (SD_WEARS + 2U)
/* How a drive's turns stray told: how far, a turn of its hub, as that turns so fast as what rushes is told for and past it, and by how many Hz. */
#define SD_R_STRAYS (SD_WEARS + 3U)
#define SD_R_BY     (SD_WEARS + 4U)
#define SD_A_EVEN   3.0 /* one over white noise's mean square, one either way */
/* How much that swells once a turn of its hub, a share, and the less so the faster it turns past so many rad/s. */
#define SD_SWELLS    0.2
#define SD_SWELLS_BY 25.0
#define SD_A_THIRD   0.3333333333333333
#define SD_A_RUSH  1664525U
/* How far from one hub's to the next one's that is taken, samples: an eighth of all there are. */
#define SD_RUSHES_ON 536870912U

/** A `line` laid round: a wave turned on a place at a time. */
static void sd_lined(sd_worn_t *w, const double *line)
{
  const uint32_t in = (uint32_t)line[0] % SD_WEARS;
  const double   on = (TWO_PI * line[1]) / (double)SD_WORN;
  const double   c = lm_cos_near(on);
  const double   s = lm_sin_near(on);
  double         x = line[2] * lm_cos_near(TWO_PI * line[3]);
  double         y = line[2] * lm_sin_near(TWO_PI * line[3]);
  for (uint32_t n = 0U; n < SD_WORN; n++)
  {
    const double was = x;
    w->laid[n][in] += (float)x;
    x = (was * c) - (y * s);
    y = (was * s) + (y * c);
  }
}

/** A `knock` laid: a push one way and back. */
static void sd_knocked(sd_worn_t *w, const double *knock)
{
  const uint32_t in = (uint32_t)knock[0] % SD_WEARS;
  const double   at = knock[1] * (double)SD_WORN;
  const uint32_t from = (uint32_t)at;
  const uint32_t out = (uint32_t)(SD_LAID_BY * knock[3]) + 1U;
  for (uint32_t k = 0U; k <= (2U * out); k++)
  {
    const double   u = (((double)k - (double)out) - (at - (double)from)) / knock[3];
    const uint32_t n = ((from + k) + (SD_WORN - out)) % SD_WORN;
    w->laid[n][in] -= (float)((knock[2] * u) * wbc_exp(0.5 - ((0.5 * u) * u)));
  }
}

/** What a beat's `ring` is at a sample: its turn, one over its whole, how loud. */
static void sd_rings(const sd_engine_t *e, const double *ring, float *turn, float *part, float *loud)
{
  const double on = lm_tan_near((ONE_PI * ring[0]) / e->air[SD_A_RATE]);
  *turn = (float)on;
  *part = (float)(1.0 / (1.0 + (on * (on + ring[1]))));
  *loud = (float)(ring[1] * ring[2]);
}

/** The share a sample of a pole at `hz`, a trapezoid's. */
static float sd_eases(const sd_engine_t *e, double hz)
{
  const double on = lm_tan_near((ONE_PI * hz) / e->air[SD_A_RATE]);
  return (float)(on / (1.0 + on));
}

/** White noise, one either way, of the sample `n`: the same whenever that is asked. */
static float sd_white(uint32_t n)
{
  uint32_t x = (n * 2654435769U) + SD_A_RUSH;
  x ^= x >> 15U;
  x *= 2246822519U;
  x ^= x >> 13U;
  x *= 3266489917U;
  x ^= x >> 16U;
  return (float)(int32_t)x * (2.0f * SD_A_WORD);
}

/** A drive laid: what comes round in `turns` of its hub, its own two and its motor's (tools.cores.sound_worn). */
void sd_wears(sd_engine_t *e, const double *turns, const double *lines, const double *knocks, const uint32_t *many, const double *rush, const double *rings)
{
  sd_worn_t *w = &e->worn;
  (void)memset(w, 0, sizeof(*w));
  for (uint32_t k = 0U; k < many[0]; k++)
  {
    sd_lined(w, &lines[k * SD_OF_LINE]);
  }
  for (uint32_t k = 0U; k < many[1]; k++)
  {
    sd_knocked(w, &knocks[k * SD_OF_KNOCK]);
  }
  for (uint32_t in = 0U; in < SD_WEARS; in++)
  {
    w->rough[in] = (float)rush[in];
  }
  w->over = sd_eases(e, rush[SD_R_OVER]);
  w->under = rush[SD_R_UNDER];
  w->own = rush[SD_R_OWN];
  const double stays = wbc_exp(-((TWO_PI * rush[SD_R_BY]) * (double)SD_STRETCH) / e->air[SD_A_RATE]);
  const double left = 1.0 - (stays * stays);
  const double comes = (1.0 - stays) * (1.0 - stays);
  w->comes = 1.0 - stays;
  w->strays = rush[SD_R_STRAYS] * sqrt((SD_A_EVEN * ((left * left) * left)) / ((comes * comes) * (1.0 + (stays * stays)))); /* two poles' */
  (void)memcpy(w->laid[SD_WORN], w->laid[0], sizeof(w->laid[0]));
  (void)memcpy(w->turns, turns, sizeof(w->turns));
  w->plain = (float)rings[0];
  sd_rings(e, &rings[1], &w->bell[0], &w->bell[1], &w->bell[2]);
  for (uint32_t m = 0U; m < SD_RINGING; m++)
  {
    sd_rings(e, &rings[1U + ((m + 1U) * SD_OF_RING)], &w->turn[m], &w->part[m], &w->loud[m]);
  }
}

/** How far each hub's turns stray by this stretch's end: no drive turns as evenly as it is told. */
void sd_strayed(sd_engine_t *e)
{
  sd_worn_t *w = &e->worn;
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    double      *held = w->held[h];
    const double thrown = w->strays * (double)sd_white((e->at / SD_STRETCH) + (h * SD_RUSHES_ON));
    held[0] += w->comes * (thrown - held[0]);
    held[1] += w->comes * (held[0] - held[1]);
    w->strayed[h][0] = w->strayed[h][1];
    w->strayed[h][1] = held[1];
  }
}

/** The sounds `in` and the one after it a stretch on, round once in `turns`, `of` them gone before it, `off` that by its ends. */
static void sd_read(sd_worn_t *w, uint32_t in, double turns, double of, const float *restrict turn, const float *restrict into, const float off[2])
{
  const float     first = off[0];
  const float     on = off[1] - off[0];
  const double    at = ((of / turns) - floor(of / turns)) * (double)SD_WORN;
  const uint32_t  from = (uint32_t)at;
  const float     part = (float)(at - (double)from);
  const float     each = (float)((double)SD_WORN / turns);
  float *restrict one = w->heard[in];
  float *restrict two = w->heard[in + 1U];
  uint32_t        place[SD_STRETCH];
  float           past[SD_STRETCH];
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float x = part + (each * (turn[i] + (first + (on * into[i]))));
    const float down = floorf(x);
    past[i] = x - down;
    place[i] = (from + (uint32_t)(int32_t)down) % SD_WORN;
  }
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float *a = &w->laid[place[i]][in];
    const float *b = &w->laid[place[i] + 1U][in];
    one[i] = a[0] + ((b[0] - a[0]) * past[i]);
    two[i] = a[1] + ((b[1] - a[1]) * past[i]);
  }
}

/** Hub `hub`'s stretch of it at `omega`, past its `whole` turns; each hub's begins elsewhere. */
void sd_worn(sd_engine_t *e, uint32_t hub, double omega, double whole)
{
  sd_worn_t   *w = &e->worn;
  const double on = (double)hub / (double)SD_HUBS;
  const double fast = fmin(1.0, omega / w->own);
  const float  off[2] = {(float)(fast * w->strayed[hub][0]), (float)(fast * w->strayed[hub][1])};
  sd_read(w, SD_Y_TEETH, w->turns[0], whole + (on * w->turns[0]), e->turn, e->into, off);
  sd_read(w, SD_Y_PULLS, w->turns[1], whole + (on * w->turns[1]), e->turn, e->into, off);
}

/** What rushes at hub `hub` at `omega`, so loud `from` a stretch's one end `to` its other: a frame's floor has other parts of it. */
void sd_rushes(sd_engine_t *e, uint32_t way, uint32_t hub, double omega, float from, float to)
{
  const float           swells = (float)(SD_SWELLS * fmin(1.0, SD_SWELLS_BY / fmax(omega, SD_SWELLS_BY)));
  const float *restrict turn = e->turn;
  const float *restrict far = e->far;
  const float *restrict into = e->into;
  float *restrict       out = e->worn.driven[SD_X_RUSH][way];
  const uint32_t        first = e->at + ((hub + (way * SD_HUBS)) * SD_RUSHES_ON);
  const float           metre = (float)(e->air[SD_A_RATE] / e->air[SD_A_C]);
  const float           on = to - from;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float    lag = far[i] * metre;
    const int32_t  whole = (int32_t)lag;
    const uint32_t at = (first + (uint32_t)i) - (uint32_t)whole;
    const float    a = sd_white(at);
    const float    b = sd_white(at - 1U);
    const float    swell = 1.0f + (swells * sd_cos_turn(turn[i] - floorf(turn[i] + 0.5f)));
    out[i] += (((from + (on * into[i])) * swell) * (a + ((b - a) * (lag - (float)whole)))) / far[i];
  }
  e->worn.turns_at[way] = fmax(e->worn.turns_at[way], omega);
}

/** What of the drives shakes their frame this stretch along way `way`, as their bells and that ring of it. */
void sd_resounds(sd_engine_t *e, uint32_t way)
{
  sd_worn_t            *w = &e->worn;
  const float *restrict gears = w->driven[SD_X_GEAR][way];
  const float *restrict motors = w->driven[SD_X_MOTOR][way];
  const float *restrict rush = w->driven[SD_X_RUSH][way];
  float *restrict       out = &e->pressed[way][e->from];
  float *restrict       low1 = w->held1[way];
  float *restrict       low2 = w->held2[way];
  float *restrict       bell = w->belled[way];
  float *restrict       ease = w->eased[way];
  const float           lets = sd_eases(e, w->under * wbc_power(w->turns_at[way] / w->own, SD_A_THIRD)); /* its treble comes with its speed */
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float b1 = (bell[0] + (w->bell[0] * (motors[i] - bell[1]))) * w->bell[1];
    const float b2 = bell[1] + (w->bell[0] * b1);
    const float up0 = w->over * (rush[i] - ease[0]);
    const float high = rush[i] - (ease[0] + up0);
    const float up1 = lets * (high - ease[1]);
    const float under = ease[1] + up1;
    const float up2 = lets * (under - ease[2]);
    const float x = (gears[i] + (motors[i] + (w->bell[2] * b1))) + (ease[2] + up2);
    float       rung[SD_RINGING];
    bell[0] = (2.0f * b1) - bell[0];
    bell[1] = (2.0f * b2) - bell[1];
    ease[0] += 2.0f * up0;
    ease[1] += 2.0f * up1;
    ease[2] += 2.0f * up2;
    for (size_t m = 0U; m < SD_RINGING; m++)
    {
      const float v1 = (low1[m] + (w->turn[m] * (x - low2[m]))) * w->part[m];
      const float v2 = low2[m] + (w->turn[m] * v1);
      low1[m] = (2.0f * v1) - low1[m];
      low2[m] = (2.0f * v2) - low2[m];
      rung[m] = w->loud[m] * v1;
    }
    const float one = (rung[0] - rung[1]) + (rung[2] - rung[3]); /* a beat against the next: none puts one out */
    const float two = (rung[4] - rung[5]) + (rung[6] - rung[7]);
    out[i] += (w->plain * x) + (one + two);
  }
}
