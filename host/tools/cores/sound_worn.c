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
/* What rushes told: how much of each sound is that, its hub's rad/s as it is heard as told; how far its turns stray then and past that, a turn of its hub, and by how many Hz. */
#define SD_R_OWN    SD_WEARS
#define SD_R_STRAYS (SD_WEARS + 1U)
#define SD_R_BY     (SD_WEARS + 2U)
/* A frame told: what rushes in it is heard over and under, Hz; its bells' beat; how loud what lies on it chatters; what is heard beside its beats, a share; those, and how far each swings before that. */
#define SD_M_OVER  0U
#define SD_M_UNDER 1U
#define SD_M_BELL  2U
#define SD_M_CHATS 5U
#define SD_M_PLAIN 6U
#define SD_M_RINGS 7U
/* How well what lies on a frame is held there: of how far it is told, a share at the least, so much more as that strays, by so few Hz. */
#define SD_LOOSEST 0.55
#define SD_TIGHTER 1.9
#define SD_LETS_HZ 0.7
#define SD_LETS_ON 268435456U
#define SD_A_EVEN   3.0 /* one over white noise's mean square, one either way */
/* How much that swells once a turn of its hub, a share, and the less so the faster it turns past so many rad/s. */
#define SD_SWELLS    0.12
#define SD_SWELLS_BY 25.0
#define SD_A_THIRD   0.3333333333333333
#define SD_A_RUSH  1664525U
/* How far from one hub's to the next one's that is taken, samples: an eighth of all there are. */
#define SD_RUSHES_ON 536870912U

/** A `line` laid round: a wave turned on a place at a time. */
static void sd_lined(sd_train_t *w, const double *line)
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
static void sd_knocked(sd_train_t *w, const double *knock)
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

/** A drive of the kind `kind` laid: what comes round in `turns` of its hub, its own two and its motor's (tools.cores.sound_worn). */
void sd_wears(sd_engine_t *e, uint32_t kind, const double *turns, const double *lines, const double *knocks, const uint32_t *many, const double *rush)
{
  sd_train_t  *w = &e->worn.trains[kind % SD_TRAINS];
  const double stays = wbc_exp(-((TWO_PI * rush[SD_R_BY]) * (double)SD_STRETCH) / e->air[SD_A_RATE]);
  const double left = 1.0 - (stays * stays);
  const double comes = (1.0 - stays) * (1.0 - stays);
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
  w->own = rush[SD_R_OWN];
  w->comes = 1.0 - stays;
  w->strays = (comes > 0.0)
                  ? (rush[SD_R_STRAYS] * sqrt((SD_A_EVEN * ((left * left) * left)) / ((comes * comes) * (1.0 + (stays * stays)))))
                  : 0.0; /* two poles' */
  (void)memcpy(w->laid[SD_WORN], w->laid[0], sizeof(w->laid[0]));
  (void)memcpy(w->turns, turns, sizeof(w->turns));
}

/** The frame all of them shake, and which kind `of` drive each hub turns by. */
void sd_framed(sd_engine_t *e, const uint32_t *of, const double *frame)
{
  sd_worn_t *w = &e->worn;
  (void)memcpy(w->of, of, sizeof(w->of));
  w->there = true;
  w->over = sd_eases(e, frame[SD_M_OVER]);
  w->under = frame[SD_M_UNDER];
  sd_rings(e, &frame[SD_M_BELL], &w->bell[0], &w->bell[1], &w->bell[2]);
  w->chats = (float)frame[SD_M_CHATS];
  w->plain = (float)frame[SD_M_PLAIN];
  for (uint32_t m = 0U; m < SD_RINGING; m++)
  {
    sd_rings(e, &frame[SD_M_RINGS + (m * SD_OF_RING)], &w->turn[m], &w->part[m], &w->loud[m]);
    w->holds[m] = (float)frame[(SD_M_RINGS + (SD_RINGING * SD_OF_RING)) + m];
    w->lets[m] = (float)(SD_LOOSEST + (0.5 * SD_TIGHTER));
    w->goes[m] = w->lets[m];
  }
  w->seed = e->unrest.dice;
}

/** How far each hub's turns stray by this stretch's end, and how well what lies on their frame is held: no drive turns as evenly as it is told. */
void sd_strayed(sd_engine_t *e)
{
  sd_worn_t     *w = &e->worn;
  const uint32_t at = (e->at / SD_STRETCH) + w->seed;
  const double   each = (double)SD_STRETCH / e->air[SD_A_RATE];
  const float    often = (float)(SD_LETS_HZ * each);
  const float    eases = (float)((TWO_PI * SD_LETS_HZ) * each);
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    const sd_train_t *t = &w->trains[w->of[h] % SD_TRAINS];
    double           *held = w->held[h];
    const double      thrown = t->strays * (double)sd_white(at + (h * SD_RUSHES_ON));
    held[0] += t->comes * (thrown - held[0]);
    held[1] += t->comes * (held[0] - held[1]);
    w->strayed[h][0] = w->strayed[h][1];
    w->strayed[h][1] = held[1];
  }
  for (uint32_t m = 0U; m < SD_RINGING; m++)
  {
    const uint32_t n = (at * SD_RINGING) + m;
    const float    tight = sd_white(n + SD_LETS_ON);
    w->goes[m] = (fabsf(sd_white(n)) < often) ? ((float)SD_LOOSEST + ((float)SD_TIGHTER * (tight * tight))) : w->goes[m];
    w->lets[m] += eases * (w->goes[m] - w->lets[m]);
  }
}

/** The sounds `in` and the one after it a stretch on, round once in `turns`, `of` them gone before it, `off` that by its ends. */
static void sd_read(sd_worn_t *w, const sd_train_t *restrict t, uint32_t in, double of, const float *restrict turn, const float *restrict into, const float off[2])
{
  const double    turns = t->turns[in / SD_Y_PULLS];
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
    const float *a = &t->laid[place[i]][in];
    const float *b = &t->laid[place[i] + 1U][in];
    one[i] = a[0] + ((b[0] - a[0]) * past[i]);
    two[i] = a[1] + ((b[1] - a[1]) * past[i]);
  }
}

/** Hub `hub`'s stretch of it at `omega`, past its `whole` turns; each hub's begins elsewhere. */
void sd_worn(sd_engine_t *e, uint32_t hub, double omega, double whole)
{
  sd_worn_t        *w = &e->worn;
  const sd_train_t *t = &w->trains[w->of[hub] % SD_TRAINS];
  const double      on = (double)hub / (double)SD_HUBS;
  const double      fast = fmin(1.0, omega / t->own);
  const double      off0 = fast * w->strayed[hub][0];
  const double      off1 = fast * w->strayed[hub][1];
  const float       off[2] = {(float)off0, (float)off1};
  sd_read(w, t, SD_Y_TEETH, whole + (on * t->turns[0]), e->turn, e->into, off);
  sd_read(w, t, SD_Y_PULLS, whole + (on * t->turns[1]), e->turn, e->into, off);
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
  const double          per_m = e->air[SD_A_RATE] / e->air[SD_A_C];
  const float           metre = (float)per_m;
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
  e->worn.brisk[way] = fmax(e->worn.brisk[way], omega / e->worn.trains[e->worn.of[hub] % SD_TRAINS].own);
  e->worn.near[way] = fmaxf(e->worn.near[way], 1.0f / far[0]);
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
  float                 holds[SD_RINGING];
  const float           lets = sd_eases(e, w->under * wbc_power(w->brisk[way], SD_A_THIRD)); /* its treble comes with its speed */
  for (size_t m = 0U; m < SD_RINGING; m++)
  {
    holds[m] = (w->holds[m] * w->lets[m]) * w->near[way];
  }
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
    float       chats = 0.0f;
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
      chats += fmaxf(0.0f, rung[m] - holds[m]) - fmaxf(0.0f, -rung[m] - holds[m]); /* what lies there strikes on and off */
    }
    const float one = (rung[0] - rung[1]) + (rung[2] - rung[3]); /* a beat against the next: none puts one out */
    const float two = (rung[4] - rung[5]) + (rung[6] - rung[7]);
    out[i] += ((w->plain * x) + (one + two)) + (w->chats * chats);
  }
}
