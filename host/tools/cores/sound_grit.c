/** sound_grit.c - the ground under a craft heard: how hard it is, what stands between it and a low belly, the grains a wash throws into the blades. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
/* How far over its edge what is paved goes on to be, m: a wave's own width there. */
#define SD_KERB_M 0.3
/* A uniform word's share of all there are; a grain's knock by its size's fourth power: few are large. */
#define SD_A_WORD 2.3283064e-10f
/* What a blade's shell rings at where a grain knocks it, Hz - each grain finds one -, and one over their Q. */
static const double sd_rings[SD_KNOCKS] = {3200.0, 4900.0, 7300.0, 10500.0};
#define SD_RINGS_DAMP 0.25
/* Round a house's corner a sound comes whole, half of it, under so many Hz (Maekawa's screen, a way half a metre longer round it). */
#define SD_ROUND_HZ 250.0
/* So many stretches after the last grain nothing of it is left. */
#define SD_RATTLES 12U
/* How wide what makes a craft's sound is, m: a round to the ground and back spreads it by its length over that. The least a belly is over the ground, m. A
   plate gives back what is over so many Hz: its half width's square over a wave's length and its way is three tenths there (Fresnel's). So little
   of a round is none. */
#define SD_SPREADS_M 0.7
#define SD_LOW_M     0.05
#define SD_ZONE      0.3
#define SD_NO_ROUND  0.01f
/* No pole is laid over this share of the samples a second. */
#define SD_FASTEST   0.4

/** How far a place of field `which` is on what is paved, a share. */
double sd_hard(const sd_field_t *f, uint32_t which, double x, double z)
{
  double soft = 1.0;
  for (uint32_t k = 0U; k < SD_PAVES; k++)
  {
    const double *of = f->boxes[which][SD_PAVED + k];
    const double  dx = x - of[0];
    const double  dz = z - of[1];
    const double  along = (of[4] - fabs((dx * of[3]) + (dz * of[2]))) / SD_KERB_M;
    const double  across = (of[5] - fabs((dx * of[2]) - (dz * of[3]))) / SD_KERB_M;
    const double  near = 0.25 * (1.0 + (along / sqrt(1.0 + (along * along)))) * (1.0 + (across / sqrt(1.0 + (across * across))));
    soft *= 1.0 - ((of[4] > 0.0) ? near : 0.0);
  }
  return 1.0 - soft;
}

/** What of a sound that goes way `w` is left at end `end`, a share, and over how many Hz less, `hz` as the air leaves it: off the grass or what is paved,
    and past a house that stands in that way: a screen's, 6 dB under SD_ROUND_HZ and by its waves' length over that. */
void sd_floored(const sd_engine_t *e, uint32_t end, uint32_t w, double *gives, double *hz)
{
  const sd_field_t *f = &e->field;
  const double      hard = f->there ? f->hard[end] : 0.0;
  const double      shut = f->there ? f->shut[end] : 0.0;
  const double      floor_gives = e->air[SD_A_FLOOR] + (hard * (f->paved[0] - e->air[SD_A_FLOOR]));
  const double      floor_hz = e->air[SD_A_DULL] + (hard * (f->paved[1] - e->air[SD_A_DULL]));
  const double      open_hz = (w == 0U) ? *hz : fmin(*hz, floor_hz);
  *gives = ((w == 0U) ? 1.0 : floor_gives) * (1.0 - (0.5 * shut));
  *hz = open_hz / (1.0 + (shut * ((open_hz / SD_ROUND_HZ) - 1.0)));
}

/** The blades' beats laid by the engine's samples a second: once, as the first grains come. */
static void sd_rung(sd_engine_t *e)
{
  sd_knock_t *n = &e->field.knock;
  (void)memset(n, 0, sizeof(*n));
  n->damp = (float)SD_RINGS_DAMP;
  for (uint32_t k = 0U; k < SD_KNOCKS; k++)
  {
    const float turn = (float)lm_tan_near((ONE_PI * sd_rings[k]) / e->air[SD_A_RATE]);
    n->turn[k] = turn;
    n->part[k] = 1.0f / (1.0f + (turn * (turn + n->damp)));
  }
}

/** The grains of a stretch into the ring of what is struck: from `from` to `to` of them a sample, each knocks once at one of the blades' beats. */
static void sd_knocked(sd_engine_t *e, float from, float to, float loud)
{
  sd_knock_t *n = &e->field.knock;
  uint32_t    x = e->field.dice;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    const float    many = from + ((to - from) * e->into[i]);
    const float    word = (float)x * SD_A_WORD;
    const float    size = (word < many) ? (word / many) : 0.0f;
    const float    knock = ((size * size) * (size * size)) * (((x & 4U) != 0U) ? loud : -loud);
    const uint32_t at = x % SD_KNOCKS;
    float          sum = 0.0f;
    for (uint32_t k = 0U; k < SD_KNOCKS; k++)
    {
      const float in = ((k == at) ? knock : 0.0f) / (n->turn[k] * n->part[k]);
      const float v1 = (n->held1[k] + (n->turn[k] * (in - n->held2[k]))) * n->part[k];
      const float v2 = n->held2[k] + (n->turn[k] * v1);
      n->held1[k] = (2.0f * v1) - n->held1[k];
      n->held2[k] = (2.0f * v2) - n->held2[k];
      sum += v1;
    }
    e->struck[(e->at + (uint32_t)i) % SD_RING] = sum;
  }
  e->field.dice = x;
}

/** The grains thrown into the blades a stretch on, by the state the craft is heard in; silence into the ring where there are none. */
void sd_gritted(sd_engine_t *e)
{
  sd_field_t   *f = &e->field;
  const double *state = &e->states[e->heard_row][SD_ABOUT];
  const float   grains = (float)(state[SD_B_GRAINS] / e->air[SD_A_RATE]);
  if ((grains > 0.0f) && (f->rattles == 0U))
  {
    sd_rung(e);
  }
  f->rattles = (grains > 0.0f) ? SD_RATTLES : (f->rattles - ((f->rattles > 0U) ? 1U : 0U));
  if (f->rattles > 0U)
  {
    sd_knocked(e, f->grains, grains, (float)state[SD_B_GRIT]);
  }
  else
  {
    for (uint32_t i = 0U; i < SD_STRETCH; i++)
    {
      e->struck[(e->at + i) % SD_RING] = 0.0f;
    }
  }
  f->grains = grains;
}

/** How much of a sound goes a round between the belly and the ground at end `end`, a share, and how many samples that takes. */
static float sd_round_of(const sd_engine_t *e, uint32_t end, float *takes)
{
  const sd_field_t *f = &e->field;
  const double     *at = &e->frame[end][0][SD_F_AT];
  const double      under = fmax(at[1] - f->belly[1], SD_LOW_M);
  *takes = (float)fmin((2.0 * under * e->air[SD_A_RATE]) / e->air[SD_A_C], (double)SD_TRAP - 2.0);
  return (float)(((sd_hard(f, f->which, at[0], at[2]) * f->paved[0]) * SD_SPREADS_M) / (SD_SPREADS_M + (2.0 * under)));
}

/** What stands between a low belly and hard ground, into what comes straight this stretch from end `a`: the craft's own sound gone down, up and down
    again, a tone where a round is a wave long, higher the lower it is. */
void sd_trapped(sd_engine_t *e, uint32_t a)
{
  sd_field_t *f = &e->field;
  float       takes;
  float       takes_to;
  const float share = sd_round_of(e, a, &takes);
  const float share_to = sd_round_of(e, a + 1U, &takes_to);
  const bool  stands = (share + share_to) > SD_NO_ROUND;
  if (stands && !f->stands)
  {
    (void)memset(f->stood, 0, sizeof(f->stood));
    (void)memset(f->round, 0, sizeof(f->round));
  }
  f->stands = stands;
  if (stands)
  {
    const double under = ((double)takes * e->air[SD_A_C]) / (2.0 * e->air[SD_A_RATE]);
    const double over = fmin(((SD_ZONE * e->air[SD_A_C]) * under) / (f->belly[0] * f->belly[0]), SD_FASTEST * e->air[SD_A_RATE]);
    const double x = ((2.0 * ONE_PI) * over) / e->air[SD_A_RATE];
    const double y = ((2.0 * ONE_PI) * f->paved[1]) / e->air[SD_A_RATE];
    const float  low = (float)(x / (1.0 + x));
    const float  high = (float)(y / (1.0 + y));
    float       *out = &e->pressed[0][e->from];
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      const float    into = e->into[i];
      const float    lag = takes + ((takes_to - takes) * into);
      const uint32_t whole = (uint32_t)lag;
      const uint32_t at = (e->at + (uint32_t)i) + SD_TRAP;
      const float    one = f->stood[(at - whole) % SD_TRAP];
      const float    before = f->stood[(at - whole - 1U) % SD_TRAP];
      const float    back = one + ((before - one) * (lag - (float)whole));
      f->round[0] += high * (back - f->round[0]);
      f->round[1] += low * (f->round[0] - f->round[1]);
      out[i] += (share + ((share_to - share) * into)) * (f->round[0] - f->round[1]);
      f->stood[at % SD_TRAP] = out[i];
    }
  }
}
