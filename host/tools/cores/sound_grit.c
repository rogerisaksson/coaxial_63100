/** sound_grit.c - the ground under a craft heard: how hard it is, what stands between it and a low belly, the grains a wash throws into the blades. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
/* How far over its edge what is paved goes on to be, m: a wave's own width there. */
#define SD_KERB_M 0.3
/* What a blade's shell rings at where a grain knocks it, Hz - each grain finds one -, and one over their Q; what is loose in the craft strikes has its hub's. No
   ring is laid lower than this, Hz. */
static const double sd_rings[SD_GRAINED] = {3200.0, 4900.0, 7300.0, 10500.0};
/* What a printed skin rings at where the tops of the ground go under it at 3 m/s, Hz, and one over their Q: by a helicopter that lands sliding on its skids,
   filmed (youtube.com/shorts/igguL-NB6Q0). */
static const double sd_skins[SD_SKINS] = {1100.0, 1800.0, 2700.0, 4000.0};
#define SD_SKIN_DAMP 0.35
#define SD_BLADE_DAMP 0.25
#define SD_RINGS_HZ   50.0
/* Round a house's corner a sound comes whole, half of it, under so many Hz (Maekawa's screen, a way half a metre longer round it). */
#define SD_ROUND_HZ 250.0
/* So few knocks a second are none. */
#define SD_NO_KNOCK 1e-9
/* So deep in the ground a tip grinds as hard as it can, m; so many sparks fly a second then, each as hard as the tip is fast, Pa a metre off for a metre a
   second; what of them there is where it mows grass, a share. All assumed: an angle grinder's. A blade the ground bends up lies on it longer than its circle
   does: what is left of its scrape a stretch on; and what each of its beats has of that. A small one's on a runway, filmed (youtu.be/A1-3w8TaNmk), lies on for
   half the time and scrapes as loud from 3 to 8 kHz, 12 dB less at 10. */
#define SD_GRINDS_M 0.006
#define SD_SPARKS   6000.0
#define SD_GRINDS   0.08
#define SD_MOWS     0.15
#define SD_LIES_ON  0.55
static const float sd_scrapes[SD_GRAINED] = {1.0f, 1.3f, 1.7f, 0.8f};
/* As it comes down on the ground it strikes: so hard, Pa a metre off for a metre a second down; up in so long and gone in so long, s; what there is of that under so
   many Hz over what there is of all of it. A slow 700's, filmed (youtu.be/Fywa21L2xHA), is up in 2 ms, 10 dB down in as long, and lies within 11 dB from
   500 Hz to 12 kHz. */
#define SD_STRIKES  0.9
#define SD_UP_S     0.0005
#define SD_GONE_S   0.002
#define SD_THUD_HZ  1500.0
#define SD_THUDS    3.0f
/* Blades broken on something, that whip what lies about: how often a turn, and how loud by their tips' speed, Pa at 1 m for a m/s; the least of a hit's and what
   the hardest have more, a share; how much of it the blade itself rings with. */
#define SD_WHIPS_A_TURN 0.6
#define SD_WHIPS        0.35
#define SD_LIGHT        0.35f
#define SD_HARD         2.2f
#define SD_CRACKS       0.5f
/* What breaks as it strikes, skin, blades and plastic, a burst of small cracks and their bits over the ground: how many a second at the most, how loud a
   large one is, Pa at 1 m, how soon they are fewer by e, s; how much more of whipping heads it is when another one has struck; how many of the hits after it break something more, a share, and what of all there is to break
   each of those takes: a few, one by one, and then nothing is left; how loud the skin gives way under them, duller, Pa at 1 m. */
#define SD_SHARDS     1800.0
#define SD_SHARD_PA   14.0
#define SD_SHATTERS_S 0.07
#define SD_ANOTHER    0.5
#define SD_ANEW       0.35
#define SD_SPENT      0.25
#define SD_SPLITS     45.0
/* A uniform word's over the half of its span. */
#define SD_A_HALF 4.6566129e-10f
/* A disc that leans less than this has no lowest tip. */
#define SD_LEVEL 1e-3
/* So many stretches after the last knock nothing of it is left: a boom rings on. */
#define SD_RATTLES 24U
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

/** One of the beats a knock rings at laid by the engine's samples a second: its Hz, one over its Q. */
static void sd_rung_at(sd_engine_t *e, uint32_t k, double hz, double damp)
{
  sd_knock_t *n = &e->field.knock;
  const float turn = (float)lm_tan_near((ONE_PI * fmax(hz, SD_RINGS_HZ)) / e->air[SD_A_RATE]);
  n->turn[k] = turn;
  n->damp[k] = (float)damp;
  n->part[k] = 1.0f / (1.0f + (turn * (turn + n->damp[k])));
}

/** The beats laid, the blades', then each strung hub's two, then the skin's: once, as the first knock comes. */
static void sd_rung(sd_engine_t *e)
{
  (void)memset(&e->field.knock, 0, sizeof(e->field.knock));
  for (uint32_t k = 0U; k < SD_GRAINED; k++)
  {
    sd_rung_at(e, k, sd_rings[k], SD_BLADE_DAMP);
  }
  for (uint32_t k = 0U; k < SD_SHELLS; k++)
  {
    const double *own = &e->laid[k / 2U][SD_L_RINGS + (2U * (k % 2U))];
    const bool    there = (k / 2U) < e->hubs;
    sd_rung_at(e, SD_GRAINED + k, there ? own[0] : SD_RINGS_HZ, there ? own[1] : 1.0);
  }
  sd_skinned(e);
}

/** The skin's beats laid by its pitch now (`hiss`): the faster it slides, the sooner the tops of the ground come and go under it. */
void sd_skinned(sd_engine_t *e)
{
  for (uint32_t k = 0U; k < SD_SKINS; k++)
  {
    sd_rung_at(e, SD_SKINNED + k, sd_skins[k] * (double)e->field.hiss[2], SD_SKIN_DAMP);
  }
}

/** The grains of a stretch into the ring of what is struck: from `from` to `to` of them a sample, each knocks once at one of the blades' beats, by its size's fourth
    power: few are large; of them the share `scrapes` off the ground; what is loose with them. */
static void sd_knocked(sd_engine_t *e, float from, float to, float loud, float scrapes)
{
  sd_knock_t *n = &e->field.knock;
  uint32_t    x = e->field.dice;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    const float many = from + ((to - from) * e->into[i]);
    const float word = (float)x * SD_A_WORD;
    const float size = (word < many) ? (word / many) : 0.0f;
    float      *blow = e->field.loose.blows[i];
    float       sum = 0.0f;
    const uint32_t at = x % SD_GRAINED;
    blow[at] += (((size * size) * (size * size)) * (((x & 4U) != 0U) ? loud : -loud)) * (1.0f + (scrapes * (sd_scrapes[at] - 1.0f)));
    float       rubs = 0.0f;
    for (uint32_t k = 0U; k < SD_KNOCKS; k++)
    {
      const float in = blow[k] / (n->turn[k] * n->part[k]);
      const float v1 = (n->held1[k] + (n->turn[k] * (in - n->held2[k]))) * n->part[k];
      const float v2 = n->held2[k] + (n->turn[k] * v1);
      n->held1[k] = (2.0f * v1) - n->held1[k];
      n->held2[k] = (2.0f * v2) - n->held2[k];
      sum += (k < SD_SKINNED) ? v1 : 0.0f;
      rubs += (k < SD_SKINNED) ? 0.0f : v1;
    }
    e->struck[(e->at + (uint32_t)i) % SD_RING] = sum;
    e->rubbed[(e->at + (uint32_t)i) % SD_RING] = rubs;
  }
  e->field.dice = x;
}

/** The blades of hub `h` that lie on the ground now, `lies`, a bit each, and did not a stretch ago strike it: as fast as they come down on it off a disc that
    `leans` so and is so `deep` in it, m. */
static void sd_struck_down(sd_engine_t *e, uint32_t h, uint32_t lies, double deep, double leans)
{
  sd_field_t    *f = &e->field;
  const uint32_t come = lies & ~f->lies[h];
  const double   reach = e->laid[h][SD_L_RADIUS] * SD_TIPS;
  const double   goes = reach * fabs(e->states[e->heard_row][(SD_HUB + (h * SD_OF_HUB)) + SD_H_OMEGA]);
  f->thud[0] += (come != 0U) ? (float)((SD_STRIKES * goes) * sqrt(((2.0 * deep) * leans) / reach)) : 0.0f;
  f->lies[h] = lies;
}

/** What broken blades hit over a stretch, once a turn of the head or so and at no beat, by how fast they go: a blow, and the blade that rings with it; a few are
    hard. Whether there was one. */
static bool sd_whipped(sd_engine_t *e)
{
  sd_field_t   *f = &e->field;
  const double *state = e->states[e->heard_row];
  const double  omega = fabs(state[SD_HUB + SD_H_OMEGA]);
  const double  often = ((state[SD_ABOUT + SD_B_WHIPS] * SD_WHIPS_A_TURN) * omega) * ((double)SD_STRETCH / ((2.0 * ONE_PI) * e->air[SD_A_RATE]));
  uint32_t      x = f->dice;
  x ^= x << 13U;
  x ^= x >> 17U;
  x ^= x << 5U;
  const float word = (float)x * SD_A_WORD;
  const bool  hits = (often > 0.0) && ((double)word < often);
  if (hits)
  {
    const float luck = (float)((double)word / often);
    const float hard = SD_LIGHT + ((SD_HARD * luck) * (luck * luck));
    const float loud = (float)((SD_WHIPS * omega) * (e->laid[0][SD_L_RADIUS] * SD_TIPS)) * hard;
    f->dice = x;
    f->thud[0] += loud;
    f->loose.blows[0][x % SD_GRAINED] += SD_CRACKS * loud;
    const bool more = (f->unbroken > SD_SPENT) && (((double)((x >> 8U) & 0xFFFFU) / 65536.0) < SD_ANEW);
    f->breaks = more ? f->unbroken : f->breaks;
    f->unbroken -= more ? (SD_SPENT * f->unbroken) + (0.5 * SD_SPENT * SD_SPENT) : 0.0;
  }
  return hits;
}

/** What of a wreck breaks over a stretch, put to so `many` knocks a second and how hard all are, `loud`: all at once as a head of it strikes, less and less after,
    and anew as the next one does. */
static void sd_shattered(sd_engine_t *e, double *many, double *loud)
{
  sd_field_t  *f = &e->field;
  const double heads = e->states[e->heard_row][SD_ABOUT + SD_B_WHIPS];
  const double keeps = wbc_exp(-(double)SD_STRETCH / (SD_SHATTERS_S * e->air[SD_A_RATE]));
  const bool   anew = heads > (f->heads + SD_ANOTHER);
  f->breaks = (heads > 0.0) ? (anew ? 1.0 : (f->breaks * keeps)) : 0.0;
  f->unbroken = anew ? 1.0 : f->unbroken;
  f->heads = heads;
  if (f->breaks > SD_NO_KNOCK)
  {
    uint32_t x = f->dice;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    f->dice = x;
    const double luck = (double)x * (double)SD_A_WORD;
    f->thud[0] += (float)((SD_SPLITS * f->breaks) * ((luck * luck) * (luck * luck)));
  }
  *many += SD_SHARDS * f->breaks;
  *loud += (SD_SHARDS * f->breaks) * SD_SHARD_PA;
}

/** What a blow on the ground is heard as over the stretch, added to what is struck: noise that is up at once and soon gone, more of it low. */
static void sd_thudded(sd_engine_t *e)
{
  sd_field_t *f = &e->field;
  const double each = 1.0 / e->air[SD_A_RATE];
  const float  keeps = (float)wbc_exp(-each / SD_GONE_S);
  const float  up = (float)(1.0 - wbc_exp(-each / SD_UP_S));
  const float  low = (float)(1.0 - wbc_exp(-((2.0 * ONE_PI) * SD_THUD_HZ) * each));
  uint32_t     x = f->dice;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    const float white = (float)(int32_t)x * SD_A_HALF;
    f->thud[0] *= keeps;
    f->thud[1] += up * (f->thud[0] - f->thud[1]);
    f->thud[2] += low * (white - f->thud[2]);
    e->struck[(e->at + (uint32_t)i) % SD_RING] += f->thud[1] * (white + (SD_THUDS * f->thud[2]));
  }
  f->dice = x;
}

/** How deep in the ground hub `h`'s blades are at end `a`, each a share of what has them grind as hard as they can: a tip goes by the lowest place of its
    disc, that leans, and is as deep there as is told. Those that come down on it strike it. */
static double sd_ground_into(sd_engine_t *e, uint32_t a, uint32_t h)
{
  const double  *laid = e->laid[h];
  const double  *state = e->states[e->heard_row];
  const double  *up = &state[SD_TURN + 3U];
  const double  *axes = &laid[SD_L_AXES];
  const double   reach = laid[SD_L_RADIUS] * SD_TIPS;
  const double   one = reach * (((up[0] * axes[0]) + (up[1] * axes[1])) + (up[2] * axes[2]));
  const double   other = reach * (((up[0] * axes[3]) + (up[1] * axes[4])) + (up[2] * axes[5]));
  const double   deep = state[SD_ABOUT + SD_B_DEEP] - wbc_hypot(one, other);
  const uint32_t blades = ((laid[SD_L_CLICKS] > 0.0) && (state[SD_ABOUT + SD_B_DEEP] > 0.0)) ? (uint32_t)laid[SD_L_BLADES] : 0U; /* those of a head */
  double         in = 0.0;
  uint32_t       lies = 0U;
  for (uint32_t b = 0U; b < blades; b++)
  {
    const double turns = (e->told[a][0][h][SD_T_TURN] / (2.0 * ONE_PI)) + ((double)b / laid[SD_L_BLADES]);
    const float  turn = (float)(turns - floor(turns + 0.5));
    const double into = fmin(1.0, fmax(0.0, (deep - ((one * (double)sd_cos_turn(turn)) + (other * (double)sd_sin_turn(turn)))) / SD_GRINDS_M));
    in += into;
    lies |= (into > 0.0) ? (1U << b) : 0U;
  }
  sd_struck_down(e, h, lies, state[SD_ABOUT + SD_B_DEEP], wbc_hypot(one, other) / reach);
  return in;
}

/** How far what lies under hub `h`'s lowest tip is paved, a share: under the craft's middle there is grass yet where its disc is on the runway. */
static double sd_under_tips(const sd_engine_t *e, uint32_t h)
{
  const double *state = e->states[e->heard_row];
  const double *turn = &state[SD_TURN];
  const double *axis = &e->laid[h][SD_L_AXES + 6U];
  const double  x = ((turn[0] * axis[0]) + (turn[1] * axis[1])) + (turn[2] * axis[2]);
  const double  up = ((turn[3] * axis[0]) + (turn[4] * axis[1])) + (turn[5] * axis[2]);
  const double  z = ((turn[6] * axis[0]) + (turn[7] * axis[1])) + (turn[8] * axis[2]);
  const double  out = ((e->laid[h][SD_L_RADIUS] * SD_TIPS) * up) / fmax(wbc_hypot(x, z), SD_LEVEL);
  return sd_hard(&e->field, e->field.which, state[SD_AT] + (out * x), state[SD_AT + 2U] + (out * z));
}

/** What the blades grind off the ground over the stretch to end `a`, put to so `many` knocks a second and all of them, each by how hard it is, `loud`: by
    how fast their tips go, what is paved whole, grass by a share. How many a second. */
static double sd_ground_off(sd_engine_t *e, uint32_t a, double *many, double *loud)
{
  double        ground = 0.0;
  const double *state = e->states[e->heard_row];
  for (uint32_t h = 0U; h < e->hubs; h++)
  {
    const double hard = SD_MOWS + ((1.0 - SD_MOWS) * sd_under_tips(e, h));
    e->field.drags[h] = fmax(sd_ground_into(e, a, h), SD_LIES_ON * e->field.drags[h]);
    const double sparks = (SD_SPARKS * hard) * e->field.drags[h];
    const double goes = (e->laid[h][SD_L_RADIUS] * SD_TIPS) * fabs(state[(SD_HUB + (h * SD_OF_HUB)) + SD_H_OMEGA]);
    ground += sparks;
    *many += sparks;
    *loud += sparks * (SD_GRINDS * goes);
  }
  return ground;
}

/** The grains thrown into the blades a stretch on to end `a`, by the state the craft is heard in, what is loose on that and what its tips grind;
    silence into the ring where there is none of it. */
void sd_gritted(sd_engine_t *e, uint32_t a)
{
  sd_field_t   *f = &e->field;
  const double *state = &e->states[e->heard_row][SD_ABOUT];
  const bool    shook = sd_shook(e);
  const bool    scrubs = sd_scrubbed(e, a);
  double        many = 0.0;
  double        hard = 0.0;
  sd_rattled(e, &many, &hard);
  hard *= f->loose.luck;
  const double  ground = sd_ground_off(e, a, &many, &hard);
  sd_shattered(e, &many, &hard);
  const double  all = state[SD_B_GRAINS] + many;
  const float   loud = (float)(((state[SD_B_GRAINS] * state[SD_B_GRIT]) + hard) / fmax(all, SD_NO_KNOCK));
  const float   grains = (float)(all / e->air[SD_A_RATE]);
  const bool    whips = sd_whipped(e);
  const bool    knocks = (grains > 0.0f) || shook || whips || scrubs;
  if (knocks && (f->rattles == 0U))
  {
    sd_rung(e);
  }
  f->rattles = knocks ? SD_RATTLES : (f->rattles - ((f->rattles > 0U) ? 1U : 0U));
  if (f->rattles > 0U)
  {
    sd_knocked(e, f->grains, grains, loud, (float)(ground / fmax(all, SD_NO_KNOCK)));
    sd_thudded(e);
  }
  else
  {
    for (uint32_t i = 0U; i < SD_STRETCH; i++)
    {
      e->struck[(e->at + i) % SD_RING] = 0.0f;
      e->rubbed[(e->at + i) % SD_RING] = 0.0f;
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
