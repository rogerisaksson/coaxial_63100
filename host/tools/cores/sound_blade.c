/** sound_blade.c - a blade's sound by Farassat's formulation 1, strip by strip: its load and its air where each strip's sound left. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* The strip a blade's hiss is heard from: the one about seven tenths out. */
#define SD_HISSES 2U
/* What of a hiss goes out in the blade's own plane, of what goes off it (Lowson's, NASA TM-80200 equation 8). */
#define SD_FLAT 0.1f
/* How loud a beating wing's eddy is as it lets go of that at a stroke's end, of its hiss at the most speed: assumed. */
#define SD_LETS_GO 0.5f

/** How a wing's lift lies over its beat: by the square of how fast it goes, a share of the mean, and as it turns over at the
    stroke's ends, over in `narrow` (one over the square of the share of its speed that lasts to); its beat's half, rad, and which
    side it is, 1 the right and -1 the left. */
typedef struct
{
  float strokes;
  float flips;
  float narrow;
  float beat;
  float side;
} sd_wing_t;

static sd_wing_t sd_wing(const double *laid, uint32_t b)
{
  const double narrow = 1.0 / (laid[SD_L_FLIP] * laid[SD_L_FLIP]);
  const double whole = (2.0 * (1.0 + narrow)) * (sqrt(1.0 + narrow) / (2.0 + narrow)); /* one over the pulse's own mean */
  sd_wing_t    wing;
  wing.strokes = (float)(2.0 * (1.0 - laid[SD_L_FLIPS]));
  wing.flips = (float)(laid[SD_L_FLIPS] * whole);
  wing.narrow = (float)narrow;
  wing.beat = (float)laid[SD_L_BEAT];
  wing.side = (b == 0U) ? 1.0f : -1.0f;
  return wing;
}

static sd_strip_t sd_strip(const sd_engine_t *e, const double *laid, uint32_t s)
{
  sd_strip_t k;
  k.r = (float)laid[SD_L_R + s];
  k.rc = (float)(laid[SD_L_R + s] / e->air[SD_A_C]);
  k.thrust = (float)laid[SD_L_THRUST + s];
  k.torque = (float)(laid[SD_L_TORQUE + s] / laid[SD_L_R + s]);
  k.volume = (float)(laid[SD_L_VOLUME + s] * e->air[SD_A_RHO]);
  k.behind2 = (float)(laid[SD_L_BEHIND] * laid[SD_L_BEHIND]);
  k.after = (float)laid[SD_L_AFTER];
  return k;
}

/** What strikes the blade that `past` has where it is, a share of its load, seven tenths out: the air's unrest, the vortex before it, the body half a
    turn on. */
static void sd_strikes(sd_engine_t *e, const double *laid, const float *restrict past)
{
  const float           out = (float)laid[SD_L_RADIUS];
  const float           round = 2.0f * (out * out);
  const float           behind2 = (float)(laid[SD_L_BEHIND] * laid[SD_L_BEHIND]);
  const float           after = (float)laid[SD_L_AFTER];
  const float *restrict gust = e->rows[SD_T_GUST];
  const float *restrict gap2 = e->rows[SD_T_GAP2];
  const float *restrict pulls = e->rows[SD_T_PULL];
  const float *restrict slaps = e->rows[SD_T_SLAP];
  const float *restrict buffets = e->unrest.buffets;
  float *restrict       struck = e->struck_by;
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float aside = round * (1.0f - past[j]);
    const float beyond = (2.0f * round) - aside;
    const float near = gap2[j] + aside;
    const float far = behind2 + beyond;
    struck[j] = ((gust[j] * buffets[j]) + (((slaps[j] * gap2[j]) * (gap2[j] - aside)) / (near * near)))
                + ((((pulls[j] * after) * behind2) * (behind2 - beyond)) / (far * far));
  }
}

/** What the blade of `lane` adds to its load as it gives way: a turning one a fork's, struck, a beating wing its skin's, none where it is stiff. */
static void sd_gives_way(sd_engine_t *e, uint32_t hub, uint32_t way, uint32_t lane)
{
  const double *laid = e->laid[hub];
  if (laid[SD_L_FORK] <= 0.0)
  {
    (void)memset(e->gives, 0, sizeof(e->gives));
  }
  else if (laid[SD_L_BEAT] > 0.0)
  {
    sd_skinned(e, hub, way, lane, e->gives);
  }
  else
  {
    sd_strikes(e, laid, e->blade.past);
    sd_rung_on(e, hub, way, lane, e->struck_by, e->gives);
  }
}

/** Blade `b` of hub `hub` as its strips share it (sd_blade_t) along way `way`, its load swung by the air's unrest and by how it gives way, no two of
    its hub's bearing the same. */
static void sd_pointed(sd_engine_t *e, uint32_t hub, uint32_t way, uint32_t b)
{
  const double         *laid = e->laid[hub];
  const uint32_t        lane = e->lane[hub] + b;
  const float           bears = 1.0f + (float)(laid[SD_L_UNEVEN] * (((b % 2U) == 0U) ? 1.0 : -1.0));
  const double          first = (TWO_PI * (double)b) / fmax(laid[SD_L_BLADES], 1.0);
  const float           cb = (float)lm_cos_near(first);
  const float           sb = (float)lm_sin_near(first);
  const float           ac = (float)laid[SD_L_ARM];
  const float           as = (float)laid[SD_L_ARM + 1U];
  const float *restrict hc = e->rows[SD_R_COS];
  const float *restrict hs = e->rows[SD_R_SIN];
  const float *restrict n1 = e->rows[SD_T_WAY];
  const float *restrict n2 = e->rows[SD_T_WAY + 1U];
  const float *restrict v1 = e->rows[SD_T_EDGE];
  const float *restrict v2 = e->rows[SD_T_EDGE + 1U];
  const float *restrict evened = e->rows[SD_T_EVENED];
  const float *restrict gust = e->rows[SD_T_GUST];
  float *restrict       c = e->blade_c;
  float *restrict       s = e->blade_s;
  sd_blade_t *restrict  o = &e->blade;
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    c[j] = (hc[j] * cb) - (hs[j] * sb);
    s[j] = (hs[j] * cb) + (hc[j] * sb);
  }
  sd_buffeted(e, hub, lane);
  const float *restrict buffets = e->unrest.buffets;
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    o->along[j] = (n1[j] * c[j]) + (n2[j] * s[j]);
    o->aside[j] = (n2[j] * c[j]) - (n1[j] * s[j]);
    o->past[j] = (c[j] * ac) + (s[j] * as);
    o->back[j] = (c[j] * as) - (s[j] * ac);
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    o->over[j] = (v2[j] * c[j]) - (v1[j] * s[j]);
    o->ahead[j] = -((v2[j] * s[j]) + (v1[j] * c[j]));
  }
  sd_gives_way(e, hub, way, lane);
  const float *restrict gives = e->gives;
  const float           sways = (laid[SD_L_BEAT] > 0.0) ? 0.0f : 1.0f; /* a skin's is laid on the wing's mean load, not on the beat's (sd_beaten) */
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    o->lift[j] = (evened[j] * bears) * ((1.0f + (gust[j] * buffets[j])) + (sways * gives[j]));
  }
}

/** Where strip `k` of a turning blade was as its own sound left, heard with its hub's: a step of Newton's from the hub's own moment by
    how much nearer the ear the strip is; how far it then points to the ear, how far it goes that way, how much nearer than the hub it
    is, a share. */
static void sd_found(const sd_strip_t *k, const float (*w)[SD_HALF], const sd_blade_t *restrict b, sd_strips_t *restrict m)
{
  const float           r = k->r;
  const float           rc = k->rc;
  const float *restrict omega = w[SD_T_OMEGA];
  const float *restrict near = w[SD_R_NEAR];
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float x = (omega[j] * rc) * b->along[j];
    m->turned[j] = x;
    m->c[j] = sd_small_cos(x);
    m->s[j] = sd_small_sin(x);
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float off = r * near[j];
    const float to = (b->along[j] * m->c[j]) + (b->aside[j] * m->s[j]);
    m->to[j] = to;
    m->going[j] = (b->aside[j] * m->c[j]) - (b->along[j] * m->s[j]);
    m->ratio[j] = 1.0f / sqrtf((1.0f + (off * off)) - ((2.0f * off) * to));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float off = r * near[j];
    const float mach = omega[j] * rc;
    const float whole = 1.0f + (((1.0f + (off * off)) - ((2.0f * off) * m->to[j])) * m->ratio[j]);
    m->left[j] = ((mach * ((2.0f * m->to[j]) - off)) - (m->turned[j] * whole)) / (whole * (1.0f - ((mach * m->going[j]) * m->ratio[j])));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float x = m->left[j];
    const float half = 1.0f - ((0.5f * x) * x);
    const float c = m->c[j];
    const float s = m->s[j];
    m->c[j] = (c * half) - (s * x);
    m->s[j] = (s * half) + (c * x);
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float off = r * near[j];
    const float to = (b->along[j] * m->c[j]) + (b->aside[j] * m->s[j]);
    m->going[j] = (b->aside[j] * m->c[j]) - (b->along[j] * m->s[j]);
    m->ratio[j] = 1.0f / sqrtf((1.0f + (off * off)) - ((2.0f * off) * to));
  }
}

/** What strip `k` found there (`sd_found`) is heard of: its speed's share in the air edgewise, its load by what it passes; its load's
    share toward the ear and its volume, over the distance and one less its speed that way. */
static void sd_turned(const sd_strip_t *k, const float (*w)[SD_HALF], const sd_blade_t *restrict b, sd_strips_t *restrict m)
{
  const sd_strip_t      p = *k;
  const float           slow = 1.0f / p.r;
  const float           round = 2.0f * (p.r * p.r);
  const float *restrict omega = w[SD_T_OMEGA];
  const float *restrict near = w[SD_R_NEAR];
  const float *restrict toward = w[SD_T_TOWARD];
  const float *restrict n3 = w[SD_T_WAY + 2U];
  const float *restrict thrust = w[SD_T_LOAD];
  const float *restrict torque = w[SD_T_TORQUE];
  const float *restrict gap2 = w[SD_T_GAP2];
  const float *restrict pulls = w[SD_T_PULL];
  const float *restrict slaps = w[SD_T_SLAP];
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float left = 1.0f - ((((omega[j] * p.rc) * m->going[j]) * m->ratio[j]) + toward[j]);
    const float aside = round * (1.0f - ((b->past[j] * m->c[j]) + (b->back[j] * m->s[j])));
    const float past = gap2[j] + aside;
    m->left[j] = left;
    m->aside[j] = aside;
    m->both[j] = 1.0f / (left * (past * past));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float past = gap2[j] + m->aside[j];
    m->reach[j] = (near[j] * m->ratio[j]) * (m->both[j] * (past * past));
    m->share[j] = 1.0f + (((b->over[j] * m->c[j]) + (b->ahead[j] * m->s[j])) * slow);
    m->met[j] = 1.0f + ((((pulls[j] + slaps[j]) * gap2[j]) * (gap2[j] - m->aside[j])) * (m->both[j] * m->left[j]));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float aside = (2.0f * round) - m->aside[j]; /* what lies half a turn on */
    const float past = p.behind2 + aside;
    m->met[j] += (((pulls[j] * p.after) * p.behind2) * (p.behind2 - aside)) / (past * past);
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float lift = ((m->share[j] * m->share[j]) * b->lift[j]) * m->met[j];
    const float push = ((torque[j] * p.torque) * m->going[j]) - ((thrust[j] * p.thrust) * n3[j]);
    m->felt[j] = ((m->ratio[j] * lift) * push) * m->reach[j];
  }
}

/** One strip `k` of a beating wing `wing`: its plane the hub's two first axes, the wing's angle in it its beat's half times the crank's
    sine; its lift up the second axis and its drag along its own way by the square of how fast it goes, its `skin`'s snaps on that lift's mean. */
static void sd_beaten(const sd_strip_t *k, const sd_wing_t *wing, const float (*w)[SD_HALF], const float *restrict lift, const float *restrict skin,
                      sd_strips_t *restrict m)
{
  const sd_strip_t      p = *k;
  const sd_wing_t       up = *wing;
  const float *restrict c0 = w[SD_R_COS];
  const float *restrict s0 = w[SD_R_SIN];
  const float *restrict omega = w[SD_T_OMEGA];
  const float *restrict near = w[SD_R_NEAR];
  const float *restrict n1 = w[SD_T_WAY];
  const float *restrict n2 = w[SD_T_WAY + 1U];
  const float *restrict toward = w[SD_T_TOWARD];
  const float *restrict rise = w[SD_T_LOAD];
  const float *restrict torque = w[SD_T_TORQUE];
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float a = up.beat * s0[j];
    m->turned[j] = (omega[j] * p.rc) * (((up.side * n1[j]) * sd_small_cos(a)) + (n2[j] * sd_small_sin(a)));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float c = sd_small_cos(m->turned[j]);
    const float s = sd_small_sin(m->turned[j]);
    m->share[j] = (c0[j] * c) - (s0[j] * s);
    m->to[j] = (s0[j] * c) + (c0[j] * s);
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float off = p.r * near[j];
    const float c = sd_small_cos(up.beat * m->to[j]);
    const float s = sd_small_sin(up.beat * m->to[j]);
    m->going[j] = (n2[j] * c) - ((up.side * n1[j]) * s);
    m->ratio[j] = 1.0f / sqrtf((1.0f + (off * off)) - ((2.0f * off) * (((up.side * n1[j]) * c) + (n2[j] * s))));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float speed = ((omega[j] * p.rc) * up.beat) * m->share[j];
    const float turning = 1.0f / (1.0f + (up.narrow * (m->share[j] * m->share[j])));
    m->reach[j] = (near[j] * m->ratio[j]) / (1.0f - (((speed * m->going[j]) * m->ratio[j]) + toward[j]));
    m->met[j] = (up.strokes * (m->share[j] * m->share[j])) + (up.flips * (turning * turning));
  }
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float drawn = ((torque[j] * p.torque) * (m->share[j] * fabsf(m->share[j]))) * m->going[j];
    const float lifted = ((rise[j] * p.thrust) * ((m->met[j] * lift[j]) + skin[j])) * n2[j];
    m->felt[j] = (m->ratio[j] * ((drawn * lift[j]) - lifted)) * m->reach[j];
  }
}

/** A strip into the way's sums. */
static void sd_summed(const sd_strip_t *k, const float *restrict near, const sd_strips_t *restrict m, sd_sums_t *restrict sums)
{
  const float     volume = k->volume;
  float *restrict load = &sums->load[SD_SLOPE];
  float *restrict close = &sums->near[SD_SLOPE];
  float *restrict air = &sums->volume[SD_SLOPE];
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    load[j] += m->felt[j];
    close[j] += (m->felt[j] * near[j]) * m->ratio[j];
    air[j] += volume * m->reach[j];
  }
}

/** A turning blade's hiss as its strip is heard: by the cube of how fast it goes and the square of its load where it passes something -
    between an attached blade's root of it and a stalling one's fifth power -, most off its plane, `n3` of it, and ahead of its edge. */
static void sd_hiss(const float *restrict hiss, const float *restrict n3, const sd_strips_t *restrict m, float *restrict out)
{
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float off = n3[j] * m->ratio[j];
    const float cube = ((m->share[j] * m->share[j]) * fabsf(m->share[j])) * (m->met[j] * m->met[j]);
    const float way = ((off * off) + SD_FLAT) * (1.0f + (m->going[j] * m->ratio[j]));
    out[j] = ((hiss[j] * cube) * sqrtf(fabsf(way))) * m->reach[j];
  }
}

/** ... and a beating wing's, whose plane is across its way: by how fast it goes, and as it turns over by the eddy it lets go of there. */
static void sd_whoosh(const float *restrict hiss, const sd_wing_t *wing, const sd_strips_t *restrict m, float *restrict out)
{
  const float narrow = wing->narrow;
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    const float off = m->going[j] * m->ratio[j];
    const float square = m->share[j] * m->share[j];
    const float turning = 1.0f / (1.0f + (narrow * square));
    const float cube = (square * fabsf(m->share[j])) + ((SD_LETS_GO * turning) * turning);
    out[j] = ((hiss[j] * cube) * sqrtf((off * off) + SD_FLAT)) * m->reach[j];
  }
}

/** A hiss's envelope laid at every sample, straight between; the one before the stretch `was`, its last now. */
static void sd_enveloped(const float *restrict half, float *was, bool first, float *restrict env)
{
  const float before = first ? half[0] : *was;
  env[0] = 0.5f * (before + half[0]);
  env[1] = half[0];
  for (size_t j = 1U; j < SD_HALF; j++)
  {
    env[2U * j] = 0.5f * (half[j - 1U] + half[j]);
    env[(2U * j) + 1U] = half[j];
  }
  *was = half[SD_HALF - 1U];
}

/** Every blade of hub `hub` heard a stretch along way `way`: its strips into the sums, its hiss into what is heard. */
void sd_blades(sd_engine_t *e, uint32_t hub, uint32_t way)
{
  const double  *laid = e->laid[hub];
  const uint32_t blades = (uint32_t)laid[SD_L_BLADES];
  const bool     beats = laid[SD_L_BEAT] > 0.0;
  const bool     first = (e->begun == 0U) && (e->from == 0U);
  for (uint32_t b = 0U; b < blades; b++)
  {
    const uint32_t  lane = e->lane[hub] + b;
    const sd_wing_t wing = sd_wing(laid, b);
    sd_pointed(e, hub, way, b);
    for (uint32_t s = 0U; s < SD_STRIPS; s++)
    {
      /* the hissing strip last, for its envelope to be read off it */
      const sd_strip_t strip = sd_strip(e, laid, (s + SD_HISSES + 1U) % SD_STRIPS);
      if (beats)
      {
        sd_beaten(&strip, &wing, e->rows, e->blade.lift, e->gives, &e->strip);
      }
      else
      {
        sd_found(&strip, e->rows, &e->blade, &e->strip);
        sd_turned(&strip, e->rows, &e->blade, &e->strip);
      }
      sd_summed(&strip, e->rows[SD_R_NEAR], &e->strip, &e->sums[way]);
    }
    if (beats)
    {
      sd_whoosh(e->rows[SD_T_HISS], &wing, &e->strip, e->hissed);
    }
    else
    {
      sd_hiss(e->rows[SD_T_HISS], e->rows[SD_T_WAY + 2U], &e->strip, e->hissed);
    }
    sd_enveloped(e->hissed, &e->hiss[way][lane], first, e->env);
    sd_lagged(e, e->ring[lane], e->env, &e->pressed[way][e->from]);
  }
}
