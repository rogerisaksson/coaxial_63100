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

/** A stretch a sample a place on the curve from `a` to `b` whose slopes there are `da` and `db`, over the stretch. */
static void sd_curved(const float *restrict into, double a, double b, double da, double db, float *restrict out)
{
  const float from = (float)a;
  const float s1 = (float)da;
  const float s2 = (float)(((3.0 * (b - a)) - (2.0 * da)) - db);
  const float s3 = (float)((2.0 * (a - b)) + (da + db));
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float x = into[i];
    out[i] = from + (x * (s1 + (x * (s2 + (x * s3)))));
  }
}

/** ... between the middle two of four `ends`, its slopes there their neighbours'. */
void sd_smooth(const float *restrict into, const double *ends, float *restrict out)
{
  sd_curved(into, ends[1], ends[2], 0.5 * (ends[2] - ends[0]), 0.5 * (ends[3] - ends[1]), out);
}

/** A beat's turns `turn` as its wings' mass has them: slower by `slows` of its mean through a stroke's middle, where the mass goes
    fastest, and faster at the stroke's ends, their energy and the motor's one and the same twice a beat. */
static void sd_heaved(float slows, float *restrict turn)
{
  const float by = -slows / (2.0f * SD_TURN_RAD);
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    turn[i] += by * sd_sin_turn(2.0f * turn[i]);
  }
}

/** Hub `hub`'s stretch of `seconds` along way `way` from end `a`, a sample a place: its turn and its distance on the curves
    their rates give - the doppler -, the rest through the ends before and after. The whole turns the turn is told past. */
double sd_rowed(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double seconds)
{
  const double *from = e->told[a][way][hub];
  const double *to = e->told[a + 1U][way][hub];
  const double  whole = floor(from[SD_T_TURN] / TWO_PI);
  float        *turn = e->rows[SD_T_TURN];
  float        *c = e->rows[SD_R_COS];
  float        *s = e->rows[SD_R_SIN];
  sd_curved(e->into, (from[SD_T_TURN] / TWO_PI) - whole, (to[SD_T_TURN] / TWO_PI) - whole, (from[SD_T_RATE] * seconds) / TWO_PI,
            (to[SD_T_RATE] * seconds) / TWO_PI, turn);
  sd_curved(e->into, from[SD_T_FAR], to[SD_T_FAR], from[SD_T_GOING] * seconds, to[SD_T_GOING] * seconds, e->rows[SD_T_FAR]);
  for (uint32_t k = SD_T_OMEGA; k < SD_T_RATE; k++)
  {
    const double ends[4] = {e->told[a - 1U][way][hub][k], from[k], to[k], e->told[a + 2U][way][hub][k]};
    sd_smooth(e->into, ends, e->rows[k]);
  }
  if (e->laid[hub][SD_L_SLOWS] > 0.0)
  {
    sd_heaved((float)e->laid[hub][SD_L_SLOWS], turn);
  }
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float u = turn[i] - floorf(turn[i] + 0.5f);
    c[i] = sd_cos_turn(u);
    s[i] = sd_sin_turn(u);
  }
  return whole;
}

/** One strip `k` of a turning blade, its azimuth's cosine and sine `c0`, `s0` as the hub's sound left: a step of Newton's to
    when the strip's own left, heard with it, and one more by its small turn; its load's share toward the ear and its
    volume over its distance and one less its speed that way, summed. */
static void sd_turned(const sd_strip_t *k, const float (*w)[SD_STRETCH], float inv_c, const float *restrict c0, const float *restrict s0,
                      const float *restrict gust, sd_sums_t *sums, sd_seen_t *seen)
{
  const sd_strip_t     p = *k;
  const float *restrict omega = w[SD_T_OMEGA];
  const float *restrict far = w[SD_T_FAR];
  const float *restrict n1 = w[SD_T_WAY];
  const float *restrict n2 = w[SD_T_WAY + 1U];
  const float *restrict n3 = w[SD_T_WAY + 2U];
  const float *restrict toward = w[SD_T_TOWARD];
  const float *restrict thrust = w[SD_T_LOAD];
  const float *restrict torque = w[SD_T_TORQUE];
  const float *restrict v1 = w[SD_T_EDGE];
  const float *restrict v2 = w[SD_T_EDGE + 1U];
  const float *restrict evened = w[SD_T_EVENED];
  const float *restrict gap2 = w[SD_T_GAP2];
  const float *restrict pulls = w[SD_T_PULL];
  float *restrict load = sums->load;
  float *restrict near = sums->near;
  float *restrict volume = sums->volume;
  float *restrict across = seen->across;
  float *restrict off = seen->off;
  float *restrict reach = seen->reach;
  float *restrict share = seen->share;
  float *restrict met = seen->pull;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float d0 = p.rc * ((n1[i] * c0[i]) + (n2[i] * s0[i]));
    const float x0 = omega[i] * d0;
    const float cx = sd_small_cos(x0);
    const float sx = sd_small_sin(x0);
    const float c1 = (c0[i] * cx) - (s0[i] * sx);
    const float s1 = (s0[i] * cx) + (c0[i] * sx);
    const float r2 = (far[i] * far[i]) + (p.r * p.r);
    const float twice = (2.0f * far[i]) * p.r;
    const float far1 = sqrtf(r2 - (twice * ((n1[i] * c1) + (n2[i] * s1))));
    const float m1 = ((omega[i] * p.rc) * ((n2[i] * c1) - (n1[i] * s1))) * (far[i] / far1);
    const float x1 = (omega[i] * (((far[i] - far1) * inv_c) - d0)) / (1.0f - m1);
    const float half = 1.0f - ((0.5f * x1) * x1);
    const float c2 = (c1 * half) - (s1 * x1);
    const float s2 = (s1 * half) + (c1 * x1);
    const float going = (n2[i] * c2) - (n1[i] * s2);
    const float inv = 1.0f / sqrtf(r2 - (twice * ((n1[i] * c2) + (n2[i] * s2))));
    const float ratio = far[i] * inv;
    const float speed = omega[i] * p.r;
    const float reached = inv / (1.0f - ((((speed * inv_c) * going) * ratio) + toward[i]));
    const float faster = 1.0f + (((v2[i] * c2) - (v1[i] * s2)) / speed);
    const float aside = (2.0f * (p.r * p.r)) * (1.0f - ((c2 * p.arm_c) + (s2 * p.arm_s)));
    const float past = gap2[i] + aside;
    const float pull = 1.0f + (((pulls[i] * gap2[i]) * (gap2[i] - aside)) / (past * past));
    const float lift = (((faster * faster) * evened[i]) * pull) * (1.0f + gust[i]);
    const float felt = ((ratio * lift) * (((torque[i] * p.torque) * going) - ((thrust[i] * p.thrust) * n3[i]))) * reached;
    load[i] += felt;
    near[i] += felt * inv;
    volume[i] += p.volume * reached;
    across[i] = going * ratio;
    off[i] = n3[i] * ratio;
    reach[i] = reached;
    share[i] = faster;
    met[i] = pull;
  }
}

/** How a wing's lift lies over its beat: by the square of how fast it goes, a share of the mean, and as it turns over at the
    stroke's ends, over in `narrow` (one over the square of the share of its speed that lasts to). */
typedef struct
{
  float strokes;
  float flips;
  float narrow;
} sd_lift_t;

static sd_lift_t sd_lift(const double *laid)
{
  const double narrow = 1.0 / (laid[SD_L_FLIP] * laid[SD_L_FLIP]);
  const double whole = (2.0 * (1.0 + narrow)) * (sqrt(1.0 + narrow) / (2.0 + narrow)); /* one over the pulse's own mean */
  sd_lift_t    lift;
  lift.strokes = (float)(2.0 * (1.0 - laid[SD_L_FLIPS]));
  lift.flips = (float)(laid[SD_L_FLIPS] * whole);
  lift.narrow = (float)narrow;
  return lift;
}

/** One strip `k` of a beating wing, `side` 1 on the right and -1 on the left, its crank's cosine and sine `c0`, `s0`: its
    plane the hub's two first axes, the wing's angle in it `beat` rad times the crank's sine; its `lift` up the second axis
    and its drag along its own way by the square of how fast it goes. */
static void sd_beaten(const sd_strip_t *k, const float (*w)[SD_STRETCH], float inv_c, float beat, float side, const sd_lift_t *lift,
                      const float *restrict gust, sd_sums_t *sums, sd_seen_t *seen)
{
  const sd_lift_t      up = *lift;
  const sd_strip_t     p = *k;
  const float *restrict c0 = w[SD_R_COS];
  const float *restrict s0 = w[SD_R_SIN];
  const float *restrict omega = w[SD_T_OMEGA];
  const float *restrict far = w[SD_T_FAR];
  const float *restrict n1 = w[SD_T_WAY];
  const float *restrict n2 = w[SD_T_WAY + 1U];
  const float *restrict toward = w[SD_T_TOWARD];
  const float *restrict rise = w[SD_T_LOAD];
  const float *restrict torque = w[SD_T_TORQUE];
  float *restrict load = sums->load;
  float *restrict near = sums->near;
  float *restrict volume = sums->volume;
  float *restrict across = seen->across;
  float *restrict off = seen->off;
  float *restrict reach = seen->reach;
  float *restrict share = seen->share;
  float *restrict met = seen->pull;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float a0 = beat * s0[i];
    const float d0 = p.rc * (((side * n1[i]) * sd_small_cos(a0)) + (n2[i] * sd_small_sin(a0)));
    const float x0 = omega[i] * d0;
    const float c1 = (c0[i] * sd_small_cos(x0)) - (s0[i] * sd_small_sin(x0));
    const float s1 = (s0[i] * sd_small_cos(x0)) + (c0[i] * sd_small_sin(x0));
    const float c2 = sd_small_cos(beat * s1);
    const float s2 = sd_small_sin(beat * s1);
    const float along = ((side * n1[i]) * c2) + (n2[i] * s2);
    const float going = (n2[i] * c2) - ((side * n1[i]) * s2);
    const float inv = 1.0f / sqrtf(((far[i] * far[i]) + (p.r * p.r)) - (((2.0f * far[i]) * p.r) * along));
    const float ratio = far[i] * inv;
    const float speed = ((omega[i] * p.r) * beat) * c1;
    const float reached = inv / (1.0f - ((((speed * inv_c) * going) * ratio) + toward[i]));
    const float drawn = ((torque[i] * p.torque) * (c1 * fabsf(c1))) * going;
    const float turned = 1.0f / (1.0f + (up.narrow * (c1 * c1)));
    const float lifted = ((rise[i] * p.thrust) * ((up.strokes * (c1 * c1)) + (up.flips * (turned * turned)))) * n2[i];
    const float felt = ((ratio * (1.0f + gust[i])) * (drawn - lifted)) * reached;
    load[i] += felt;
    near[i] += felt * inv;
    volume[i] += p.volume * reached;
    across[i] = 0.0f;
    off[i] = going * ratio;
    reach[i] = reached;
    share[i] = fabsf(c1);
    met[i] = 1.0f;
  }
}

/** A blade's hiss as its strip is heard: by the cube of how fast it goes and the square of its load where it passes something -
    between an attached blade's root of it and a stalling one's fifth power -, most off its plane and ahead of its edge. */
static void sd_hiss(const float *restrict hiss, const sd_seen_t *seen, float *restrict env)
{
  const float *restrict across = seen->across;
  const float *restrict off = seen->off;
  const float *restrict reach = seen->reach;
  const float *restrict share = seen->share;
  const float *restrict met = seen->pull;
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    const float cube = ((share[i] * share[i]) * fabsf(share[i])) * (met[i] * met[i]);
    const float way = ((off[i] * off[i]) + SD_FLAT) * (1.0f + across[i]);
    env[i] = ((hiss[i] * cube) * sqrtf(fabsf(way))) * reach[i];
  }
}

static sd_strip_t sd_strip(const sd_engine_t *e, const double *laid, uint32_t s)
{
  sd_strip_t k;
  k.r = (float)laid[SD_L_R + s];
  k.rc = (float)(laid[SD_L_R + s] / e->air[SD_A_C]);
  k.thrust = (float)laid[SD_L_THRUST + s];
  k.torque = (float)(laid[SD_L_TORQUE + s] / laid[SD_L_R + s]);
  k.volume = (float)(laid[SD_L_VOLUME + s] * e->air[SD_A_RHO]);
  k.arm_c = (float)laid[SD_L_ARM];
  k.arm_s = (float)laid[SD_L_ARM + 1U];
  return k;
}

/** Every blade of hub `hub` heard a stretch along way `way`: its strips into the sums, its hiss into what is heard. */
void sd_blades(sd_engine_t *e, uint32_t hub, uint32_t way)
{
  const double  *laid = e->laid[hub];
  const uint32_t blades = (uint32_t)laid[SD_L_BLADES];
  const float    inv_c = (float)(1.0 / e->air[SD_A_C]);
  const double   lag = e->air[SD_A_RATE] / e->air[SD_A_C];
  const sd_lift_t lift = sd_lift(laid);
  for (size_t i = 0U; i < SD_STRETCH; i++)
  {
    e->lag[i] = e->rows[SD_T_FAR][i] * (float)lag;
  }
  for (uint32_t b = 0U; b < blades; b++)
  {
    const uint32_t lane = (hub * SD_BLADES) + b;
    const double   first = (TWO_PI * (double)b) / (double)blades;
    const float    cb = (float)cos(first);
    const float    sb = (float)sin(first);
    for (size_t i = 0U; i < SD_STRETCH; i++)
    {
      e->blade_c[i] = (e->rows[SD_R_COS][i] * cb) - (e->rows[SD_R_SIN][i] * sb);
      e->blade_s[i] = (e->rows[SD_R_SIN][i] * cb) + (e->rows[SD_R_COS][i] * sb);
      e->env[i] = e->rows[SD_T_GUST][i] * e->gusts[i][lane];
    }
    for (uint32_t s = 0U; s < SD_STRIPS; s++)
    {
      /* the hissing strip last, for its envelope to be read off it */
      const uint32_t   at = (s + SD_HISSES + 1U) % SD_STRIPS;
      const sd_strip_t strip = sd_strip(e, laid, at);
      if (laid[SD_L_BEAT] > 0.0)
      {
        sd_beaten(&strip, e->rows, inv_c, (float)laid[SD_L_BEAT], (b == 0U) ? 1.0f : -1.0f, &lift, e->env, &e->sums, &e->seen);
      }
      else
      {
        sd_turned(&strip, e->rows, inv_c, e->blade_c, e->blade_s, e->env, &e->sums, &e->seen);
      }
    }
    sd_hiss(e->rows[SD_T_HISS], &e->seen, e->env);
    sd_lagged(e, lane, e->lag, e->env, &e->heard[way][e->from]);
  }
}
