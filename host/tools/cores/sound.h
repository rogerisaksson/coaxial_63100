/** sound.h - a craft heard: its layouts, its engine's memory and its entries, as tools.cores.sound calls them. */
#ifndef SOUND_H
#define SOUND_H

#include <stddef.h>
#include <stdint.h>

/* A block's samples, a stretch's - between whose two ends a way is a curve -, a block's stretches and the ends told: its
   stretches', the one before them and the one after, for every row to go through the ends without a kink. */
#define SD_BLOCK     480U
#define SD_STRETCH   120U
#define SD_STRETCHES 4U
#define SD_ENDS      7U
/* ... of which the first so many are the block before's. */
#define SD_CARRIED 3U
/* The ways a sound comes: straight, and off the floor. What a craft has at the most: its hubs, a hub's blades, a blade's
   strips, a hub's tones, its airframe's noises; a noise lane a blade and one each of the airframe's. */
#define SD_WAYS   2U
#define SD_HUBS   4U
#define SD_BLADES 3U
#define SD_STRIPS 4U
#define SD_TONES  6U
#define SD_BODY   4U
#define SD_LANES  16U
/* A lane's colour, its numbers: its pole over its hump and its pole under it, each of that one's Hz, one over the Q of its
   resonance about it, how much of that is in it. */
#define SD_COLOUR 4U
#define SD_C_OVER  0U
#define SD_C_UNDER 1U
#define SD_C_DAMP  2U
#define SD_C_PEAK  3U
/* The humps, a fifth of an octave apart from the least on, a lane's own loudness is laid at. */
#define SD_HUMPS 48U
/* The states kept, a noise lane's ring - 0.68 s of it, 236 m - and an ear's, samples: powers of two. */
#define SD_KEPT 256U
#define SD_RING 32768U
#define SD_EAR  128U

/* A state's places: its time, the craft's place, its speed, its turn (a row an axis of the world), its way through the
   air in its own axes; then each hub's (SD_OF_HUB), then the airframe's noises, each its Pa at 1 m and its Hz. */
#define SD_AT      1U
#define SD_VEL     4U
#define SD_TURN    7U
#define SD_THROUGH 16U
#define SD_HUB     19U
#define SD_OF_HUB  15U
#define SD_FRAME   79U
#define SD_STATE   87U
/* A hub's of a state: rad/s, N, N m, its hiss Pa at 1 m, that one's hump Hz, its gusts' share of its load and their Hz, how far
   under its blades is what they pass once a turn, m, and what that adds to a blade's load, a share; then its tones, Pa at 1 m. */
#define SD_H_OMEGA  0U
#define SD_H_THRUST 1U
#define SD_H_TORQUE 2U
#define SD_H_HISS   3U
#define SD_H_HUMP   4U
#define SD_H_GUST   5U
#define SD_H_GUSTS  6U
#define SD_H_GAP    7U
#define SD_H_PULL   8U
#define SD_H_TONES  9U

/* A hub as it is laid: its blades, its beat's rad (none: it turns), its place in the craft and its three axes there, the way of what
   its blades pass (cos, sin), the radius its edgewise air is told at, its turn as it begins, rad; its strips' radii, thrust's
   shares, torque's and volumes; its tones' orders of its own turn; its hiss's colour; of a beat, how much slower than its mean
   it goes through a stroke's middle, a share, its gear's load as the wings' mass is swung, over the mean, and the share of the
   lift that comes as they turn over and how long that lasts, of a stroke's speed; how much its gear's tones grow and fade a
   turn. */
#define SD_L_BLADES 0U
#define SD_L_BEAT   1U
#define SD_L_AT     2U
#define SD_L_AXES   5U
#define SD_L_ARM    14U
#define SD_L_RADIUS 16U
#define SD_L_FIRST  17U
#define SD_L_R      18U
#define SD_L_THRUST 22U
#define SD_L_TORQUE 26U
#define SD_L_VOLUME 30U
#define SD_L_ORDERS 34U
#define SD_L_COLOUR 40U
#define SD_L_SLOWS  44U
#define SD_L_HEAVES 45U
#define SD_L_FLIPS  46U
#define SD_L_FLIP   47U
#define SD_L_RUNOUT 48U
#define SD_LAID     49U
/* ... of which tones the first so many are the motor's, the rest its gear's. */
#define SD_MOTOR 4U

/* The air and the head: the speed of sound, m/s, the air's density, kg/m3, the samples a second, the floor's share given
   back and its pole's Hz, what the air takes (the pole's Hz at 1 m), the head's radius, m, the level's own numbers. */
#define SD_A_C      0U
#define SD_A_RHO    1U
#define SD_A_RATE   2U
#define SD_A_FLOOR  3U
#define SD_A_DULL   4U
#define SD_A_FAR    5U
#define SD_A_HEAD   6U
#define SD_A_LEVEL  7U
#define SD_A_LEAST  8U
#define SD_A_RISE   9U
#define SD_A_FALL   10U
#define SD_AIR      11U

/* A hub along a way as a stretch's end is told it (SD_TOLD doubles), and a stretch of it a sample a place (SD_ROWS floats):
   its turn as the sound left - rad and how fast that is heard to go by; turns -, how far off it was and what that changes by,
   m and m/s, then what goes smoothly through the ends: how fast it turned, rad/s, the way to the ear in its own axes, its
   own speed that way over the sound's, a blade's load along its axis - a wing's in its plane -, N, and torque, N m, the air
   through its plane, m/s, what keeps the load's mean under that, its gusts' share, its hiss, Pa at 1 m, the gap of what its blades
   pass, m2, and that one's pull, and its tones, Pa at 1 m. */
#define SD_T_TURN   0U
#define SD_T_FAR    1U
#define SD_T_OMEGA  2U
#define SD_T_WAY    3U
#define SD_T_TOWARD 6U
#define SD_T_LOAD   7U
#define SD_T_TORQUE 8U
#define SD_T_EDGE   9U
#define SD_T_EVENED 11U
#define SD_T_GUST   12U
#define SD_T_HISS   13U
#define SD_T_GAP2   14U
#define SD_T_PULL   15U
#define SD_T_TONES  16U
#define SD_T_RATE   22U
#define SD_T_GOING  23U
#define SD_TOLD     24U
/* ... and of the stretch's rows the turn's cosine and sine in place of the two rates. */
#define SD_R_COS 22U
#define SD_R_SIN 23U
#define SD_ROWS  24U

/* The airframe along a way at an end: m to the ear, its noises' Pa at 1 m, each ear's lag behind the head's middle,
   samples, and treble by the head's shadow. */
#define SD_F_FAR   0U
#define SD_F_NOISE 1U
#define SD_F_LAG   5U
#define SD_F_SHADE 7U
#define SD_FRAMED  9U

/* An ear: the pairs of poles that let go what is too low to hear, and the poles of its weight (the A curve's). */
#define SD_PAIRS 2U
#define SD_POLES 6U

/** What the strips of every hub sum along a way: the load over its distance, that again over it, the volume over it. */
typedef struct
{
  float load[SD_STRETCH];
  float near[SD_STRETCH];
  float volume[SD_STRETCH];
} sd_sums_t;

/** A strip as it is heard: how far it goes toward the ear, how far that lies off its plane, its reach, its speed's share, its load
    by what it passes. */
typedef struct
{
  float across[SD_STRETCH];
  float off[SD_STRETCH];
  float reach[SD_STRETCH];
  float share[SD_STRETCH];
  float pull[SD_STRETCH];
} sd_seen_t;

/** A blade element: its radius, that over the sound's speed, its shares of its blade's thrust and torque, its volume's
    air, and the way of what it passes. */
typedef struct
{
  float r;
  float rc;
  float thrust;
  float torque;
  float volume;
  float arm_c;
  float arm_s;
} sd_strip_t;

typedef struct
{
  double states[SD_KEPT][SD_STATE];
  double phases[SD_KEPT][SD_HUBS];
  double slopes[SD_KEPT][SD_HUBS][2]; /* the thrust's and the torque's, a second */
  uint32_t said;                      /* states so far */
  uint32_t hubs;
  double laid[SD_HUBS][SD_LAID];
  double air[SD_AIR];
  double lags[SD_WAYS][SD_HUBS + 1U]; /* s on each way, the craft's middle last */
  double told[SD_ENDS][SD_WAYS][SD_HUBS][SD_TOLD];
  double frame[SD_ENDS][SD_WAYS][SD_FRAMED];
  uint32_t heard_row; /* the state the craft is heard in */
  uint32_t begun; /* whether the ends carried over are this flight's */
  uint32_t at;    /* the noise ring's head */
  uint32_t dice[SD_LANES];
  double colour[SD_COLOUR][SD_LANES];
  float whole[SD_HUMPS][SD_LANES]; /* one over a lane's rms of white noise of one's, by its hump */
  float low[SD_LANES];
  float lower[SD_LANES];
  float band1[SD_LANES];
  float band2[SD_LANES];
  float gust1[SD_LANES];
  float gust2[SD_LANES];
  float into[SD_STRETCH]; /* how far into a stretch each sample is */
  float gusts[SD_STRETCH][SD_LANES];
  float ring[SD_RING][SD_LANES];
  float rows[SD_ROWS][SD_STRETCH];
  sd_sums_t sums;
  sd_seen_t seen;
  float blade_c[SD_STRETCH];
  float blade_s[SD_STRETCH];
  float env[SD_STRETCH];
  float swung[2][SD_STRETCH]; /* what of a hub's motor's tones and of its gear's is heard at each sample, a share */
  float lag[SD_STRETCH];
  float far[SD_STRETCH];
  float heard[SD_WAYS][SD_BLOCK]; /* the pressure at the head's middle, Pa, before the air's and the floor's loss */
  uint32_t from;                  /* the stretch at hand's first sample of it */
  float load[SD_WAYS][2];
  float near[SD_WAYS];
  float volume[SD_WAYS][2];
  double dull[SD_WAYS];
  float ears[SD_WAYS][SD_EAR];
  uint32_t ear_at;
  double shade_in[2][SD_WAYS];
  double shade_out[2][SD_WAYS];
  double low_tan;             /* the lowest heard's turn a sample, its half's tangent */
  double lows[2][SD_PAIRS][2]; /* ... each ear's two pairs of poles under it */
  double poles[SD_POLES];      /* the ear's weight's poles' shares a sample, those under it first */
  double weight[2][SD_POLES];
  double level; /* the weighed pressure's mean square the ear is used to, Pa2 */
  double gain;
  double fade;
} sd_engine_t;

/* sound_ear.c */
void   sd_eared(sd_engine_t *e);
void   sd_settled(sd_engine_t *e);
double sd_headphones(sd_engine_t *e, uint32_t a, double gain, double next, float *out);

/* sound.c */
size_t sd_bytes(void);
void   sd_begin(sd_engine_t *e, uint32_t hubs, const double *laid, const double *body, const double *air, uint32_t seed);
void   sd_cut(sd_engine_t *e);
double sd_block(sd_engine_t *e, double t0, double t1, const double *ears, double fade, float *out);
void   sd_pressed(const sd_engine_t *e, float *out);
/* sound_way.c */
void sd_said(sd_engine_t *e, const double *state);
void sd_ways(sd_engine_t *e, uint32_t end, double t, const double *ear);
/* sound_blade.c */
void   sd_smooth(const float *restrict into, const double *ends, float *restrict out);
double sd_rowed(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double seconds);
void   sd_blades(sd_engine_t *e, uint32_t hub, uint32_t way);
/* sound_noise.c */
void sd_coloured(sd_engine_t *e, const double *body);
void sd_hissed(sd_engine_t *e);
void sd_swung(sd_engine_t *e, uint32_t hub);
void sd_lagged(const sd_engine_t *e, uint32_t lane, const float *restrict lag, const float *restrict env, float *restrict out);
void sd_toned(const sd_engine_t *e, const double *orders, double whole, float *restrict out);

#endif
