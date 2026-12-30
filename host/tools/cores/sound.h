/** sound.h - a craft heard: its layouts, its engine's memory and its entries, as tools.cores.sound calls them. */
#ifndef SOUND_H
#define SOUND_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* A block's samples, a stretch's - between whose two ends a way is a curve -, a block's stretches and the ends told: its
   stretches', the one before them and the one after, for every row to go through the ends without a kink. */
#define SD_BLOCK     480U
#define SD_STRETCH   120U
#define SD_STRETCHES 4U
#define SD_ENDS      7U
/* What a blade's way and load give goes smoothly, a tenth of the samples' rate at the most: it is reckoned at every other sample,
   and the samples between laid by six taps. So many half samples of it are kept: a slope's two either way and the taps' three. */
#define SD_HALF  60U
#define SD_SLOPE 4U
#define SD_TAPS  5U
/* ... of which the first so many are the block before's. */
#define SD_CARRIED 3U
/* The ways a sound comes: straight, and off the floor. What a craft has at the most: its hubs, a hub's blades, a blade's
   strips, a hub's tones, its airframe's noises; a noise lane a blade and one each of the airframe's; what of it strikes something.
   A library is built for a craft where nothing else is said: the robot's says its joints, that none has a blade, and its limbs. */
#ifndef SD_HUBS
#define SD_HUBS 4U
#endif
#ifndef SD_BLADES
#define SD_BLADES 3U
#endif
#ifndef SD_LANES
#define SD_LANES 16U
#endif
#ifndef SD_LIMBS
#define SD_LIMBS 1U
#endif
#define SD_WAYS   2U
#define SD_STRIPS 4U
#define SD_TONES  6U
#define SD_ORDERS 2U
#define SD_BODY   4U
/* A lane's colour, its numbers: its pole over its hump and its pole under it, each of that one's Hz, one over the Q of its
   resonance about it, how much of that is in it. */
#define SD_COLOUR 4U
#define SD_C_OVER  0U
#define SD_C_UNDER 1U
#define SD_C_DAMP  2U
#define SD_C_PEAK  3U
/* What a lane is laid by: its poles' shares a sample, its resonance's turn, one over that one's whole, how much of it is heard, one
   over its loudness; its gusts' pole and one over theirs. What it keeps on: its poles, its resonance's two, its gusts' two. */
#define SD_COEFS   8U
#define SD_F_OVER  0U
#define SD_F_UNDER 1U
#define SD_F_TURN  2U
#define SD_F_PART  3U
#define SD_F_PEAK  4U
#define SD_F_WHOLE 5U
#define SD_F_SLOW  6U
#define SD_F_FULL  7U
#define SD_HELD    6U
/* The humps, a fifth of an octave apart from the least on, a lane's own loudness is laid at. */
#define SD_HUMPS 48U
/* The states kept, a noise lane's ring - 0.68 s of it, 236 m - and an ear's, samples: powers of two. */
#define SD_KEPT 256U
#define SD_RING 32768U
#define SD_EAR  64U

/* A state's places: its time, the craft's place, its speed, its turn (a row an axis of the world), its way through the
   air in its own axes; then each hub's (SD_OF_HUB), then the airframe's noises, each its Pa at 1 m and its Hz; then each limb's
   (SD_OF_LIMB): how much of what it bears is borne by boards, a share, and where along their bay between two joists, a share. */
#define SD_AT      1U
#define SD_VEL     4U
#define SD_TURN    7U
#define SD_THROUGH 16U
#define SD_HUB     19U
#define SD_OF_HUB  15U
#define SD_FRAME   (SD_HUB + (SD_HUBS * SD_OF_HUB))
#define SD_LIMB    (SD_FRAME + (2U * SD_BODY))
#define SD_OF_LIMB 2U
#define SD_STATE   (SD_LIMB + (SD_LIMBS * SD_OF_LIMB))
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
   shares, torque's and volumes; its motor's first tone's order of its own turn and its gear's; its hiss's colour; of a beat, how
   much slower than its mean it goes through a stroke's middle, a share, its gear's load as the wings' mass is swung, over the
   mean, and the share of the lift that comes as they turn over and how long that lasts, of a stroke's speed; how much its gear's
   tones grow and fade a turn. */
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
#define SD_L_COLOUR 36U
#define SD_L_SLOWS  40U
#define SD_L_HEAVES 41U
#define SD_L_FLIPS  42U
#define SD_L_FLIP   43U
#define SD_L_RUNOUT 44U
#define SD_LAID     45U
/* A hub's tones: its motor's at once, twice, three and six times its first's order, then its gear's at once and twice. */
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

/* What a limb strikes, its numbers: the boards' first beat between two joists, Hz, and one over its Q; what a newton on them is heard as a
   metre off over that beat, Pa; what a sole hisses by the newtons a second that come on to it, to the power 1.5, Pa rms a metre off, in
   the airframe's last noise's colour; then each limb's sole's own beat, Hz, and one over that one's Q. The boards' beats: once, twice, three and four
   times over the bay, each by its square as often. */
#define SD_G_BOARD  0U
#define SD_G_RINGS  1U
#define SD_G_LOUD   2U
#define SD_G_TREAD  3U
#define SD_G_SOLES  4U
#define SD_GROUND   (SD_G_SOLES + (2U * SD_LIMBS))
#define SD_BEATS    4U
/* The room it is in, its numbers: how loud it is there over how loud a metre off, a share - none, no room -, how long a sound takes to go
   down by 60 dB, s, over how many Hz it takes half as long, how large it is, m3. The lines it is laid in, a power of two, and the
   longest, samples: so many stretches. */
#define SD_O_LOUD  0U
#define SD_O_LASTS 1U
#define SD_O_DULL  2U
#define SD_O_LARGE 3U
#define SD_ROOM    4U
#define SD_LINES   64U
#define SD_LINE    (16U * SD_STRETCH)

/* A hub along a way as a stretch's end is told it (SD_TOLD doubles): its turn as the sound left, rad, and how far off it was, m;
   then what goes smoothly through the ends: the way to the ear in its own axes, its own speed that way over the sound's, a
   blade's load along its axis - a wing's in its plane -, N, and torque, N m, the air through its plane, m/s; then what goes
   straight from one to the next: how fast it turned, rad/s, what keeps the load's mean under that air, its gusts' share, its hiss,
   Pa at 1 m, the gap of what its blades pass, m2, and that one's pull, and its tones, Pa at 1 m; last how fast that turn is heard
   to go by, rad/s, and what the distance changes by, m/s. */
#define SD_T_TURN   0U
#define SD_T_FAR    1U
#define SD_T_WAY    2U
#define SD_T_TOWARD 5U
#define SD_T_LOAD   6U
#define SD_T_TORQUE 7U
#define SD_T_EDGE   8U
#define SD_T_OMEGA  10U
#define SD_T_EVENED 11U
#define SD_T_GUST   12U
#define SD_T_HISS   13U
#define SD_T_GAP2   14U
#define SD_T_PULL   15U
#define SD_T_TONES  16U
#define SD_T_RATE   22U
#define SD_T_GOING  23U
#define SD_TOLD     24U
/* ... and at every other sample of a stretch (SD_ROWS rows): in place of the turn and the distance the turn's cosine and one over the
   distance, the turn's sine after what is told, the edgewise air over the turn's rate. */
#define SD_R_COS  SD_T_TURN
#define SD_R_NEAR SD_T_FAR
#define SD_R_SIN  16U
#define SD_ROWS   17U

/* The airframe along a way at an end: m to the ear, its noises' Pa at 1 m, each ear's lag behind the head's middle,
   samples, and treble by the head's shadow. */
#define SD_F_FAR   0U
#define SD_F_NOISE 1U
#define SD_F_LAG   5U
#define SD_F_SHADE 7U
#define SD_FRAMED  9U

/* The poles of an ear's weight (the A curve's). */
#define SD_POLES 6U

/** What the strips of every hub sum along a way, at every other sample: the load over its distance, that again over it, the volume over
    it; the last SD_SLOPE of each before them. */
typedef struct
{
  float load[SD_SLOPE + SD_HALF];
  float near[SD_SLOPE + SD_HALF];
  float volume[SD_SLOPE + SD_HALF];
} sd_sums_t;

/** A blade as its strips share it: how far it points to the ear and across that, how far to what it passes and across that, how much
    faster it meets the edgewise air by where it points, what its load is swung by. */
typedef struct
{
  float along[SD_HALF];
  float aside[SD_HALF];
  float over[SD_HALF];
  float past[SD_HALF];
  float ahead[SD_HALF];
  float back[SD_HALF];
  float lift[SD_HALF];
} sd_blade_t;

/** A strip on its way to being heard, a short step a row: no step waits on more than the one before, so the next samples' run beside
    it. `reach` one over its distance and one less its speed to the ear, `share` its speed's share, `met` its load by what it passes. */
typedef struct
{
  float turned[SD_HALF];
  float c[SD_HALF];
  float s[SD_HALF];
  float to[SD_HALF];
  float going[SD_HALF];
  float ratio[SD_HALF];
  float left[SD_HALF];
  float aside[SD_HALF];
  float both[SD_HALF];
  float reach[SD_HALF];
  float share[SD_HALF];
  float met[SD_HALF];
  float felt[SD_HALF];
} sd_strips_t;

/** A blade element: its radius, that over the sound's speed, its shares of its blade's thrust and torque, its volume's air. */
typedef struct
{
  float r;
  float rc;
  float thrust;
  float torque;
  float volume;
} sd_strip_t;

/** What hears: each ear's and way's lanes side by side - left and right of the straight way, then of the floor's. */
typedef struct
{
  float  ways[SD_WAYS][SD_EAR + SD_STRETCH]; /* each way's sound at the head, the last SD_EAR samples before a stretch */
  float  dull[SD_WAYS];
  float  shade_in[4];
  float  shade_out[4];
  float  low1[4]; /* the two pairs of poles under what is heard, two ears' first pair, then their second */
  float  low2[4];
  float  passed[2];     /* what the first pair let through a sample ago */
  float  weight[16];    /* the ear's weight's poles, each the two ears' */
  float  weighed[16];   /* ... and what each let through a sample ago */
  float  share[16];     /* a pole's share a sample */
  float  over[16];      /* whether it takes what is under it, one, or over it, none */
  float  turn;          /* the lowest heard's turn a sample, its half's tangent */
  float  damp[4];       /* one over a pair's Q */
  float  part[4];       /* one over a pair's whole */
  float  corner;        /* the head's shadow's corner */
  double level;         /* the weighed pressure's mean square the ear is used to, Pa2 */
  double gain;
  double fade;
} sd_ear_t;

/** What a craft strikes: a limb a lane, its sole first and each beat of the boards under it after that. */
typedef struct
{
  float turn[1U + SD_BEATS][SD_LIMBS]; /* a beat's turn a sample, its half's tangent */
  float damp[1U + SD_BEATS][SD_LIMBS]; /* one over its Q */
  float part[1U + SD_BEATS][SD_LIMBS]; /* one over its whole */
  float loud;                          /* a newton's Pa a metre off */
  float held1[1U + SD_BEATS][SD_LIMBS];
  float held2[1U + SD_BEATS][SD_LIMBS];
  float under[SD_BEATS][SD_LIMBS]; /* how much each beat has of a limb where it stands */
  float tread[SD_LIMBS];           /* what a sole hisses by its beat's swing, Pa, and that where it stands */
  float hisses[SD_LIMBS];
  bool  there;
} sd_ground_t;

/** The room: lines of its sound, each as long as an echo is late, turned into one another. */
typedef struct
{
  float    line[SD_LINES][2U * SD_LINE]; /* ... laid twice over, a stretch of it one run wherever it begins */
  float    out[SD_LINES][SD_STRETCH];    /* what comes out of them */
  uint32_t back[SD_LINES];               /* how long each is, samples */
  float    keeps[SD_LINES];              /* what is left of a sound that has gone through it, and what a sample either side has of that */
  float    beside[SD_LINES];
  float    takes[SD_LINES];              /* which way it takes a sound in, and what either ear has of it */
  float    gives[2][SD_LINES];
  float    ears[2][SD_STRETCH];
  float    low[2];                       /* either ear's low tones, that both have, and their pole's share a sample */
  float    alike;
  float    loud;                         /* what of them is heard ... */
  float    heard[SD_STRETCH][2];         /* ... at both ears */
  uint32_t at;
  bool     there;
} sd_room_t;

typedef struct
{
  double   states[SD_KEPT][SD_STATE];
  double   phases[SD_KEPT][SD_HUBS];
  double   slopes[SD_KEPT][SD_HUBS][2]; /* the thrust's and the torque's, a second */
  uint32_t said;                        /* states so far */
  uint32_t hubs;
  double   laid[SD_HUBS][SD_LAID];
  double   air[SD_AIR];
  double   lags[SD_WAYS][SD_HUBS + 1U];  /* s on each way, the craft's middle last */
  double   heard[SD_WAYS][SD_HUBS + 1U]; /* ... and the s its sound leaves in in a second heard */
  double   told[SD_ENDS][SD_WAYS][SD_HUBS][SD_TOLD];
  double   frame[SD_ENDS][SD_WAYS][SD_FRAMED];
  uint32_t heard_row; /* the state the craft is heard in */
  uint32_t laid_row;  /* ... and the one the lanes' filters are laid by */
  uint32_t begun;     /* whether the ends carried over are this flight's */
  uint32_t from;      /* the stretch at hand's first sample of its block */
  /* the noise: a lane a blade there is, then the airframe's */
  uint32_t lanes;
  uint32_t body;            /* the airframe's first */
  uint32_t lane[SD_HUBS];   /* a hub's first */
  uint32_t at;              /* the noise ring's head */
  uint32_t dice[SD_LANES];
  uint32_t hump[SD_LANES]; /* where in a state its hump is told, and how fast its gusts turn over */
  uint32_t slow[SD_LANES];
  double   colour[SD_COLOUR][SD_LANES];
  float    whole[SD_HUMPS][SD_LANES]; /* one over a lane's rms of white noise of one's, by its hump */
  float    coef[SD_COEFS][SD_LANES];
  float    held[SD_HELD][SD_LANES];
  float    noise[SD_STRETCH][SD_LANES];
  float    gusts[SD_STRETCH][SD_LANES];
  float    ring[SD_LANES][SD_RING];
  float    hiss[SD_WAYS][SD_LANES]; /* a blade's hiss's envelope a half sample before a stretch */
  /* a hub's stretch along a way */
  float       into[SD_STRETCH]; /* how far into a stretch each sample is */
  float       half[SD_HALF];    /* ... and every other one */
  float       turn[SD_STRETCH];
  float       far[SD_STRETCH];
  int32_t     back[SD_STRETCH]; /* where in the ring a noise heard at each sample left, and how far between two there */
  float       part[SD_STRETCH];
  float       swung[2][SD_STRETCH]; /* what of a hub's motor's tones and of its gear's is heard at each sample, a share */
  float       env[SD_STRETCH];
  float       rows[SD_ROWS][SD_HALF];
  float       blade_c[SD_HALF];
  float       blade_s[SD_HALF];
  float       hissed[SD_HALF];
  sd_blade_t  blade;
  sd_strips_t strip;
  sd_sums_t   sums[SD_WAYS];
  float       smooth[SD_WAYS][SD_TAPS + SD_HALF]; /* the strips' pressure, every other sample */
  float       pressed[SD_WAYS][SD_BLOCK];         /* the pressure at the head's middle, Pa, before the air's and the floor's loss */
  float       borne[SD_BLOCK][SD_LIMBS];          /* what each limb bears at each sample, N */
  float       struck[SD_RING];                    /* what they strike is heard as a metre off, Pa: a ring as the noise's */
  sd_ground_t ground;
  sd_room_t   room;
  sd_ear_t    ear;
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
/* sound_struck.c */
void sd_grounded(sd_engine_t *e, const double *ground);
void sd_rested(sd_engine_t *e);
void sd_struck(sd_engine_t *e);
/* sound_room.c */
void sd_roomed(sd_engine_t *e, const double *room);
void sd_emptied_room(sd_engine_t *e);
void sd_clicked(sd_engine_t *e, uint32_t stretches, float *out);
void sd_echoed(sd_engine_t *e, uint32_t a);
/* sound_way.c */
void sd_said(sd_engine_t *e, const double *state);
void sd_ways(sd_engine_t *e, uint32_t end, double t, double on, const double *ear);
/* sound_rows.c */
void   sd_smooth(const float *restrict into, const double *ends, float *restrict out, size_t n);
double sd_rowed(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double seconds);
void   sd_radiated(sd_engine_t *e, uint32_t way, double rate, bool first);
/* sound_blade.c */
void sd_blades(sd_engine_t *e, uint32_t hub, uint32_t way);
/* sound_noise.c */
void sd_coloured(sd_engine_t *e, const double *body);
void sd_hissed(sd_engine_t *e);
void sd_behind(sd_engine_t *e);
void sd_lagged(const sd_engine_t *e, const float *restrict ring, const float *restrict env, float *restrict out);
/* sound_tone.c */
void sd_toned(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double whole);

#endif
