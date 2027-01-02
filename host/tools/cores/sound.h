/** sound.h - a craft heard: its engine's memory and its entries, as tools.cores.sound calls them. */
#ifndef SOUND_H
#define SOUND_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sound_last.h"
#include "sound_places.h"

/* A uniform word's share of all there are. */
#define SD_A_WORD 2.3283064e-10f

/** What the strips of every hub sum along a way, at every other sample. */
typedef struct
{
  float load[SD_SLOPE + SD_HALF];
  float near[SD_SLOPE + SD_HALF];
  float volume[SD_SLOPE + SD_HALF];
} sd_sums_t;

/** A blade as its strips share it. */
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

/** A strip on its way to being heard, a short step a row. */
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

/** A blade element. */
typedef struct
{
  float r;
  float rc;
  float thrust;
  float torque;
  float volume;
  float behind2;
  float after;
} sd_strip_t;

/** What hears: each ear's and way's lanes side by side. */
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
  sl_last_t ends;
  double level;         /* the weighed pressure's mean square the ear is used to, Pa2, and what that is just now */
  double now;
  double opens[2];      /* what comes out of a pascal by that, at a stretch's two ends; what of that is let out now, and by a block's end, shares */
  double gain;
  double fade;
} sd_ear_t;


/** ... as they are laid for a stretch (sound_fork.c). */
typedef struct
{
  float turn[SD_FORKS];
  float damp[SD_FORKS];
  float part[SD_FORKS];
  float takes[SD_FORKS]; /* how much of what strikes the blade it has */
  float loads[SD_FORKS];
} sd_fork_t;

/** What in the air is never even (sound_unrest.c). */
typedef struct
{
  float    keeps[SD_SCALES];
  float    takes[SD_SCALES];
  float    swings[SD_SCALES][SD_LANES];
  float    burst[2][SD_LANES];
  float    sized[SD_EDDIES];
  float    stands;
  float    stands_on;
  float    own;
  float    again;
  float    eddy[2][SD_HUBS][2U * SD_EDDIES];
  float    buffets[SD_HALF];
  float    wafts[SD_WAYS][SD_SCALES][2];
  float    past; /* how much of what is new on a way it is bent by, a stretch, and how it and its treble come after that, two poles each */
  float    eased[SD_WAYS][4];
  float    strays[SD_ENDS][SD_WAYS];
  float    straying[SD_ENDS][SD_WAYS]; /* how fast, a second */
  float    treble[SD_ENDS][SD_WAYS];
  uint32_t dice;
} sd_unrest_t;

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
  uint32_t lasts; /* how long it is heard after what is in it, stretches, and how much of that is left */
  uint32_t rings;
  bool     there;
} sd_room_t;

/** Where a craft is at a time between two of its states. */
typedef struct
{
  uint32_t row;
  uint32_t next;
  double   s;
  double   step;
  double   at[3];
  double   vel[3];
  double   turn[9];
} sd_pose_t;

/** What a grain knocks at in a blade. */
typedef struct
{
  float turn[SD_KNOCKS];
  float damp[SD_KNOCKS];
  float part[SD_KNOCKS];
  float held1[SD_KNOCKS];
  float held2[SD_KNOCKS];
} sd_knock_t;

/** What is loose on a craft (sound_loose.c): how loose all of it is this time. */
typedef struct
{
  float    luck;
  float    hard[1U + SD_STRUNG];
  float    apart[1U + SD_STRUNG];
  float    till[1U + SD_STRUNG];
  float    swings[1U + SD_STRUNG];
  float    meets[1U + SD_STRUNG];
  float    taut[1U + SD_STRUNG];
  uint32_t side[1U + SD_STRUNG];
  float    blows[SD_STRETCH][SD_KNOCKS];
} sd_loose_t;

/** A kind of drive's turns (sound_worn.c). */
typedef struct
{
  float  laid[SD_WORN + 1U][SD_WEARS];
  float  rough[SD_WEARS]; /* how much of each rushes, whatever it turns by: a share */
  double turns[2];        /* its hub's till its own two sounds come round, and its motor's */
  double own;             /* how fast its hub goes as its rush is heard as it is told, rad/s */
  double strays;          /* how far what is thrown a stretch has its turns stray, and a pole's share of it */
  double comes;
} sd_train_t;

/** ... a machine's, and the frame they shake. */
typedef struct
{
  sd_train_t trains[SD_TRAINS];
  uint32_t   of[SD_HUBS];                            /* which a hub turns by: SD_TRAINS, none */
  bool       there;
  float      heard[SD_WEARS][SD_STRETCH];            /* a hub's stretch of it */
  float      driven[SD_X_ALL][SD_WAYS][SD_STRETCH];  /* what shakes their frame, Pa: the gears', the motors', what rushes */
  double     held[SD_HUBS][2];                       /* how far each hub's turns stray, two poles, and that at this stretch's two ends, a turn of it */
  double     strayed[SD_HUBS][2];
  double     brisk[SD_WAYS];                         /* how fast the fastest goes of its own speed, and one over how far that is */
  float      near[SD_WAYS];
  float      over;                                   /* what rushes is heard over, a pole's share a sample, and under, Hz; what its poles keep */
  double     under;
  float      eased[SD_WAYS][3];
  float      bell[3];                                /* the motors' bells' beat, as the frame's are, and what that keeps */
  float      belled[SD_WAYS][2];
  float      turn[SD_RINGING];                       /* a beat of the frame's: its turn a sample, its half's tangent, one over its whole, how loud */
  float      part[SD_RINGING];
  float      loud[SD_RINGING];
  float      held1[SD_WAYS][SD_RINGING];
  float      held2[SD_WAYS][SD_RINGING];
  float      plain;                                  /* what is heard beside them, a share */
  float      holds[SD_RINGING];                      /* how far each swings before what lies on it there chatters, Pa a metre off ... */
  float      lets[SD_RINGING];                       /* ... by how well that is held just now, a share, and where that goes */
  float      goes[SD_RINGING];
  uint32_t   seed;
  float      chats;                                  /* how loud that is, a share of how far it is past that */
} sd_worn_t;

/** A craft's landing gear (sound_rolled.c): a wheel a lane, what it goes over, the body it strikes. */
typedef struct
{
  float    turns[SD_WHEELS]; /* how often it goes round a metre, and its softness' poles, as often a metre */
  float    soft[SD_WHEELS];
  float    oddly[SD_WHEELS]; /* how much higher one stone is under it than the next, a share, and how loud it rolls */
  float    rolls[SD_WHEELS];
  double   turned[SD_WHEELS]; /* how far round it has gone, turns, how far it goes a stretch, and how loud it is by now, Pa */
  float    spins[SD_WHEELS];
  float    loud[SD_WHEELS];
  float    stone[SD_WHEELS]; /* how far it has to its next stone, m, and the bump of the last, two poles */
  float    bump[2][SD_WHEELS];
  float    fine[SD_WHEELS]; /* what is finer beside that, one pole; a landing's blow */
  float    blow[3];
  float    road[SD_OF_ROAD];
  double   rings[SD_BODIED][2]; /* a beat of its craft's body: its Hz, one over its Q, how loud */
  float    bodied[SD_BODIED];
  uint32_t dice;
} sd_gear_t;

/** The field a craft flies over (sound_field.c): as it is laid, `which` one. */
typedef struct
{
  double   boxes[SD_FIELDS][SD_STANDS][SD_OF_BOX];
  double   trees[SD_FIELDS][SD_TREES][SD_OF_TREE];
  double   gives;
  double   paved[2];      /* what is paved gives back, a share, and over how many Hz less */
  double   wind[4];       /* what the wind is at an ear, as it is laid */
  double   belly[2];
  float    dull;
  float    low[2];
  double   hard[SD_ENDS]; /* how far what comes off the floor met what is paved, a share */
  double   shut[SD_ENDS]; /* ... and how far a house stands in the way */
  float    breath[2][2];  /* the weather's wind at either ear and that one's own way's, their second pole */
  double   breeze[2];     /* the wind at a man's height as he has it, x and z */
  double   rode[3];       /* ... and how fast he goes himself, as that comes over him */
  double   blew[SD_BLEW]; /* how loud the wind had a tree, the last 20 s of it; ends told so far */
  uint32_t ends;
  double   tones[SD_LEAVES];     /* how fast the needles of each of their lanes shed, Hz */
  double   comes;                /* how long since a cut, s, and how loud each tree was at either ear before that */
  float    before[SD_TREES][2];
  float    rows[SD_ENDS][SD_ABOUTS][4];
  float    open[SD_ENDS][2]; /* how far in its hall the craft is and the ear, a share */
  double   lags[SD_ECHOES];  /* s on each way off a wall, and how many ends after the straight one it comes */
  double   backs[SD_ECHOES];
  double   left[SD_LEFT];
  uint32_t lane; /* its first of the noise's */
  uint32_t which;
  bool     there;
  /* the grains in the blades: a blade's own beats they knock at, how they swing and stand; how many a second so far, their dice, how long yet */
  sd_knock_t knock;
  float      grains;
  double     drags[SD_HUBS]; /* how hard each hub's blades lie on the ground, of the most a blade does, and which of them do */
  uint32_t   lies[SD_HUBS];
  double     breaks;  /* how much of a wreck breaks now, a share, how much there is left to break, and how many heads whipped a stretch ago */
  double     unbroken;
  double     heads;
  uint32_t   fell_in; /* the state a part's fall was last heard of, and each hub's beat then */
  double     beats[SD_HUBS];
  float      hiss[3]; /* how loud what slides on the ground is by now, its knocks a sample, its skin's pitch */
  uint32_t   rubs; /* how many stretches yet a slide is on its way */
  float      swell[3]; /* where in a swell of that it is, turns, how fast it goes through that, a stretch, how deep that is */
  float      thud[3]; /* ... a blow of theirs: how loud that is yet, as it comes up, Pa, and the pole of its low part */
  sd_loose_t loose;
  uint32_t   dice;
  uint32_t   rattles;
  /* what stands between its belly and hard ground: that so far, by samples, and the two poles it goes round by */
  float    stood[SD_TRAP];
  float    round[2];
  bool     stands;
} sd_field_t;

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
  float    hiss[SD_WAYS][SD_LANES]; /* a blade's hiss's envelope a half sample before a stretch, and how far off it was, m */
  float    hiss_far[SD_WAYS][SD_LANES];
  /* a hub's stretch along a way */
  float       into[SD_STRETCH]; /* how far into a stretch each sample is */
  float       half[SD_HALF];    /* ... and every other one */
  float       turn[SD_STRETCH];
  float       far[SD_STRETCH];
  int32_t     back[SD_STRETCH]; /* where in the ring a noise heard at each sample left, and how far between two there */
  float       part[SD_STRETCH];
  float       swung[2][SD_STRETCH]; /* what of a hub's motor's tones and of its gear's is heard at each sample, a share */
  float       slows[2]; /* how much slower a beat goes in its middle at a stretch's two ends, a share */
  float       env[SD_STRETCH];
  float       rows[SD_ROWS][SD_HALF];
  float       blade_c[SD_HALF];
  float       blade_s[SD_HALF];
  float       hissed[SD_HALF];
  sd_blade_t  blade;
  sd_strips_t strip;
  sd_sums_t   sums[SD_WAYS];
  float       smooth[SD_WAYS][SD_TAPS + SD_HALF]; /* the strips' pressure, every other sample */
  float       displaced[SD_WAYS][2]; /* the two poles of what the blades displace */
  float       pressed[SD_WAYS][SD_BLOCK];         /* the pressure at the head's middle, Pa, before the air's and the floor's loss */
  float       borne[SD_BLOCK][SD_LIMBS];          /* what each limb bears at each sample, N */
  float       struck[SD_RING];                    /* what they strike is heard as a metre off, Pa: a ring as the noise's */
  bool        strikes[SD_WAYS];                   /* the ways that comes by */
  float       rubbed[SD_RING];                    /* ... and what slides on the ground: from there it comes one way alone */
  float       dry[SD_RING];                       /* ... and all that comes straight, by when it is heard */
  float       around[SD_STRETCH][2];              /* what comes to both ears by neither way */
  float       beside[SD_BLOCK][2];                /* ... and what else plays there over the block, Pa, where it `plays` */
  bool        plays;
  sd_unrest_t unrest;
  float       forks[SD_WAYS][SD_LANES][2][SD_FORKS]; /* each blade's swings, as they go and as they stand */
  float       struck_by[SD_HALF];                    /* what strikes a blade, a share of its load, and what that gives */
  float       gives[SD_HALF];
  sd_ground_t ground;
  sd_room_t   room;
  sd_field_t  field;
  sd_gear_t   gear;
  sd_ear_t    ear;
  sd_worn_t   worn;
} sd_engine_t;

/* sound_ear.c */
void   sd_eared(sd_engine_t *e);
void   sd_settled(sd_engine_t *e);
double sd_headphones(sd_engine_t *e, uint32_t a, double fade, float *out);

/* sound.c */
size_t sd_bytes(void);
void   sd_begin(sd_engine_t *e, uint32_t hubs, const double *laid, const double *body, const double *air, uint32_t seed);
void   sd_cut(sd_engine_t *e);
double sd_block(sd_engine_t *e, double t0, double t1, const double *ears, double fade, float *out);
void   sd_pressed(const sd_engine_t *e, float *out);
void   sd_beside(sd_engine_t *e, const float *heard);
/* sound_struck.c */
void sd_grounded(sd_engine_t *e, const double *ground);
void sd_rested(sd_engine_t *e);
void sd_struck(sd_engine_t *e);
/* sound_room.c */
void sd_roomed(sd_engine_t *e, const double *room);
void sd_emptied_room(sd_engine_t *e);
void sd_clicked(sd_engine_t *e, uint32_t stretches, float *out);
void sd_echoed(sd_engine_t *e, uint32_t a);
/* sound_field.c */
void sd_fielded(sd_engine_t *e, const double *field);
void sd_field_told(sd_engine_t *e, uint32_t end, double t, const double *ear);
void sd_field_heard(sd_engine_t *e, uint32_t a);
double sd_own_way(const sd_engine_t *e, uint32_t end);
/* sound_grit.c */
void   sd_gritted(sd_engine_t *e, uint32_t a);
void   sd_trapped(sd_engine_t *e, uint32_t a);
double sd_hard(const sd_field_t *f, uint32_t which, double x, double z);
void   sd_floored(const sd_engine_t *e, uint32_t end, uint32_t w, double *gives, double *hz);
/* sound_loose.c */
void sd_loosened(sd_field_t *f);
void sd_rattled(const sd_engine_t *e, double *many, double *loud);
bool sd_shook(sd_engine_t *e);
void sd_jolted(sd_engine_t *e, float falls);
bool sd_scrubbed(sd_engine_t *e, uint32_t a);
void sd_skinned(sd_engine_t *e);
void sd_dragged(sd_engine_t *e, uint32_t a);
/* sound_rolled.c */
void sd_wheeled(sd_engine_t *e, const double *gear);
bool sd_rolled(sd_engine_t *e, uint32_t down, float on, float loud, float falls);
/* sound_unrest.c */
void sd_unrested(sd_engine_t *e, uint32_t seed);
void sd_stirred(sd_engine_t *e);
void sd_buffeted(sd_engine_t *e, uint32_t hub, uint32_t lane);
void sd_wafted(sd_engine_t *e, uint32_t end, uint32_t w);
/* sound_fork.c */
void sd_rung_on(sd_engine_t *e, uint32_t hub, uint32_t way, uint32_t lane, const float *restrict struck, float *restrict out);
/* sound_way.c */
void   sd_said(sd_engine_t *e, const double *state);
void   sd_ways(sd_engine_t *e, uint32_t end, double t, double on, const double *ear);
double sd_left(const sd_engine_t *e, double t, const double *ear, const double *spot, double *lag, sd_pose_t *p, double *n);
void   sd_headed(const sd_engine_t *e, const double *n, const double *right, double *out);
/* sound_rows.c */
void   sd_smooth(const float *restrict into, const double *ends, float *restrict out, size_t n);
double sd_rowed(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double seconds);
void   sd_radiated(sd_engine_t *e, uint32_t a, uint32_t way, double rate, bool first);
/* sound_blade.c */
void sd_blades(sd_engine_t *e, uint32_t hub, uint32_t way);
/* sound_noise.c */
void sd_coloured(sd_engine_t *e, const double *body);
void sd_lane(sd_engine_t *e, uint32_t k, const double *of, uint32_t hump, uint32_t gusts);
void sd_hissed(sd_engine_t *e);
void sd_behind(sd_engine_t *e, const float *restrict far);
void sd_lagged(const sd_engine_t *e, const float *restrict ring, const float *restrict env, float *restrict out);
/* sound_worn.c */
void sd_wears(sd_engine_t *e, uint32_t kind, const double *turns, const double *lines, const double *knocks, const uint32_t *many, const double *rush);
void sd_framed(sd_engine_t *e, const uint32_t *of, const double *frame);
void sd_rushes(sd_engine_t *e, uint32_t way, uint32_t hub, double omega, float from, float to);
void sd_strayed(sd_engine_t *e);
void sd_worn(sd_engine_t *e, uint32_t hub, double omega, double whole);
void sd_resounds(sd_engine_t *e, uint32_t way);
/* sound_tone.c */
void sd_toned(sd_engine_t *e, uint32_t a, uint32_t way, uint32_t hub, double whole);

#endif
