/** sound_score.h - what of a flight is played when. */
#ifndef SOUND_SCORE_H
#define SOUND_SCORE_H

#include "sound.h"

/* The scenes kept, the states of each, the fewest one is heard of; the frames kept, and those a page's pace is read over. */
#define SD_SCENES 2U
#define SD_STATES 128U
#define SD_FEWEST 3U
#define SD_FRAMES 12U
#define SD_RUN    64U
/* A frame's doubles: when it is seen, the flight's time, the scene, the ear's place, its right hand's way. */
#define SD_SHOWN 9U
#define SD_S_SEEN  0U
#define SD_S_T     1U
#define SD_S_SCENE 2U
#define SD_S_PLACE 3U
#define SD_S_RIGHT 6U

/* A craft's state as its flight tells it (SD_RAW doubles): how it moves, the air's unrest, m/s rms, each hub's rad/s, N, N m, A and W, the air past its airframe's noises, m/s. */
#define SD_D_ROUGH  19U
#define SD_D_HUB    20U
#define SD_OF_DRIVE 5U
#define SD_D_OMEGA  0U
#define SD_D_THRUST 1U
#define SD_D_TORQUE 2U
#define SD_D_AMPS   3U
#define SD_D_WATT   4U
#define SD_D_RUBS   (SD_D_HUB + (SD_HUBS * SD_OF_DRIVE))
#define SD_D_LIMB   (SD_D_RUBS + SD_BODY)
#define SD_D_ABOUT  (SD_D_LIMB + (SD_LIMBS * SD_OF_LIMB))
#define SD_D_FIELD  0U
#define SD_D_WIND   1U
#define SD_D_CROWNS 3U
#define SD_D_WHIPS  4U
#define SD_D_SCRUB  5U
#define SD_D_SLIDES 6U
#define SD_D_BEARS  7U
#define SD_D_FELL   8U
#define SD_D_SKIN   9U
#define SD_D_LOOSE  10U
#define SD_RAW      (SD_D_ABOUT + 11U)
/* What its limbs bear, told apart: so many a second, so many kept. */
#define SD_PASS_HZ 1000.0
#define SD_PASSES  4096U

/* A hub's law (SD_LAW doubles): its tips' m a radian, its mean lift coefficient, its wash's square by its thrust, its disc's radius, m, its wash's lag, its hiss a blade. */
#define SD_W_REACH  0U
#define SD_W_LIFT   1U
#define SD_W_WASH   2U
#define SD_W_RADIUS 3U
#define SD_W_LATE   4U
#define SD_W_HISS   5U
#define SD_W_HUMP   6U
#define SD_W_STALLS 7U
#define SD_W_CHORD  8U
#define SD_W_BLADES 9U
#define SD_W_GAP    10U
#define SD_W_PULL   11U
#define SD_W_MOTOR  12U
#define SD_W_DRIVEN 13U
#define SD_W_PAIRS  14U
#define SD_W_TURNS  15U
#define SD_W_GEAR   16U
#define SD_W_HEAVY  17U
#define SD_W_DENSE  18U
#define SD_W_FILM   19U
#define SD_W_CREASE 20U
#define SD_W_FLAPS  21U
#define SD_W_COGS   22U
#define SD_W_COG_HZ 23U
#define SD_W_HOPS   24U
#define SD_W_HOPS_KG 25U
#define SD_W_RUNS   26U
#define SD_LAW      27U

/* The laws' own numbers (SD_LAWS doubles; coaxial.audio.acoustics has their sources): the lift coefficients taken, a pitch's jerk, a lift's slope, how a stall comes. */
#define SD_G_LEAST       0U
#define SD_G_MOST        1U
#define SD_G_SURGE       2U
#define SD_G_SURGES      3U
#define SD_G_SLOPE       4U
#define SD_G_STALL_SPAN  5U
#define SD_G_STALL       6U
#define SD_G_STALL_HUMP  7U
#define SD_G_WASH_TURN   8U
#define SD_G_APART       9U
#define SD_G_WASH_LEAST  10U
#define SD_G_PULLED      11U
#define SD_G_CORE        12U
#define SD_G_OWN         13U
#define SD_G_SUNK        14U
#define SD_G_UNREST      15U
#define SD_G_UNREST_LIFT 16U
#define SD_G_UNREST_M_S  17U
#define SD_G_SLOW        18U
#define SD_G_RATE        19U
#define SD_G_GOES        20U
#define SD_G_GONE        21U
#define SD_G_GEAR        22U
#define SD_G_SECOND      23U
#define SD_G_TIMES       24U
#define SD_G_SHARES      28U
#define SD_G_ROUND       32U
#define SD_G_LEAF        33U
#define SD_G_LEAF_BY     34U
#define SD_G_LEAF_HZ     35U
#define SD_G_JET         36U
#define SD_G_JET_UP      37U
#define SD_G_HOPS        38U
#define SD_G_GRAINS      39U
#define SD_G_RISES       40U
#define SD_G_GRIT        41U
#define SD_G_TURF        42U
#define SD_G_WING        43U
#define SD_G_PARTS       44U
#define SD_G_FLUTTER     45U
#define SD_G_TRIPS       46U
#define SD_G_TRIPPED     47U
#define SD_G_TOPS        48U
#define SD_G_SCRUB       49U
#define SD_G_FALLS       50U
#define SD_G_BEARS       51U
#define SD_G_SOFT        52U
#define SD_G_COASTS      53U
#define SD_LAWS          54U
/* An airframe's noise; a wing's which of the craft's axes its chord lies along, 1 or 2; the wind a hollow sings loudest in, m/s. */
#define SD_OF_SHED 6U

/* Where on its radius a blade's speed is told, a share; the least wash and wind anything is told of, m/s; under this one a thrust holds none. */
#define SD_OUT     0.7
#define SD_CALM    0.1
#define SD_NO_WASH 1e-6
/* How much later than its picture the craft is heard, s, and more by a share of how long a frame stands (sound_shown.c). */
#define SD_BEHIND_S 0.03

/** What the page shows when, off its frames. */
typedef struct
{
  double   frames[SD_FRAMES][SD_SHOWN];
  uint32_t shown; /* how many are kept */
  double   run[SD_RUN][2]; /* when each of those a pace is read over was seen, and the flight's time */
  uint32_t runs;
  double   scene;
  double   pace;
  double   behind;
  double   apart;
  bool     stands;
} sd_shown_t;

/** What the page shows at a moment. */
typedef struct
{
  double scene;
  double t;
  double rate;
  double place[3];
  double right[3];
  double speed[3];
} sd_view_t;

/** A place on its way after where it is told to be, at a speed of its own that never leaps. */
typedef struct
{
  double place[3];
  double speed[3];
} sd_led_t;

/** A craft's sound, block after block: `told` how it stands. */
typedef struct
{
  double        told[3];
  sd_engine_t  *engine;
  double        laws[SD_LAWS];
  double        law[SD_HUBS][SD_LAW];
  double        shed[SD_BODY][SD_OF_SHED];
  double        wash[SD_HUBS];
  double        washed; /* the flight's time of that */
  sd_shown_t    shown;
  double        scene[SD_SCENES]; /* the scenes kept. */
  uint32_t      said[SD_SCENES];
  uint32_t      begun[SD_SCENES];
  uint32_t      scenes; /* so many begun so far */
  double        rows[SD_SCENES][SD_STATES][SD_STATE]; /* ... and its states, the newest last */
  float         bears[SD_SCENES][SD_PASSES][SD_LIMBS]; /* what its limbs bear at each pass, N, and the first pass told and the last */
  double        passed[SD_SCENES][2];
  double        borne; /* the flight's time that is heard to, and that what befell it is told to */
  double        befell;
  double        rate;
  double        base;
  double        now;
  sd_led_t      craft;
  sd_led_t      ear;
  double        right[3];
} sd_score_t;

/* What `told` tells, and how the score stands: nothing heard, or the craft. */
#define SD_TELLS_STAGE 0U
#define SD_TELLS_T     1U
#define SD_TELLS_SCENE 2U
#define SD_SILENT 0.0
#define SD_HEARS  1.0

/* sound_law.c */
void sd_voiced(sd_score_t *s, const double *raw, double *row);
/* sound_shown.c */
void sd_showed(sd_shown_t *s, const double *frame);
bool sd_seen(const sd_shown_t *s, double wall, double now, sd_view_t *view);
/* sound_score.c */
size_t sd_score_bytes(void);
void   sd_score_begin(sd_score_t *s, sd_engine_t *engine, const double *laws, const double *law, const double *shed);
void   sd_score_state(sd_score_t *s, double scene, const double *raw);
void   sd_score_bears(sd_score_t *s, double scene, double last, uint32_t passes, const double *bears);
void   sd_score_frame(sd_score_t *s, const double *frame);
double sd_score_block(sd_score_t *s, double wall, double on, double ahead, float *out);

#endif
