/** sound_score.h - what of a flight is played when: its layouts, its memory and its entries, as tools.cores.sound calls them. */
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

/* A craft's state as its flight tells it (SD_RAW doubles): how it moves as its engine's state has it, the air's unrest, m/s rms, then each
   hub's rad/s, N, N m, its drive's A, and what its gear carries, W; how fast what makes each of its airframe's noises goes besides the
   wind, m/s; each limb's as its engine's state has it; then what is about it: which of its engine's fields, the wind at a man's height, x and
   z, and in the trees' crowns, m/s. */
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

/* A hub's law (SD_LAW doubles): its tips' m a radian; its mean lift coefficient by its thrust over their speed squared, and its wash's
   square by its thrust; its disc's radius, m; whether its wash is told late; its hiss a blade by their speed cubed and a root of its
   lift, its hump by its blades' speed; the lift it stalls from; a blade's chord, m, and how many; the gap of what they pass, m, and
   that one's pull by a root of its lift; its motor's tone by that one's speed, how its current's flux stands to its magnets', its pole
   pairs, its turns a turn of the hub; its gear's tone at a kilowatt; the cloth it is worn under, none on a craft: what its weight and
   what its threads leave of a tone (`sd_let_out`); of a wing of film, none else, what its creases hiss a blade, Pa a metre off for a root of a watt
   it works, where that is loudest, Hz, and how often it flutters, Hz a metre a second. */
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
#define SD_LAW      26U

/* The laws' own numbers (SD_LAWS doubles; coaxial.audio.acoustics has their sources): the lift coefficients taken, the least and the most; the
   most a jerk of pitch brings, a coefficient and a ratio; a lift's slope; how a stall comes, its loudness's exponent, its hump; a wash's own
   time by its radius, states of another flight's, s, the least change told, m/s; the least lift a pull is told at; a vortex's core, chords;
   the unrest of its own wash, as it stands and sunk into; the most of an unrest, the lift and the speed it is told at the least; the speed
   under which all goes with its turning, rad/s; the samples a second, between what shares of which a tone is let go; the gear's power's,
   its second harmonic; the motor's tones' multiples of its electrical turn and their shares; what of a wash the ground gives back to a rotor that
   stands on it, a share; a tree's needles, Pa a metre off at a metre a second, by the wind to a power, their Hz there; how fast a wash goes along the
   ground over what it was in its disc, and over how many of that one's radii it is half; what it has to go at for grains to hop, m/s, how many come
   into the blades a second by its speed's cube over that, how high over the ground its disc stands with a third of them, radii; a large one's
   knock, Pa a metre off by the blades' speed; how many of them grass has, a share; a wing's lift's slope and the lift the flow leaves it at;
   by how much of its load a slack film's swings as it flutters; the speed by its chord, m2/s, under which a blade that bears nothing has a smooth flow
   and hisses less, and the lift that takes that down, one over e; how far apart the ground's
   sharp tops lie, m, the knock of one on what slides there, Pa a metre off by the root of the J it takes, a part's fall, by its m/s, and what one top
   bears, N. */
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
#define SD_LAWS          52U
/* An airframe's noise: its Pa at 1 m by the wind to a power, its hump by it to another; a wing's which of the craft's axes its chord lies along, 1 or 2; the
   wind a hollow sings loudest in, m/s: none, any. */
#define SD_OF_SHED 6U

/* Where on its radius a blade's speed is told, a share; the least wash and wind anything is told of, m/s; under this one a thrust holds
   none. */
#define SD_OUT     0.7
#define SD_CALM    0.1
#define SD_NO_WASH 1e-6
/* How much later than its picture the craft is heard, s, and more by a share of how long a frame stands (sound_shown.c). */
#define SD_BEHIND_S 0.03

/** What the page shows when, off its frames: how fast the flight's time goes there, whether it stands, how long after its picture a craft
    is to be heard, how long a frame stands. */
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

/** What the page shows at a moment: its scene, the flight's time and how fast that goes, the eye's place, its right hand's way, its speed. */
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

/** A craft's sound, block after block: `told` how it stands - nothing heard, or the craft -, where in its flight the craft is, of which
    scene. */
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
  double        scene[SD_SCENES]; /* the scenes kept: each its name, how many states of it were said, when it was begun among them ... */
  uint32_t      said[SD_SCENES];
  uint32_t      begun[SD_SCENES];
  uint32_t      scenes; /* so many begun so far */
  double        rows[SD_SCENES][SD_STATES][SD_STATE]; /* ... and its states, the newest last */
  float         bears[SD_SCENES][SD_PASSES][SD_LIMBS]; /* what its limbs bear at each pass, N, and the first pass told and the last */
  double        passed[SD_SCENES][2];
  double        borne; /* the flight's time that is heard to */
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
