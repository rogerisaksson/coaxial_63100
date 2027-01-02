/** sound_places.h - where in a craft's state, a hub as it is laid, the air, the ground, the room. */
#ifndef SOUND_PLACES_H
#define SOUND_PLACES_H

/* A block's samples, a stretch's. */
#define SD_BLOCK     960U
#define SD_STRETCH   240U
#define SD_STRETCHES 4U
#define SD_ENDS      7U
/* What a blade's way and load give goes smoothly, a tenth of the samples' rate at the most. So many half samples of it are kept: a slope's two either way and the taps' three. */
#define SD_HALF  120U
#define SD_SLOPE 4U
#define SD_TAPS  5U
/* ... of which the first so many are the block before's. */
#define SD_CARRIED 3U
/* The ways a sound comes, straight and off the floor; a craft's most hubs, blades, strips, tones and airframe's noises; its noise lanes and what strikes something. */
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
/* A lane's colour, its numbers: its pole over its hump and its pole under it, each of that one's Hz, one over the Q of its resonance about it, how much of that is in it. */
#define SD_COLOUR 4U
#define SD_C_OVER  0U
#define SD_C_UNDER 1U
#define SD_C_DAMP  2U
#define SD_C_PEAK  3U
/* What a lane is laid by: its poles' shares, its resonance's turn and gain, how much is heard, its gusts' pole; what it keeps: its poles, its resonance's and its gusts' two. */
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
#define SD_HUMPS 53U
/* The states kept, a noise lane's ring - 0.68 s of it, 236 m - and an ear's, samples: powers of two. */
#define SD_KEPT 256U
#define SD_RING 65536U
#define SD_EAR  128U

/* A state's places: its time, place, speed, turn (a row an axis), way through the air in its own axes; then its hubs (SD_OF_HUB), its airframe's noises, its limbs (SD_OF_LIMB). */
#define SD_AT      1U
#define SD_VEL     4U
#define SD_TURN    7U
#define SD_THROUGH 16U
#define SD_HUB     19U
#define SD_OF_HUB  17U
#define SD_FRAME   (SD_HUB + (SD_HUBS * SD_OF_HUB))
#define SD_LIMB    (SD_FRAME + (2U * SD_BODY))
#define SD_OF_LIMB 2U
#define SD_ABOUT   (SD_LIMB + (SD_LIMBS * SD_OF_LIMB))
#define SD_B_FIELD  0U
#define SD_B_LEAVES 1U
#define SD_B_RUSTLE 2U
#define SD_B_WIND   3U
#define SD_B_HOWLS  5U
#define SD_B_GRAINS 6U
#define SD_B_GRIT   7U
#define SD_B_DEEP   8U
#define SD_B_WHIPS  9U
#define SD_B_SCRUBS 10U
#define SD_B_SCRUBBED 11U
#define SD_B_FALLS  12U
#define SD_B_DRUMS  13U
#define SD_B_SLIDES 14U
#define SD_B_SKIN   15U
#define SD_B_LOOSE  16U
#define SD_STATE   (SD_ABOUT + 17U)
/* A blade's tip over the radius its edgewise air is told at. */
#define SD_TIPS 1.4285714285714286
/* A hub's of a state; what the vortex of the blade before adds there, a share; how far its blades are stalled, a share; then its tones, Pa at 1 m. */
#define SD_H_OMEGA  0U
#define SD_H_THRUST 1U
#define SD_H_TORQUE 2U
#define SD_H_HISS   3U
#define SD_H_HUMP   4U
#define SD_H_GUST   5U
#define SD_H_GUSTS  6U
#define SD_H_GAP    7U
#define SD_H_PULL   8U
#define SD_H_SLAP   9U
#define SD_H_STALL  10U
#define SD_H_TONES  11U

/* A drive's turns (sound_worn.c): so many kinds of it in a machine; so many places round; each one's sounds; its frame's beats; what shakes that. */
#ifndef SD_TRAINS
#define SD_TRAINS 1U
#endif
#define SD_WORN     16384U
#define SD_WEARS    4U
#define SD_Y_TEETH  0U
#define SD_Y_RUNS   1U
#define SD_Y_PULLS  2U
#define SD_Y_COGS   3U
#define SD_RINGING  8U
#define SD_X_GEAR   0U
#define SD_X_MOTOR  1U
#define SD_X_RUSH   2U
#define SD_X_ALL    3U

/* A hub as laid: its blades, its beat's rad (none: it turns), its place and three axes, the way of what its blades pass (cos, sin), its edgewise air's radius, its turn as it begins, rad; its strips. */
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
#define SD_L_BEHIND 45U
#define SD_L_AFTER  46U
#define SD_L_UNEVEN 47U
#define SD_L_FORK   48U
#define SD_L_SWAYS  49U
#define SD_L_GIVES  50U
#define SD_L_MEETS  51U
#define SD_L_TWISTS 52U
#define SD_L_YIELDS 53U
#define SD_L_LAGS   54U
#define SD_L_TEARS  55U
#define SD_L_SNAPS  56U
#define SD_L_CLICKS 57U
#define SD_L_SHAKES 58U
#define SD_L_SCREW  59U
#define SD_L_HANGS  60U
#define SD_L_STRAND 61U
#define SD_L_RINGS  73U
#define SD_L_LED    77U /* the rate its drive's vector leads a beat up to, rad/s; none: 0 */
#define SD_LAID     78U
/* A strand at a hub, a lead or a belt's slack run: its swing as it stands, Hz; what of its pull a newton metre takes, a share; how fast it is thrown about, m/s2 a newton. */
#define SD_N_HZ     0U
#define SD_N_SLACKS 1U
#define SD_N_THROWN 2U
#define SD_N_HELD   3U
#define SD_N_TURNED 4U
#define SD_N_ROOM   5U
#define SD_N_RUNS   7U
#define SD_N_DAMPS  8U
#define SD_N_LOUD   9U
#define SD_N_TEETH  10U
#define SD_N_SKIPS  11U
/* A hub's tones: its motor's at once, twice, three and six times its first's order, then its gear's at once and twice. */
#define SD_MOTOR 4U

/* A craft's gear as it is told (sound_rolled.c): its wheels, each one's turns a metre, softness, a metre, how odd its stones and how loud; the road, and how round they are; its body's beats,
 * each one's Hz, one over its Q and how loud. */
#define SD_WHEELS   3U
#define SD_OF_WHEEL 4U
#define SD_W_APART  0U
#define SD_W_STREWN 1U
#define SD_W_GRAIN  2U
#define SD_W_FINER  3U
#define SD_W_HUGS   4U
#define SD_W_OUT    5U
#define SD_W_TWICE  6U
#define SD_OF_ROAD  7U
#define SD_BODIED   6U
#define SD_GEAR     (((SD_WHEELS * SD_OF_WHEEL) + SD_OF_ROAD) + (3U * SD_BODIED))

/* The air and the head: the speed of sound, m/s, the density, kg/m3, the rate, the floor's share and its pole, Hz, the air's pole at 1 m, Hz, the head's radius, m, the level's numbers. */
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
#define SD_A_BURSTS 11U
#define SD_A_STRAYS 12U
#define SD_AIR      13U

/* What a limb strikes: the boards' first beat, Hz, one over its Q, a newton's loudness on them a metre off, Pa; a sole's hiss by the newtons a second to the power 1.5, Pa. */
#define SD_G_BOARD  0U
#define SD_G_RINGS  1U
#define SD_G_LOUD   2U
#define SD_G_TREAD  3U
#define SD_G_SOLES  4U
#define SD_GROUND   (SD_G_SOLES + (2U * SD_LIMBS))
#define SD_BEATS    4U
/* The room: how loud it is over how loud a metre off, a share, its time to fall 60 dB, s, over how many Hz half that, its size, m3; its lines, a power of two. */
#define SD_O_LOUD  0U
#define SD_O_LASTS 1U
#define SD_O_DULL  2U
#define SD_O_LARGE 3U
#define SD_ROOM    4U
#define SD_LINES   64U
#define SD_LINE    (16U * SD_STRETCH)

/* The fields: each one's boxes (middle x, height, middle z, half width, shut or not, half depth), its hall the last, what is paved, its trees. */
#define SD_FIELDS 2U
#define SD_BOXES  4U
#define SD_OF_BOX 6U
#define SD_HALVES 3U
#define SD_CLOSED 4U
#define SD_TREES  17U
#define SD_OF_TREE 4U
#define SD_HALL   SD_BOXES
#define SD_PAVED  (SD_BOXES + 1U)
#define SD_PAVES  2U
#define SD_STANDS (SD_PAVED + SD_PAVES)
#define SD_FIELD_WIND 4U
#define SD_FIELD_BELLY  (SD_FIELD_WIND + 4U)
#define SD_FIELD_LEAVES (SD_FIELD_BELLY + 2U)
#define SD_FIELD_OWN    (SD_FIELD_LEAVES + (2U * SD_COLOUR))
#define SD_FIELD_LAID ((SD_STANDS * SD_OF_BOX) + (SD_TREES * SD_OF_TREE))
#define SD_ECHOES (2U * SD_BOXES)
#define SD_LEAVES 2U
#define SD_BLOWS  (SD_ECHOES + SD_TREES)
#define SD_ABOUTS (SD_BLOWS + 2U)
#define SD_LEFT   256U
#define SD_BLEW   512U
#define SD_BLEW_ENDS 16U

/* A hub along a way as a stretch's end is told it (SD_TOLD doubles). */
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
#define SD_T_SLAP   16U
#define SD_T_STALL  17U
#define SD_T_TONES  18U
#define SD_T_RATE   24U
#define SD_T_GOING  25U
#define SD_TOLD     26U
/* ... and at every other sample of a stretch (SD_ROWS rows): the turn's cosine, one over the distance, the turn's sine, the edgewise air over the turn's rate. */
#define SD_R_COS  SD_T_TURN
#define SD_R_NEAR SD_T_FAR
#define SD_R_SIN  18U
#define SD_ROWS   19U

/* The airframe along a way at an end: m to the ear, its noises' Pa at 1 m, each ear's lag behind the head's middle, samples, and treble by the head's shadow. */
#define SD_F_FAR   0U
#define SD_F_NOISE 1U
#define SD_F_LAG   5U
#define SD_F_SHADE 7U
#define SD_F_AT    9U
#define SD_FRAMED  12U

/* An ear's middle in what comes to it, samples back: more than a head's lag either way. */
#define SD_LATE 64.0
/* A way is sought from where the last one told goes on to, this often; from nothing as often as it takes. */
#define SD_STEPS  2U
#define SD_AFRESH 7U
/* The poles of an ear's weight (the A curve's). */
#define SD_POLES 6U
/* The scales a noise's bursts are swung at, an octave apart; the eddies round a disc its blades cut, by how many go round it. */
#define SD_SCALES 8U
#define SD_EDDIES 12U
/* A blade's swings: two bends off the disc, one in it, its twist. */
#define SD_FORKS 4U
/* The most samples a sound takes from a craft's belly to the ground and back that is told of, a power of two. */
#define SD_TRAP 2048U
/* A blade's own beats a grain knocks at; the hubs that have a strand, two beats each; all of them; the skin's that the ground knocks at. */
#define SD_GRAINED 4U
#define SD_STRUNG  2U
#define SD_SHELLS  (2U * SD_STRUNG)
#define SD_SKINS   4U
#define SD_SKINNED (SD_GRAINED + SD_SHELLS)
#define SD_KNOCKS  (SD_SKINNED + SD_SKINS)

#endif
