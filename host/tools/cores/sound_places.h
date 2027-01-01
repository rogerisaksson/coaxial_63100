/** sound_places.h - where in a craft's state, a hub as it is laid, the air, the ground, the room, the field and what is told of them each number stands. */
#ifndef SOUND_PLACES_H
#define SOUND_PLACES_H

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
   (SD_OF_LIMB): how much of what it bears is borne by boards, a share, and where along their bay between two joists, a share; then what is
   about it: which of its engine's fields it flies over, its trees' leaves' Pa a metre off a tree and their Hz, the wind at a man's height, m/s, x
   and z, and how fast that and an ear's own way flutter there, Hz, told as it is heard; the grains its wash throws into its blades a second, and
   a large one's knock, Pa a metre off; how deep in the ground its heads' lowest tips are, m; how many heads' broken blades whip about; how many tops a second
   what of it slides on the ground meets, a large one's knock, Pa a metre off, how loud a part of it fell on that, how loud a beating wing's end of it does each
   beat, how fast what slides goes, m/s, and how high that sounds, over a skid; how loud what is broken and loose in it knocks it, Pa a metre off, once a state. */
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
/* A hub's of a state: rad/s, N, N m, its hiss Pa at 1 m, that one's hump Hz, its gusts' share of its load and their Hz, how far
   under its blades is what they pass once a turn, m, and what that adds to a blade's load, a share; what the vortex of the blade before
   adds there, a share; how far its blades are stalled, a share; then its tones, Pa at 1 m. */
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

/* A hub as it is laid: its blades, its beat's rad (none: it turns), its place in the craft and its three axes there, the way of what
   its blades pass (cos, sin), the radius its edgewise air is told at, its turn as it begins, rad; its strips' radii, thrust's
   shares, torque's and volumes; its motor's first tone's order of its own turn and its gear's; its hiss's colour; of a beat, how
   much slower than its mean it goes through a stroke's middle, a share, its gear's load as the wings' mass is swung, over the
   mean, and the share of the lift that comes as they turn over and how long that lasts, of a stroke's speed; how much its gear's
   tones grow and fade a turn; what a blade passes half a turn on: how far under it, m, and
   how much of the first's pull that has; how much more of the load one blade has than the next, a share; a blade's first bend, still, and its
   first swing in the disc's plane, Hz - none, it is stiff -, how the air damps a bend, half an eighth of its Lock number, and how much of its load
   that swing's speed is; how often it twists to and fro, Hz, and by how much of its load that does, a share; how much later than its root a film's
   tip turns over, rad, how much of what that meets there tears, a share, and what the film gives the air as it snaps over, of its load; what is loose
   at it: a blade's click in its grip as its load turns over, a servo's tremble as it steers, a small screw's first bounce in its shell, Pa a metre off; what
   it bears as the craft hangs, N; its strand (SD_N_); what that and the screw strike rings at, twice Hz and one over its Q. */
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
#define SD_LAID     77U
/* A strand at a hub, a lead or a belt's slack run: how often it swings as it stands, Hz, none: there is none; what of its pull a newton metre of the hub takes, a
   share; how fast what it hangs in is thrown about, m/s2 a newton of the hub's pull, less what that always has and what the first hub's torque takes, a newton
   metre; the room it has to either side, m; how far its wheel runs out of true, m; how its swing is damped, over a whole turn's; how loud it strikes, Pa a metre
   off for a metre a second; the teeth that go by a turn where it strikes one that runs the other way; a tooth's crack as it skips its wheel, Pa a metre off. */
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

/* The air and the head: the speed of sound, m/s, the air's density, kg/m3, the samples a second, the floor's share given
   back and its pole's Hz, what the air takes (the pole's Hz at 1 m), the head's radius, m, the level's own numbers; how much a noise's
   bursts have an octave, its pressure's logarithm, and how much the air on a way strays it, m for a root of its metres: none, still. */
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

/* The fields a craft flies over: what stands on each - boxes, each its middle x, its height, its middle z, half as wide along x, whether it is shut to
   what goes through - a hall is heard through its windows -, half as deep along z, the last a hall that is flown into; what is paved, each its middle x and z, its way's cosine and sine, half as long and half as
   wide; trees, each its crown's middle and how loud its leaves are over a tree's -; two walls a box can give a sound back, those on its ear's
   side; the lanes its leaves have of the noise. What comes of it to an ear, a row each: the walls', the trees', the weather's wind's, that ear's own
   way's: how late at either ear, samples, how loud there. The ends kept of when what is heard had left; how many times the wind in the crowns is
   kept, every so many ends: 20 s of it. What is laid before them: a wall's share given back and its
   pole's Hz, what is paved's; the wind at an ear, Pa at a metre a second, by its speed to a power, its Hz a metre a second, and how much less
   one that rides along is let have of its own way's, a logarithm; its craft's belly, half as wide all round and how far under its middle, m; the leaves' colour, and that wind's. */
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

/* A hub along a way as a stretch's end is told it (SD_TOLD doubles): its turn as the sound left, rad, and how far off it was, m;
   then what goes smoothly through the ends: the way to the ear in its own axes, its own speed that way over the sound's, a
   blade's load along its axis - a wing's in its plane -, N, and torque, N m, the air through its plane, m/s; then what goes
   straight from one to the next: how fast it turned, rad/s, what keeps the load's mean under that air, its gusts' share, its hiss,
   Pa at 1 m, the gap of what its blades pass, m2, and that one's pull and the vortex's, how far they are stalled, and its tones, Pa at 1 m; last how fast that turn is heard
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
#define SD_T_SLAP   16U
#define SD_T_STALL  17U
#define SD_T_TONES  18U
#define SD_T_RATE   24U
#define SD_T_GOING  25U
#define SD_TOLD     26U
/* ... and at every other sample of a stretch (SD_ROWS rows): in place of the turn and the distance the turn's cosine and one over the
   distance, the turn's sine after what is told, the edgewise air over the turn's rate. */
#define SD_R_COS  SD_T_TURN
#define SD_R_NEAR SD_T_FAR
#define SD_R_SIN  18U
#define SD_ROWS   19U

/* The airframe along a way at an end: m to the ear, its noises' Pa at 1 m, each ear's lag behind the head's middle,
   samples, and treble by the head's shadow; where its middle was as that sound left, m. */
#define SD_F_FAR   0U
#define SD_F_NOISE 1U
#define SD_F_LAG   5U
#define SD_F_SHADE 7U
#define SD_F_AT    9U
#define SD_FRAMED  12U

/* An ear's middle in what comes to it, samples back: more than a head's lag either way. */
#define SD_LATE 32.0
/* A way is sought from where the last one told goes on to, this often: the craft at a tenth of the sound's speed at the most, a step
   takes nine tenths of what is left, and there is a ten millionth of a second; from nothing as often as it takes. */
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
#define SD_TRAP 1024U
/* A blade's own beats a grain knocks at; the hubs that have a strand, the first ones, and what those strike, two beats each; all of them; what of
   its skin a top of the ground knocks at as it slides on the ground, after those. */
#define SD_GRAINED 4U
#define SD_STRUNG  2U
#define SD_SHELLS  (2U * SD_STRUNG)
#define SD_SKINS   4U
#define SD_SKINNED (SD_GRAINED + SD_SHELLS)
#define SD_KNOCKS  (SD_SKINNED + SD_SKINS)

#endif
