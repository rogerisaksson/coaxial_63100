/** wbc_move.h - the robot's moves in C (wbc_scoot.c, wbc_sensed.c): machine.moves' programs whose phases its
    senses tell,
    numpy's arithmetic operation for operation (wbc_np.h). Portable C11, the host's alone. */
#ifndef WBC_MOVE_H
#define WBC_MOVE_H

#include <stdint.h>

/** The robot's moves' anatomy (wbc_anatomy.c, machine.moves.anatomy): how a part goes - held where it is, to its goal at
    its rate (deg/s), to its goal at its rate but no straighter than it is, a hip to where it holds the trunk's pitch at its
    goal, an ankle to where it holds the capture point its goal (m) ahead of the soles' middle, at its rate. */
enum
{
  WBC_ANATOMY_HELD,
  WBC_ANATOMY_RATE,
  WBC_ANATOMY_LEAST,
  WBC_ANATOMY_TRUNK,
  WBC_ANATOMY_POISE
};

/** A joint's goal (deg) as `how` it goes: held, where its command `x` is; WBC_ANATOMY_LEAST's no straighter than that, the
    larger. */
double wbc_anatomy_aimed(double how, double goal, double x);

/** A joint's command (deg) a pass `dt` s on from `x`: to its goal (`how` it goes, WBC_ANATOMY_*) at its `rate`. */
double wbc_anatomy_driven(double how, double goal, double rate, double x, double dt);

/** A joint's command (deg) a pass `dt` s on, one that goes to its `goal` as WBC_ANATOMY_RATE and _LEAST do with its speed
    `v` (deg/s) carried: up to its `rate` in `ramp` s, down again by that ramp and the last of the way over `arrive` s, so it
    never passes its goal; held, it comes to a stop. */
double wbc_anatomy_eased(double how, double goal, double rate, double x, double *v, double ramp, double arrive,
                         double dt);

/** `x` (deg), the robot's hips holding its trunk's `pitch` at `trunk` (deg): moved `gain` deg/s a deg of
    its error, within [`lo`, `hi`]. */
double wbc_anatomy_held(double x, double gain, double pitch, double trunk, double dt, double lo, double hi);

/** The floor scoot's phases, the parts it moves (hips, knees, shoulders, elbows, the legs' rolls and yaws, the ankles
    and the shoulders' rolls a side each, the trunk's roll, twist and pitch), their joints and its heels' steps. */
#define WBC_SCOOT_PHASES 9
#define WBC_SCOOT_PARTS  12
#define WBC_SCOOT_MOVED  21
#define WBC_SCOOT_STEPS  2

/** How a scoot part reaches its goal (`machine.moves.scoot`: HELD..UNSEAT). */
#define WBC_SCOOT_HOW_HELD    0
#define WBC_SCOOT_HOW_RATE    1
#define WBC_SCOOT_HOW_END     2
#define WBC_SCOOT_HOW_START   3
#define WBC_SCOOT_HOW_SETTING 4
#define WBC_SCOOT_HOW_EVEN    5
#define WBC_SCOOT_HOW_UNSEAT  6

/** When a scoot phase ends (`machine.moves.scoot`: REACHED..LEANED). */
#define WBC_SCOOT_END_REACHED 0
#define WBC_SCOOT_END_BRACED  1
#define WBC_SCOOT_END_SET     2
#define WBC_SCOOT_END_STROKED 3
#define WBC_SCOOT_END_ASKING  4
#define WBC_SCOOT_END_OFF     5
#define WBC_SCOOT_END_LEANED  6
#define WBC_SCOOT_ENDS        7

/** The floor scoot's state's slots: the phase, the step, each side's way this cycle, the heading aimed at,
    whether aimed. */
enum
{
  WBC_SCOOT_PHASE,
  WBC_SCOOT_STEP,
  WBC_SCOOT_WAY,
  WBC_SCOOT_AIM = WBC_SCOOT_WAY + 2,
  WBC_SCOOT_AIMED,
  WBC_SCOOT_SLOTS
};

/** machine.moves.scoot's tables, filled once from it: the joints it moves (figure.JOINTS), each one's part (hips 0,
    knees 1), side (0 left and the trunk, 1 right) and pair (its other side's, the trunk's its own); each step's side;
    when each phase is over (0 its goals reached, 1 braced, 2 its heel touching, 3 stroked, 4 asked, 5 vaulted, 6
    leant); the phases the robot sits, sets a heel, reaches, pushes and holds in; each step's joints (1 its heel's); each
    part's how (0 held, 1 its goal at its rate, 2 the stroke's end at the way's rate, 3 the stroke's start, 4 its goal
    while its foot touches none, 5 its pair's mean, a hip holding the trunk as well, 6 its goal while the trunk is short
    of its vault), goal (deg) and rate (deg/s) a phase, the next phase asked and idle, whether a step's heel alone moves,
    whether the twist's ways are taken as it ends and whether the hips hold the trunk; the knees' fold and stretch and
    the hips' lift (deg), the robot's trunk's lean (deg), its hold's gain (deg/s a deg), range and band (deg), a stroke's
    rate (deg/s), the shares a foot bears and touches at, a twist asks past, a goal is reached within, a side's share of
    a turn, a heading's error a whole share (deg), the aim's lead turning (deg), the inner side's least share back. */
typedef struct
{
  int    joint[WBC_SCOOT_MOVED];
  int    part[WBC_SCOOT_MOVED];
  int    sided[WBC_SCOOT_MOVED];
  int    partner[WBC_SCOOT_MOVED];
  int    order[WBC_SCOOT_STEPS];
  int    over[WBC_SCOOT_PHASES];
  int    sitting;
  int    setting_down;
  int    reaching;
  int    pushing;
  int    holding;
  double steps[WBC_SCOOT_STEPS][WBC_SCOOT_MOVED];
  double how[WBC_SCOOT_PHASES][WBC_SCOOT_PARTS];
  double goal[WBC_SCOOT_PHASES][WBC_SCOOT_PARTS];
  double rate[WBC_SCOOT_PHASES][WBC_SCOOT_PARTS];
  double asked[WBC_SCOOT_PHASES];
  double idle[WBC_SCOOT_PHASES];
  double masked[WBC_SCOOT_PHASES];
  double cycles[WBC_SCOOT_PHASES];
  double trunked[WBC_SCOOT_PHASES];
  double fold;
  double stretch;
  double folded;
  double trunk;
  double gain;
  double hip_lo;
  double hip_hi;
  double leant;
  double stroke_rate;
  double bear;
  double skim;
  double ask;
  double tol;
  double turn;
  double stroke_turn;
  double lead;
  double half;
} wbc_scoot_t;

/** The move's `state` as it begins: bracing, the first step next, no way and no aim yet. */
void wbc_scoot_laid(double *state);

/** A pass of the move `dt` s on: `cmd` (deg, the robot's joints) laid over from `state`, its trunk's pitch (deg),
    its fists' and feet's shares of its weight, its twist back and turning (shares of its keys') and its heading
    (deg, left +) sensed; 0.0, never over. */
double wbc_scoot_step(const wbc_scoot_t *s, double *state, double *cmd, double dt, double pitch, double hands,
                      double left, double right, double back, double turn, double heading);

/** The robot's moves whose phases end by what it senses (machine.moves.sensed: a table each of the suite's
    lisp - its way into a bed over its end to its middle, up onto a seat too high for the robot's feet):
    its phases at most, the parts it moves (shoulders, elbows, hips, knees, ankles and their rolls, the legs' rolls
    and yaws and the shoulders' rolls, the near side's then the far side's, then the spine, waist, neck, spine's roll
    and head) and their joints. */
#define WBC_SENSED_PHASES 18
#define WBC_SENSED_PARTS  23
#define WBC_SENSED_MOVED  23
/** The bytes that end a move's tables on a double's boundary. */
#define WBC_SENSED_SPARE  6

/** A sensed move's state's slots: the phase, the strokes, the robot's side of the furniture's middle (0 till
 * its first pass), how short of it the robot's last counted stroke left it (0 till one has), the near side (0 its left,
 * 1 its right), whether its phase has gripped, then each joint's speed (deg/s). */
enum
{
  WBC_SENSED_PHASE,
  WBC_SENSED_COUNT,
  WBC_SENSED_WAY,
  WBC_SENSED_WAS,
  WBC_SENSED_SIDE,
  WBC_SENSED_HAD,
  WBC_SENSED_SPEED,
  WBC_SENSED_SLOTS = WBC_SENSED_SPEED + WBC_SENSED_MOVED
};

/** What a sensed move is given a pass (machine.moves.sensed's SENSED): the robot's soles' share of its weight, its pelvis
 * from the furniture's middle along its length and that half length (m), its trunk's pitch (deg), its speed (m/s), how far
 * its centre of mass and capture point stand over its soles' back edge (m, machine.law.waits.over), its hands' share, its
 * pelvis aside of the furniture's middle (m, to its left +), how far it has to the furniture's end ahead of its feet (m),
 * how far its capture point stands ahead of its soles' middle (m, machine.law.waits.poised), and how far up its chest and
 * its left side face and its head is (deg, machine.law.waits.lies). */
enum
{
  WBC_SENSED_SOLES,
  WBC_SENSED_ALONG,
  WBC_SENSED_HALF,
  WBC_SENSED_PITCH,
  WBC_SENSED_PELVIS_SPEED,
  WBC_SENSED_OVER,
  WBC_SENSED_HANDS,
  WBC_SENSED_ASIDE,
  WBC_SENSED_AHEAD,
  WBC_SENSED_POISE,
  WBC_SENSED_CHEST,
  WBC_SENSED_LEFT,
  WBC_SENSED_UP,
  WBC_SENSED_FREER,
  WBC_SENSED_FOREFEET,
  WBC_SENSED_BALLS,
  WBC_SENSED_HEELS,
  WBC_SENSED_SENSES
};

/** Where a sensed move's robot is, as its phases ask (machine.moves.phases' WHERE): what it is given, how short of where it
 * goes it is (m), then each part's angle (deg). */
#define WBC_SENSED_SHORT  WBC_SENSED_SENSES
#define WBC_SENSED_PARTED (WBC_SENSED_SENSES + 1)
#define WBC_SENSED_WHERE  (WBC_SENSED_PARTED + WBC_SENSED_PARTS)
/** The spans a phase asks at most, WHILE of them kept for as long as it goes on. */
#define WBC_SENSED_WHILE 2
#define WBC_SENSED_SPANS 6

/** A move's tables, filled once from machine.moves.phases's, its phases first, small enough to lie in the loop's
    first-level cache: how near its goals each phase is over (deg); how far ahead of each joint its command has its drive give
    all its torque (deg); its numbers, phases.NUMBERS in order, one no phase of its table reads 0; each part's goal (deg), its
    rate (deg/s) and how it goes (WBC_ANATOMY_HELD, _RATE, _LEAST, _TRUNK, _POISE); what each phase asks, a place of the
    robot's (WBC_SENSED_WHERE, -1 none), from the least to the most it takes; the joints it moves (figure.JOINTS), each one's
    part, its left side near then its right, and the sign its goal takes with each; which a grip holds back and how each turns
    as the hips shift the pelvis to the robot's right; how each phase ends (0 its goals reached, 1 the robot's feet planted or
    that, 2 its pelvis pulled in or that and it still, 3 that and it lying, 4 that and it still, 5 at the middle or that, 6
    over its soles or that, 7 on its hands or leant back, 8 tipped or that and it still, 9 borne by its soles or that, 10
    balanced over them or that, 11 on its side or that, 12 level or that); whether it counts a stroke, whether its sides swap
    after it, whether it grips, whether it shifts, whether its joints yield and whether it begins at once; the last phase. */
typedef struct
{
  double within[WBC_SENSED_PHASES];
  double reach[WBC_SENSED_MOVED];
  double plant;
  double pull_in;
  double still;
  double lain;
  double strokes;
  double tol;
  double hands;
  double leant;
  double tipped;
  double bear;
  double grip_lo;
  double grip_hi;
  double brief;
  double home;
  double ramp;
  double arrive;
  double outward;
  double trunk_gain;
  double hip_lo;
  double hip_hi;
  double yield_from;
  double poise_gain;
  double ankle_lo;
  double ankle_hi;
  double poised;
  double sided;
  double topmost;
  double flat;
  double fore;
  double ball;
  double heel;
  float  goal[WBC_SENSED_PHASES][WBC_SENSED_PARTS];
  float  rate[WBC_SENSED_PHASES][WBC_SENSED_PARTS];
  float  least[WBC_SENSED_PHASES][WBC_SENSED_SPANS];
  float  most[WBC_SENSED_PHASES][WBC_SENSED_SPANS];
  int8_t how[WBC_SENSED_PHASES][WBC_SENSED_PARTS];
  int8_t asks[WBC_SENSED_PHASES][WBC_SENSED_SPANS];
  int8_t joint[WBC_SENSED_MOVED];
  int8_t part[2][WBC_SENSED_MOVED];
  int8_t sign[2][WBC_SENSED_MOVED];
  int8_t gripping[WBC_SENSED_MOVED];
  int8_t sideways[WBC_SENSED_MOVED];
  int8_t over[WBC_SENSED_PHASES];
  int8_t counts[WBC_SENSED_PHASES];
  int8_t swaps[WBC_SENSED_PHASES];
  int8_t grips[WBC_SENSED_PHASES];
  int8_t shifts[WBC_SENSED_PHASES];
  int8_t yields[WBC_SENSED_PHASES];
  int8_t sudden[WBC_SENSED_PHASES];
  int8_t done;
  int8_t spare[WBC_SENSED_SPARE];
} wbc_sensed_t;

/** A move's `state` as it begins: its first phase, no stroke, no side yet, its left near, every joint at rest. */
void wbc_sensed_laid(double *state);

/** A pass of the move of tables `b` `dt` s on: `cmd` (deg, the robot's joints) laid over from `state` and what it senses
    (WBC_SENSED_SOLES ..); 1.0 once at its last phase. */
double wbc_sensed_step(const wbc_sensed_t *b, double *state, double *cmd, const double *q_deg, double dt,
                       const double *senses);

#endif
