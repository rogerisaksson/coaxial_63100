/** world_drive.h - A stand-in board's drive: the board's law and loop on the motor it models. */
#ifndef WORLD_DRIVE_H
#define WORLD_DRIVE_H

#include "ctrl_loop.h"
#include "drive.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The stand-in (coaxial.simulated.drive) runs the law the board runs (drive.c) on the motor the
   board models (drive_model.c), its loop (ctrl_loop.c) ticked in the same sample: one array of
   slots, a run of periods a call, the host's Python its edge - the record, the setpoints, the
   stage, the reads. */

/** The stand-ins a process holds (WORLD_STANDS). */
#define WORLD_DRIVES 64

/** The read's row, in order (`DRIVE_ROW`, tools.cores.stand): the law's periods, the periods
    it tripped in, whether its injection has two whole cycles, whether the bridge switched last
    period, that period's three duties, the phases' amps at its sample, the shaft rad. */
#define WORLD_DRIVE_ROW 11

/** The loop's row (`LOOP_ROW`): ctrl_loop_state_t's fields in their order. */
#define WORLD_DRIVE_LOOP_ROW 16

/** The window's row (`WINDOW_ROW`): each phase's mean square, A^2, and the link's mean amps
    over the periods the bridge switched since it was last taken, and how many those were. */
#define WORLD_DRIVE_WINDOW_ROW 5

/** What a pass is told of a drive's shaft and its bus (`world_drives_t`'s shafts): the slope of its drag, N m s, what
    else turns against it, N m, and the bus, V. */
#define WORLD_DRIVE_SHAFT 3

/** A cache line, bytes: a slot begins one and ends one, as slots beside each other step on threads of their own. */
#define WORLD_DRIVE_LINE 64

typedef struct
{
  _Alignas(WORLD_DRIVE_LINE) drive_t law; /**< the board's: modes, loop, observers; its model the motor */
  ctrl_loop_t loop;         /**< device 12: a feedback ticked before the law's step */
  double shaft;             /**< rad mechanical, unwrapped */
  float theta_was;          /**< the rotor's electrical angle the period before */
  float duty[DRIVE_PHASES]; /**< the last period's compares, 0..1 */
  bool driven;              /**< and whether the bridge switched on them */
  uint32_t trips;
  double squares[DRIVE_PHASES]; /**< the phases' squares summed a switched period, A^2 */
  double linked;            /**< and the link's amps, each duty its phase's share */
  uint32_t counted;         /**< over this many periods since the window was taken */
  float speed_ask;          /**< last speed asked in flight */
  bool unsampled;           /**< no triple is latched: the loop, ticked by them, stands */
} world_drive_t;

/** Slot `i` fresh at a period of `ts` s: the law at its defaults, the rotor at rest. */
void world_drive_init(int i, float ts);

/** Slot `i`'s law, for the harness's named access (drive/test/harness.c); NULL where none. */
drive_t *world_drive_law(int i);

/** Slot `i`'s loop, for ctrl_loop's own calls; NULL where none. */
ctrl_loop_t *world_drive_loop(int i);

/** The rotor back at theta0, at rest, its shaft where it stood (drive_model_init). */
void world_drive_rest(int i);

/** The board's samples on, as a slot begins, or off: its loop ticks on them alone (board_ctrl.c). */
void world_drive_samples(int i, bool on);

/** `periods` of the law on its motor - sampled, stepped, advanced on the step before's duties
    (drive_step_virtual). On the converters' source the stage is the board's: MOE as `moe`
    tells the law, and with it down or its drivers not `supplied` the rotor coasts on an open
    bridge. How many of them tripped. */
uint32_t world_drive_run(int i, uint32_t periods, bool moe, bool supplied);

/** Slot `i`'s row into `out` (WORLD_DRIVE_ROW); how many. */
int world_drive_read(int i, double *out);

/** Slot `i`'s window into `out` (WORLD_DRIVE_WINDOW_ROW), taken: counted anew from here, as
    the board's sync is by its heat (Board_SyncMeanSquare). How many. */
int world_drive_window(int i, double *out);

/** Slot `i`'s loop as it stands into `out` (WORLD_DRIVE_LOOP_ROW); how many. */
int world_drive_loop_read(int i, double *out);

/** A flight pass's words of a drive, in order (`PASS_ROW`, tools.cores.stand): the model's rad/s electrical, the law's estimate
    of that, the model's id and iq, A, the law's fault; and its shaft, rad mechanical: where it stands, on through its turns, as
    the board's A1335 reads that, within one, and as the law's observer counts it, on through them. */
#define WORLD_DRIVE_TOLD 8

/** One flight pass of slot `i` for `periods`: updates speed setpoint if `speed >= 0.0f`,
    runs the law and loop, and writes WORLD_DRIVE_TOLD words into `out`. */
uint32_t world_drive_pass(int i, uint32_t periods, bool moe, bool supplied, float speed, double *out);

/** What a parallel pass is told of its slots and answers in, a row of each a slot: a host lays
    it once for its rotors. */
typedef struct
{
  const int     *slots;
  const uint8_t *moe;         /**< the stage driven */
  const uint8_t *supplied;    /**< its gate drivers fed */
  const float   *speeds;      /**< the speed setpoint, < 0 as it stands */
  double        *out;         /**< world_drive_pass's WORLD_DRIVE_TOLD, or NULL */
  uint32_t      *tripped;     /**< how many periods tripped, or NULL */
  const float   *shafts;      /**< WORLD_DRIVE_SHAFT of each, its motor's from this pass on, or NULL: as they stand */
} world_drives_t;
_Static_assert(sizeof(world_drives_t) == (7U * sizeof(void *)), "world_drives_t is seven pointers: stand.py mirrors it");

/** Parallel flight pass across `count` disjoint drive slots (`drives->slots[0..count-1]`):
    slot 0 runs on the caller's thread while sibling slots run on persistent worker
    threads off the caller's physical core. */
void world_drives_pass(const world_drives_t *drives, int count, uint32_t periods);

#ifdef __cplusplus
}
#endif

#endif /* WORLD_DRIVE_H */
