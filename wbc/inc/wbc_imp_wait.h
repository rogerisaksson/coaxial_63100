/** wbc_imp_wait.h - table wait predicates (wbc_wait.c) and tuck/cervical bracing (wbc_brace.c).
    Portable C11, included by wbc_imp.h. */
#ifndef WBC_IMP_WAIT_H
#define WBC_IMP_WAIT_H

#include "wbc_blas.h"

struct wbc_imp_s;
typedef struct wbc_imp_s wbc_imp_t;

/** The most rows of the robot's table the waits take. */
#define WBC_WAIT_ROWS 512

/** machine.law.waits' reading of the robot's table (machine.law.latent): a row's width, time,
    targets, gain, amplitudes, phases, contact, latch and rise; its state's targets, gain, phases,
    rhythm angle and blend rates, the angle a woken rhythm starts at; the waits' constants and numpy's BLAS. */
typedef struct
{
  int        table;
  int        at;
  int        vals_z;
  int        said_z;
  int        vals_gain;
  int        said_gain;
  int        st_to_z;
  int        contact;
  int        vals_amp;
  int        said_phase;
  int        vals_phase;
  int        st_now_gain;
  int        st_now_phase;
  int        st_theta;
  int        latch;
  int        st_now_z;
  int        st_from_z;
  int        st_v0_z;
  int        st_v1_z;
  int        rise;
  int        zmp;
  int        st_theta0;
  double     edge_s;
  double     tiny;
  double     phi_w;
  double     halt_gain;
  double     held_turns;
  double     prop_linger_s;
  double     rise_axial_cap;
  double     wake_amp_gain;
  double     wake_gain_hi;
  double     wake_gain_band;
  double     palm_left;
  double     palm_right;
  wbc_blas_t blas;
} wbc_wait_t;

/** Rows that halt the robot's rhythm wait while its capture point steps it or a
    swing is under way (machine.law.waits.held_rows): `tab` (n rows) its times shifted in place;
    `got` the shift, the first row shifted, the robot's hold's seconds. Rows that raise the robot's
    wait while something bears it off its soles and its capture point is off them (risen_rows):
    `got` the shift, the first, until when a prop counts. Rows that lower the robot's wait while
    nothing bears it, soles or prop (landed_rows): `got` the shift, the first. */
void wbc_wait_held(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *a, const double *out,
                   double t, double dt, double held_s, double got[3]);
void wbc_wait_risen(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                    const double *a, const double *st, double t, double dt, double prop_until, double got[3]);
void wbc_wait_landed(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *st,
                     double t, double dt, double got[3]);
/** Rows that raise the robot out of a dip wait while its centre of mass still sinks (machine.law.waits.sunk_rows):
    `got` the shift, the first. */
void wbc_wait_sunk(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                   double t, double dt, double got[3]);

/** Rows a contact releases (machine.law.waits.borne_rows) wait while a seat or a bed bears less of the
    robot than its support counts it from, the robot's soles' share's till its soles' loads
    bear it of the robot's weight (`fr`) and its centre of mass and capture point stand over them
    (machine.law.waits.over): `got` the shift, the first. */
void wbc_wait_borne(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                    double t, double dt, double got[3]);

/** The robot's table's waits of a law pass in their order (machine.law.waits.backs): held, risen, landed, sunk and
    borne, each one's shift and first row in `got` (five pairs), its hold's seconds and until when a prop counts
    carried in `state` (2); then its latch (wbc_wait_latched). */
void wbc_wait_backs(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *a, const double *out,
                    const double *y, const double *fr, double *st, double t, double dt, double state[2],
                    double got[10]);

/** The robot's text's rows after `t` wait a pass, `dt`, while a move of its own plays
    (machine.law.waits.played_rows): `got` the shift, the time after which rows wait. */
void wbc_wait_played(const wbc_wait_t *w, double *tab, int n, double t, double dt, double got[3]);

/** A row due this pass that latches the robot (machine.law.waits.latched_rows) sets its latent
    `st`'s targets now, from and to where it is read (wbc_imp_reading, the ask's stance in `a`),
    its rates 0. */
void wbc_wait_latched(const wbc_imp_t *k, const wbc_wait_t *w, const double *tab, int n, const double *y,
                      const double *fr, const double *a, double *st, double t, double dt);

/** The rows due this pass that ask a rhythm - their gain times their amplitude - wake the robot's own
    where its gain has died down (machine.law.waits.woken_rows): its angle let go, its phases those
    the rows say, in the robot's latent `st`. */
void wbc_wait_woken(const wbc_imp_t *k, const wbc_wait_t *w, const double *tab, int n, double *st, double t, double dt);

/** machine.law.motion.scaled's and braced's reading of the robot's body: its dofs and driven, the
    cervical and shoulder joints among the driven (cv) and their dofs (acv), the tuck's rows (3,
    driven), the robot's drives' clamps, its legs' joints and their free stiffness, the posture
    gains, numpy's BLAS, a scratch (wbc_brace.c). */
typedef struct
{
  int           n;
  int           nd;
  int           ncv;
  int           nleg;
  const int    *act;
  const int    *acv;
  const int    *cv;
  const int    *leg_joints;
  const int    *leg_len;
  const double *brace;
  const double *clamp;
  const double *free_kp;
  double       *work;
  double        kd0;
  double        kd1;
  double        standing_kp;
  double        tuck_kp_x;
  double        tuck_kd_x;
  double        tuck_qdd;
  double        cv_kp_x;
  double        cv_hop_kp_x;
  double        cv_kd_x;
  double        cv_hop_kd_x;
  double        cv_qdd;
  double        neck_drift;
  wbc_blas_t    blas;
} wbc_brace_t;

/** The solve's M: `M` copied into `Ms`, the four dofs' rows and columns against the base scaled
    by 1 - w_up (machine.law.motion.scaled). */
void wbc_brace_scaled(const wbc_brace_t *b, const double *M, const double *w_up, double *Ms);

/** The solve's `qacc`, `tau` and `over` blended in place with the tuck's by the robot's surety's
    `sw` and `bw`, the cervical blend by `w_up`; its drives' inertia `jeff` and its legs' stiffness
    `leg_kp` by their `stance` out (machine.law.motion.braced). */
void wbc_brace_blend(const wbc_brace_t *b, const double *M, const double *Ms, const double *q, const double *v,
                     const double *h, const double *posture, double *qacc, double *tau, unsigned char *over,
                     double sw, double bw, double d_ax, double d_lat, double w_hop, const double *w_up,
                     const double *stance, double *jeff, double *leg_kp);

#endif
