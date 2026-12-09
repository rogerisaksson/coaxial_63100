/** wbc_imp.h - the robot's modes' springs on its body in C (wbc_imp.c, wbc_stride.c, wbc_poise.c): machine.law.impedance's
    ask, with machine.law.modal's reading, machine.law.poise, machine.law.stride and flight.standing under it,
    numpy's arithmetic operation for operation (wbc_np.h). Portable C11, the host's alone. */
#ifndef WBC_IMP_H
#define WBC_IMP_H

#include "wbc_blas.h"

/** The most modes the robot has. */
#define WBC_IMP_N 16

/** What the ask is laid on, filled once from the modules that define it: the robot's modes'
    indices, the offsets of latent.step's out, modal's y, fr and a, and their constants. */
typedef struct
{
  int           n;            /**< the robot's modes, and each's index */
  int           axial, lateral, drive, pitch, sagittal, lift, width, list, turn, arms, rock, reach, elbows;
  int           o_ref, o_rate, o_acc, o_ks, o_ds, o_psi, o_sway, o_turns, o_held, o_yawed, o_bend, o_ducked, o_manifolded, o_asked, o_held_to;
  int           y_com, y_vcom, y_sole, y_vsole, y_load, y_quat, y_spin, y_moment, y_lowest, y_hip, y_tilt;
  int           y_tilt_rate, y_arm, y_prop, y_prop_lo, y_prop_hi, y_grip, y_vhead, y_hspin, y_elbow, y_palms;
  int           f_rot, f_w0, f_floor, f_weight, f_knee, f_pitch0, f_dt, f_reach0, f_hips_by, f_arm0, f_unit;
  int           f_z0, f_mass, f_ground, f_floor_at, f_map_at, f_map_way, f_map_along, f_map_rise, f_map_n, f_elbow0, f_planted;
  int           f_rest_at, f_rest_on, f_omega;
  int           a_stance, a_com_acc, a_sole_acc, a_want, a_fold, a_fold_rate, a_turned, a_bend, a_kdot;
  int           a_going, a_rolled, a_headed, a_tipped, a_swung, a_folds, a_settle, a_edge, a_heeled;
  int           a_strides, a_prefold, a_swings, a_raise, a_need, a_lead, a_outside, a_borne, a_bend_rate, a_cell;
  int           a_ducking, a_rests, a_propped, a_propped_below, a_propped_since, a_propped_box, a_reached, a_elbowed, a_let_go;
  int           a_split, a_begun, a_dip, a_meet, a_aim, a_strode;
  int           free_by[3];   /**< the modes holding a sole that does not stand, an axis each */
  const double *hands;        /**< each mode's hand on a limb's place (n, 2, 3) */
  /* machine.law.impedance */
  double        on[2], going_s, ahead, yaw_k, throw_m_s2, prop_on, prop_engage, prop_release, prop_dwell_s;
  double        prop_blank_s, low_m, low_leg, falls[3], upward[3];
  double        between[3];
  /* machine.law.modal, machine.stack.wbc */
  double        g, axial_m, pitch_rad, clear_m, list_rad, turn_rad, arm_rad, leg_m, pelvis[2];
  double        momentum_k, posture_kd[2], turn_kd[2], contact_k;
  /* machine.law.poise, machine.flight, machine.body.figure */
  double        big, tiny, half_m, margin_m, capture_s, extent[2], lift_eps, gate_m, early, along_on[2];
  double        touch_n, touch_m, rest_m_s, middle, ankle_h, ball, toe_m;
  /* machine.law.stride */
  double        limbs[2], stride_m, rock_rad, stirs, swing, swing_fast, pace_m_s, pace_fast_m_s, back, ahead_m_s, reach_m, apart_m, soon_s;
  double        rise_u, fall_u, rise_u2, fall_u2, arrive_u, leads, land_share, reach_m_s, reach_s, flat_k, heel_rad;
  double        heel_rad_s, dip_m, edge_rad, fold_rad, heel_up, sea_roll, map_k;
  double        side_hold_drive_x, side_hold_lat_x, first_drive_x, first_asked_x, first_lat_x, first_turn_x;
  double        led_min_m, lat_lead_k, lat_led_lo_m, lat_led_hi_m, side_thresh_m_s, side_sea_m_s, side_cruise_m_s, side_ramp_m_s;
  double        across_gain, dv2_reg, lift_cap, dvh_reg, rest_lat_reach_share, hspin_reg, trunk_turn_gain;
  /* numpy's own OpenBLAS: the robot's law's 1-d dots and vector-matrix products taken as numpy takes them,
     the kernel its CPU picks (SkylakeX's on AVX-512 sums otherwise than Haswell's) */
  wbc_blas_t    blas;
} wbc_imp_t;

/** `a`, the loop's ask this pass: latent.step's `out` rendered on the robot as it is sensed (`y`,
    `fr`), `a` the pass before's in and this one's out (machine.law.impedance.ask). */
void wbc_imp_ask(const wbc_imp_t *k, const double *out, const double *y, const double *fr, double *a);

/** machine.law.modal.reading: the robot's modes `z` and their rates `zd` as it is, the soles
    in `stance` its standing ones; its legs (each hip from its ankle (2, 3), its
    length, that's rate), the robot's turns and their rates (3, 2). */
void wbc_imp_reading(const wbc_imp_t *k, const double *y, const double *fr, const double stance[2], double *z,
                     double *zd, double leg[2][3], double len[2], double lrate[2], double turn[3][2],
                     double spun[3][2]);

/** machine.law.modal.shortened: the robot's axial compression and its rate; under: the floor under
    each sole's middle, its rise along the robot's way returned; each sole's share of those that
    stand. */
void   wbc_imp_shortened(const wbc_imp_t *k, const double len[2], const double rate[2], const double *fr,
                         const double stance[2], double axial[2]);
double wbc_imp_under(const wbc_imp_t *k, const double *y, const double *fr, const double stance[2], double floors[2]);
/** machine.senses.borne.latched (wbc_latched.c): the robot's support off its soles, 0 or 1, on its
    comparator kept in `a`, its box's low and high corners along and across in the robot's way's frame (`rot`). */
double wbc_imp_latched(const wbc_imp_t *k, const double *y, const double *fr, const double *rot, double *a,
                       double lo[2], double hi[2]);
/** What the robot asks of it: its modes' reference, rate, acceleration, springs and dampers. */
typedef struct
{
  double ref[WBC_IMP_N], rate[WBC_IMP_N], acc[WBC_IMP_N], kp[WBC_IMP_N], kd[WBC_IMP_N];
  double hands[WBC_IMP_N * 6];
} wbc_imp_said_t;

/** machine.law.posed.posed (wbc_poses.c): the robot's turns, its arms and its knees into `a`; `z` its modes
    as it is, `up` how far each sole is asked up, `folds` which soles' knees are asked a fold, `still` its
    rhythm's. */
void wbc_imp_poses(const wbc_imp_t *k, const double *out, const double *y, const double *fr, double *a,
                   const double *z, const wbc_imp_said_t *s, const double turn[3][2],
                   const double rates[3][2], const double up[2], const double folds[2], double still);

/** machine.law.swing.free and rested (wbc_swing.c). */
void wbc_imp_swings(const wbc_imp_t *k, const double *y, const double *fr, const double v[3], double om,
                    const double shod[2][3], const double floors[2], double rise, const wbc_imp_said_t *s,
                    const double clear[3][2], const double stance[2], double cruise, double grounded, double propped,
                    double got[2][3], double frame[3][3]);
void wbc_imp_rested(const wbc_imp_t *k, const wbc_imp_said_t *s, const double *out, double grounded, const double aloft[2],
                    const double limbs[2], const double floors[2], const double *y, const double shod[2][3],
                    const double *rot, double *a);
void   wbc_imp_shares(const wbc_imp_t *k, const double stance[2], double bears[2]);

/** machine.law.poise.boxes: each sole's box (low, high; along, across) round its middle `flat`. */
void wbc_imp_boxes(const wbc_imp_t *k, const double flat[2][2], const double edge[2], const double tilt[2],
                   double low[2][2], double high[2][2]);

/** machine.law.poise.spanned: lo to hi grown over prop (low, high) as far as `by` has it. */
void wbc_imp_spanned(const double lo[2], const double hi[2], const double plo[2], const double phi[2], double by,
                     double slo[2], double shi[2]);

/** machine.law.poise.stands: which soles stand, the robot's ZMP into `zmp`. `beat` sweep, off,
    flying, toes; `bears` loads, over, felt; `prop` its low, high and how far. */
void wbc_imp_stands(const wbc_imp_t *k, double zmp[2], const double xi[2], const double low[2][2],
                    const double high[2][2], double om, double held, const double up[2], int swaying,
                    const double beat[4][2], const double bears[3][2], double rising, double borne,
                    const double stood[2], const double prop[2][2], double by, double driven, double stance[2]);

/** machine.law.surety.field's reading of the robot's law's arrays, laid once: machine.senses.edge's
    offsets in y_in, machine.law.latent's in st and out, the arrays themselves. */
typedef struct
{
  int           quat_at;   /**< the IMU's turn, spin and specific force, the soles' loads in y_in */
  int           gyro_at;
  int           accel_at;
  int           load_at;
  int           k_to;      /**< the axial stiffness asked and left in st, its gain now; out's held ZMP */
  int           k_from;
  int           gain_now;
  int           held_to_out;
  int           held_out;
  int           spare;     /**< explicit: its ints a whole number of doubles */
  /** `[gait.surety]` parameters in `machine.law.surety.NAMES` order. */
  double        jump_k_lo_n_m, jump_k_span_n_m, sole_load_share, ext_share, ext_gyro_rad_s, ext_vel_m_s, ext_tilt_rad;
  double        probe_amp, probe_gyro_rad_s, probe_hz, ext_box_m, span_min_m, sup_base, sup_sum, sup_max, sup_stride;
  double        sup_prop, cap_base, cap_span, wide_along_m, wide_across_m, gait_reach_m, dir_base, dir_exp, xi_scale_m;
  double        vel_decay_s2_m2, tilt_rate_s, dir_up_m, dir_vel_s, dir_reg_m, att_tilt_rad, drop_tau_s, rise_tau_s;
  double        borne_rise;
  const double *y_in;      /**< the robot's edge's array; modal's y, fr and a; its latent state and its out */
  const double *y;
  const double *fr;
  const double *a;
  const double *st;
  const double *out;
} wbc_surety_t;

/** The robot's directional surety field `dt` s on from `prev` (machine.law.surety.field,
    wbc_surety.c): its tilt `ct` deg where given, nan its IMU's; `t` the robot's
    time; `vec` out: its surety along and across, its direction, its probe. */
double wbc_imp_surety(const wbc_imp_t *k, const wbc_surety_t *s, double prev, double dt, double ct, double t,
                      double vec[5]);

/** machine.senses.touch.stepped's reading of the robot's law's arrays, laid once: the edge's touch
    offset in y_in, latent's gains in st, its rest's Z, K and D, the filter's state's offsets; its
    core's and its soles' skin indices, each's body, the toes' tips; the filter's constants; the
    arrays. */
typedef struct
{
  int           touch_at;  /**< the skin's touch in y_in */
  int           st_now_gain, st_to_gain;  /**< the gain now and asked in st */
  int           r_z, r_k, r_d;  /**< rest's targets, springs, dampers */
  int           s_felt, s_hold, s_brake, s_stand, s_drv, s_clear;  /**< the state's */
  int           core[4];   /**< the robot's pelvis, torso, neck and head among the skin */
  int           soles[2][2];  /**< each sole's foot and toes among the skin */
  const int    *ids;       /**< each skin index's body */
  const double *tips;      /**< the toes' tips (2, 3) */
  double        touched_n, along_cos;
  /** `[gait.touch]` parameters in `machine.senses.touch.C_NAMES` order. */
  double        resume_s, felt_s, edge_m, edge_ramp_m, felt_ramp_s, opp_cos_band, drv_on, drv_band, blocked_m_s;
  double        gain_on, gain_band, blocked_hold_s, act_ramp_s, brake_on_s, brake_off_s, set_brake, set_band, set_need;
  double        stand_on_s, stand_off_s, brake_axial, brake_lateral, drv_floor, brake_k_axial_n_m, brake_k_lat_n_m;
  double        brake_k_rock_n_m, brake_d_axial_n_s_m, brake_d_lat_n_s_m, brake_d_sag_n_s_m, brake_d_rock_n_s_m;
  const double *y_in, *xmat, *xpos, *y, *fr, *st, *rest;
  double       *a, *out, *state;  /**< written: the ask, the latent out, the filter's state */
} wbc_touch_t;

/** A pass of the filter `dt` s on (machine.senses.touch.stepped, wbc_touch.c): `asked` the twist told,
    `twist` the robot's own in and out, `tw_on` whether one is told, `heading` its own, `vel` its
    estimate's. */
void wbc_touch_step(const wbc_imp_t *k, const wbc_touch_t *t, const double asked[3], double twist[3], double tw_on,
                    double heading, double dt, const double *vel);

/** machine.law.se2.twisted's reading of the robot's law's arrays, laid once: the edge's and modal's
    offsets the ask's struct lacks, latent's in st, its waist and its head among the
    robot's driven joints, the step's state's and its words' offsets (machine.law.se2), its
    constants, the arrays. */
typedef struct
{
  int           gyro_at, quat_at, y_cells, f_heading;
  int           st_now_gain, st_now_phase, st_to_amp, st_to_hz, st_now_hz, st_theta;
  int           waist, head;
  int           s_last_way, s_look_yaw, s_turn_dc;
  int           w_heading, w_target, w_has, w_twist, w_actual, w_active, w_stop, w_t, w_back, w_backing, w_clear;
  double        walk_m_s, back_m_s, strafe_m_s, yaw_rate, floor_hz, touch_n, stirs;
  /** machine.law.rhythm.NAMES: the robot's rhythm's numbers under a twist (`[gait.rhythm]`), in its
   * order. */
  double        moving, moving_edge, gain_on, gain_edge, rest_lo, rest_hi, edge_m_s, still_rad_s, edge_rad_s;
  double        rest_drive, side_m_s, turn_rad_s, turn_edge_rad_s, spin_rad_s, spin_still_m_s, backing_m_s;
  double        turn_dc, turn_dc_side, turn_blend, turning, turning_edge, spin_fast_m_s, spin_fast_edge_m_s;
  double        spin_drive, spin_drive_s_m, spin_drive_from_m_s, spin_lift, turn_sway, slip_grip, slip_grip_edge;
  double        slip_m_s, slip_hz, brisk_hz, quick_hz, run_drive, run_boost, run_arms, back_drive, back_boost;
  double        side_shift;
  /** machine.law.se2.STEER_NAMES: the robot's heading's and its look's numbers under a twist
   * (`[gait.steer]`). */
  double        slew_rad_s, side_told_m_s, turn_told_rad_s, along_s, across_s, told_s, stance_turn, stance_turn_load;
  double        stance_turn_k, lag_rad, lead_1_s, align_m_s, align_side_m_s, align_speed_m_s, align_own_m_s, align_rad;
  double        align_1_s, slack_rad, flip_gain, flip_drive, look_drive, look_on, look_back_rad_s, look_turn_rad_s;
  double        look_rad, look_1_s, look_back_1_s, waist_share, head_share, clear_m;
  const double *y_in, *y, *a;
  double       *fr, *st, *out, *posture, *state, *words;
} wbc_twist_t;

/** A pass of the robot's twist `dt` s on (machine.law.se2.twisted, wbc_twist.c): `vel` its
    estimate's, `held` its soles' grip, `prior` what it knows of the floor; fr, st, out, its posture,
    the state and the words in place. */
void wbc_twist_step(const wbc_imp_t *k, const wbc_twist_t *t, double dt, const double *vel, const double *held,
                    const double *prior);

/** The most rows of the robot's table the waits take. */
#define WBC_WAIT_ROWS 512

/** machine.law.waits' reading of the robot's table (machine.law.latent): a row's width, time,
    targets, gain, amplitudes, phases, contact, latch and rise; its state's targets, gain, phases,
    rhythm angle and blend rates, the angle a woken rhythm starts at; the waits' constants and numpy's BLAS. */
typedef struct
{
  int        table, at, vals_z, said_z, vals_gain, said_gain, st_to_z, contact;
  int        vals_amp, said_phase, vals_phase, st_now_gain, st_now_phase, st_theta;
  int        latch, st_now_z, st_from_z, st_v0_z, st_v1_z, rise, zmp, st_theta0;
  double     edge_s, tiny, phi_w;
  double     halt_gain, held_turns, prop_linger_s, rise_axial_cap, wake_amp_gain, wake_gain_hi, wake_gain_band;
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
  int           n, nd, ncv, nleg;
  const int    *act, *acv, *cv, *leg_joints, *leg_len;
  const double *brace, *clamp, *free_kp;
  double       *work;
  double        kd0, kd1, standing_kp;
  double        tuck_kp_x, tuck_kd_x, tuck_qdd, cv_kp_x, cv_hop_kp_x, cv_kd_x, cv_hop_kd_x, cv_qdd, neck_drift;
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
