/** wbc_imp.h - shared ask layout and modal reading helpers in C (wbc_stride.c, wbc_poise.c), used by
    wbc_surety.c, wbc_touch.c, wbc_twist.c and wbc_wait.c (numpy's arithmetic operation for operation, wbc_np.h).
    Portable C11, the host's alone. */
#ifndef WBC_IMP_H
#define WBC_IMP_H

#include "wbc_blas.h"
#include "wbc_imp_wait.h"

/** The most modes the robot has. */
#define WBC_IMP_N 16

/** What the ask is laid on, filled once from the modules that define it: the robot's modes'
    indices, the offsets of latent.step's out, modal's y, fr and a, and their constants. */
struct wbc_imp_s
{
  int           n;            /**< the robot's modes, and each's index */
  int           axial;
  int           lateral;
  int           drive;
  int           pitch;
  int           sagittal;
  int           lift;
  int           width;
  int           list;
  int           turn;
  int           arms;
  int           rock;
  int           reach;
  int           elbows;
  int           o_ref;
  int           o_rate;
  int           o_acc;
  int           o_ks;
  int           o_ds;
  int           o_psi;
  int           o_sway;
  int           o_turns;
  int           o_held;
  int           o_yawed;
  int           o_bend;
  int           o_ducked;
  int           o_manifolded;
  int           o_asked;
  int           o_held_to;
  int           y_com;
  int           y_vcom;
  int           y_sole;
  int           y_vsole;
  int           y_load;
  int           y_quat;
  int           y_spin;
  int           y_moment;
  int           y_lowest;
  int           y_hip;
  int           y_tilt;
  int           y_tilt_rate;
  int           y_arm;
  int           y_prop;
  int           y_prop_lo;
  int           y_prop_hi;
  int           y_grip;
  int           y_vhead;
  int           y_hspin;
  int           y_elbow;
  int           y_palms;
  int           f_rot;
  int           f_w0;
  int           f_floor;
  int           f_weight;
  int           f_knee;
  int           f_pitch0;
  int           f_dt;
  int           f_reach0;
  int           f_hips_by;
  int           f_arm0;
  int           f_unit;
  int           f_z0;
  int           f_mass;
  int           f_ground;
  int           f_floor_at;
  int           f_map_at;
  int           f_map_way;
  int           f_map_along;
  int           f_map_rise;
  int           f_map_n;
  int           f_elbow0;
  int           f_planted;
  int           f_rest_at;
  int           f_rest_on;
  int           f_omega;
  int           a_stance;
  int           a_com_acc;
  int           a_sole_acc;
  int           a_want;
  int           a_fold;
  int           a_fold_rate;
  int           a_turned;
  int           a_bend;
  int           a_kdot;
  int           a_going;
  int           a_rolled;
  int           a_headed;
  int           a_tipped;
  int           a_swung;
  int           a_folds;
  int           a_settle;
  int           a_edge;
  int           a_heeled;
  int           a_strides;
  int           a_prefold;
  int           a_swings;
  int           a_raise;
  int           a_need;
  int           a_lead;
  int           a_outside;
  int           a_borne;
  int           a_bend_rate;
  int           a_cell;
  int           a_ducking;
  int           a_rests;
  int           a_propped;
  int           a_propped_below;
  int           a_propped_since;
  int           a_propped_box;
  int           a_reached;
  int           a_elbowed;
  int           a_let_go;
  int           a_split;
  int           a_begun;
  int           a_dip;
  int           a_meet;
  int           a_aim;
  int           a_strode;
  int           free_by[3];   /**< the modes holding a sole that does not stand, an axis each */
  const double *hands;        /**< each mode's hand on a limb's place (n, 2, 3) */
  /* machine.law.impedance */
  double        on[2];
  double        going_s;
  double        ahead;
  double        yaw_k;
  double        throw_m_s2;
  double        prop_on;
  double        prop_engage;
  double        prop_release;
  double        prop_dwell_s;
  double        prop_blank_s;
  double        low_m;
  double        low_leg;
  double        falls[3];
  double        upward[3];
  double        between[3];
  /* machine.law.modal, machine.stack.wbc */
  double        g;
  double        axial_m;
  double        pitch_rad;
  double        clear_m;
  double        list_rad;
  double        turn_rad;
  double        arm_rad;
  double        leg_m;
  double        pelvis[2];
  double        momentum_k;
  double        posture_kd[2];
  double        turn_kd[2];
  double        contact_k;
  /* machine.law.poise, machine.flight, machine.body.figure */
  double        big;
  double        tiny;
  double        half_m;
  double        margin_m;
  double        capture_s;
  double        extent[2];
  double        lift_eps;
  double        gate_m;
  double        early;
  double        along_on[2];
  double        touch_n;
  double        touch_m;
  double        rest_m_s;
  double        middle;
  double        ankle_h;
  double        ball;
  double        toe_m;
  /* machine.law.stride */
  double        limbs[2];
  double        stride_m;
  double        rock_rad;
  double        stirs;
  double        swing;
  double        swing_fast;
  double        pace_m_s;
  double        pace_fast_m_s;
  double        back;
  double        ahead_m_s;
  double        reach_m;
  double        apart_m;
  double        soon_s;
  double        rise_u;
  double        fall_u;
  double        rise_u2;
  double        fall_u2;
  double        arrive_u;
  double        leads;
  double        land_share;
  double        reach_m_s;
  double        reach_s;
  double        flat_k;
  double        heel_rad;
  double        heel_rad_s;
  double        dip_m;
  double        edge_rad;
  double        fold_rad;
  double        heel_up;
  double        sea_roll;
  double        map_k;
  double        side_hold_drive_x;
  double        side_hold_lat_x;
  double        first_drive_x;
  double        first_asked_x;
  double        first_lat_x;
  double        first_turn_x;
  double        led_min_m;
  double        lat_lead_k;
  double        lat_led_lo_m;
  double        lat_led_hi_m;
  double        side_thresh_m_s;
  double        side_sea_m_s;
  double        side_cruise_m_s;
  double        side_ramp_m_s;
  double        across_gain;
  double        dv2_reg;
  double        lift_cap;
  double        dvh_reg;
  double        rest_lat_reach_share;
  double        hspin_reg;
  double        trunk_turn_gain;
  /* the robot's own products and solves (wbc_fixed.h, `own` set): the law's 1-d dots and vector-matrix products
     each summed from zero in turn, as its twin's machine.blas sums them on every machine */
  wbc_blas_t    blas;
} ;

/** machine.law.modal.reading: the robot's modes `z` and their rates `zd` as it is, the soles
    in `stance` its standing ones; its legs (each hip from its ankle (2, 3), its
    length, that's rate), the robot's turns and their rates (3, 2). */
void wbc_imp_reading(const wbc_imp_t *k, const double *y, const double *fr, const double stance[2], double *z,
                     double *zd, double leg[2][3], double len[2], double lrate[2], double turn[3][2],
                     double spun[3][2]);

/** machine.law.modal.shortened: the robot's axial compression and its rate; under: the floor under
    each sole's middle, its rise along the robot's way returned; each sole's share of those that
    stand; pitched: each sole's floor pitch. */
void   wbc_imp_shortened(const wbc_imp_t *k, const double len[2], const double rate[2], const double *fr,
                         const double stance[2], double axial[2]);
double wbc_imp_under(const wbc_imp_t *k, const double *y, const double *fr, const double stance[2], double floors[2]);
void   wbc_imp_shares(const wbc_imp_t *k, const double stance[2], double bears[2]);
void   wbc_imp_pitched(const wbc_imp_t *k, const double ground[2], double pitched[2]);

/** machine.law.poise.boxes: each sole's box (low, high; along, across) round its middle `flat`. */
void wbc_imp_boxes(const wbc_imp_t *k, const double flat[2][2], const double edge[2], const double tilt[2],
                   double low[2][2], double high[2][2]);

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
  double        jump_k_lo_n_m;
  double        jump_k_span_n_m;
  double        sole_load_share;
  double        ext_share;
  double        ext_gyro_rad_s;
  double        ext_vel_m_s;
  double        ext_tilt_rad;
  double        probe_amp;
  double        probe_gyro_rad_s;
  double        probe_hz;
  double        ext_box_m;
  double        span_min_m;
  double        sup_base;
  double        sup_sum;
  double        sup_max;
  double        sup_stride;
  double        sup_prop;
  double        cap_base;
  double        cap_span;
  double        wide_along_m;
  double        wide_across_m;
  double        gait_reach_m;
  double        dir_base;
  double        dir_exp;
  double        xi_scale_m;
  double        vel_decay_s2_m2;
  double        tilt_rate_s;
  double        dir_up_m;
  double        dir_vel_s;
  double        dir_reg_m;
  double        att_tilt_rad;
  double        drop_tau_s;
  double        rise_tau_s;
  double        borne_rise;
  const double *y_in;      /**< the robot's edge's array; modal's y, fr and a; its latent state and its out */
  const double *y;
  const double *fr;
  const double *a;
  const double *st;
  const double *out;
} wbc_surety_t;

/** The robot's directional surety field `dt` s on from `prev` (machine.law.surety.field,
    wbc_surety.c): its tilt `ct` off its stance, deg, where given, nan its IMU's; `t` the robot's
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
  int           st_now_gain; /**< the gain now and asked in st */
  int           st_to_gain;
  int           r_z;       /**< rest's targets, springs, dampers */
  int           r_k;
  int           r_d;
  int           s_felt;    /**< the state's */
  int           s_hold;
  int           s_brake;
  int           s_stand;
  int           s_drv;
  int           s_clear;
  int           core[4];   /**< the robot's pelvis, torso, neck and head among the skin */
  int           soles[2][2];  /**< each sole's foot and toes among the skin */
  const int    *ids;       /**< each skin index's body */
  const double *tips;      /**< the toes' tips (2, 3) */
  double        touched_n;
  double        along_cos;
  /** `[gait.touch]` parameters in `machine.senses.touch.C_NAMES` order. */
  double        resume_s;
  double        felt_s;
  double        edge_m;
  double        edge_ramp_m;
  double        felt_ramp_s;
  double        opp_cos_band;
  double        drv_on;
  double        drv_band;
  double        blocked_m_s;
  double        gain_on;
  double        gain_band;
  double        blocked_hold_s;
  double        act_ramp_s;
  double        brake_on_s;
  double        brake_off_s;
  double        set_brake;
  double        set_band;
  double        set_need;
  double        stand_on_s;
  double        stand_off_s;
  double        brake_axial;
  double        brake_lateral;
  double        drv_floor;
  double        brake_k_axial_n_m;
  double        brake_k_lat_n_m;
  double        brake_k_rock_n_m;
  double        brake_d_axial_n_s_m;
  double        brake_d_lat_n_s_m;
  double        brake_d_sag_n_s_m;
  double        brake_d_rock_n_s_m;
  const double *y_in;
  const double *xmat;
  const double *xpos;
  const double *y;
  const double *fr;
  const double *st;
  const double *rest;
  double       *a; /**< written: the ask, the latent out, the filter's state */
  double       *out;
  double       *state;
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
  int           gyro_at;
  int           quat_at;
  int           y_cells;
  int           f_heading;
  int           st_now_gain;
  int           st_now_phase;
  int           st_to_amp;
  int           st_to_hz;
  int           st_now_hz;
  int           st_theta;
  int           waist;
  int           head;
  int           s_last_way;
  int           s_look_yaw;
  int           s_turn_dc;
  int           s_spot_yaw;
  int           w_heading;
  int           w_target;
  int           w_has;
  int           w_twist;
  int           w_actual;
  int           w_active;
  int           w_stop;
  int           w_t;
  int           w_back;
  int           w_backing;
  int           w_clear;
  double        walk_m_s;
  double        back_m_s;
  double        strafe_m_s;
  double        yaw_rate;
  double        floor_hz;
  double        touch_n;
  double        stirs;
  /** machine.law.rhythm.NAMES: the robot's rhythm's numbers under a twist (`[gait.rhythm]`), in its
   * order. */
  double        moving;
  double        moving_edge;
  double        gain_on;
  double        gain_edge;
  double        rest_lo;
  double        rest_hi;
  double        edge_m_s;
  double        still_rad_s;
  double        edge_rad_s;
  double        rest_drive;
  double        side_m_s;
  double        turn_rad_s;
  double        turn_edge_rad_s;
  double        spin_rad_s;
  double        spin_still_m_s;
  double        backing_m_s;
  double        turn_dc;
  double        turn_dc_side;
  double        turn_blend;
  double        turning;
  double        turning_edge;
  double        spin_fast_m_s;
  double        spin_fast_edge_m_s;
  double        spin_drive;
  double        spin_drive_s_m;
  double        spin_drive_from_m_s;
  double        spin_lift;
  double        turn_sway;
  double        slip_grip;
  double        slip_grip_edge;
  double        slip_m_s;
  double        slip_hz;
  double        brisk_hz;
  double        quick_hz;
  double        run_drive;
  double        run_boost;
  double        run_arms;
  double        back_drive;
  double        back_boost;
  double        side_shift;
  /** machine.law.se2.STEER_NAMES: the robot's heading's and its look's numbers under a twist
   * (`[gait.steer]`). */
  double        slew_rad_s;
  double        side_told_m_s;
  double        turn_told_rad_s;
  double        along_s;
  double        across_s;
  double        told_s;
  double        stance_turn;
  double        stance_turn_load;
  double        stance_turn_k;
  double        lag_rad;
  double        lead_1_s;
  double        align_m_s;
  double        align_side_m_s;
  double        align_speed_m_s;
  double        align_own_m_s;
  double        align_rad;
  double        align_1_s;
  double        slack_rad;
  double        flip_gain;
  double        flip_drive;
  double        look_drive;
  double        look_on;
  double        look_back_rad_s;
  double        look_turn_rad_s;
  double        look_rad;
  double        look_1_s;
  double        look_back_1_s;
  double        waist_share;
  double        head_share;
  double        clear_m;
  const double *y_in;
  const double *y;
  const double *a;
  double       *fr;
  double       *st;
  double       *out;
  double       *posture;
  double       *state;
  double       *words;
} wbc_twist_t;

/** A pass of the robot's twist `dt` s on (machine.law.se2.twisted, wbc_twist.c): `vel` its
    estimate's, `held` its soles' grip, `prior` what it knows of the floor; fr, st, out, its posture,
    the state and the words in place. */
void wbc_twist_step(const wbc_imp_t *k, const wbc_twist_t *t, double dt, const double *vel, const double *held,
                    const double *prior);

#endif
