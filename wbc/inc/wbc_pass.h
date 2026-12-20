/** wbc_pass.h - a pass of the robot's world on the host (wbc_pass.c): its drives told, its world's
    torques, meters and reads, its drives' heat, on arrays laid once and pointed to, numpy's
    arithmetic operation for operation. Portable C11. */
#ifndef WBC_PASS_H
#define WBC_PASS_H

#include "wbc.h"
#include "wbc_blas.h"
#include "wbc_bus.h"
#include "wbc_imp.h"
#include "wbc_move.h"

/** A pass of the robot's world on the host (wbc_pass.c): arrays laid once and pointed to, nothing
    allocated, numpy's arithmetic operation for operation. The most joints a world has. */
#define WBC_PASS_MAX 64

/** The robot's law's drive-side step (machine.law.drives): each driven joint's observer on its
    motor's encoder, its setpoint carried on by the loop's ask and leaking to its encoder, its feed
    and its clamp; the knees' spring. Pointers into the robot's law's arrays, the driven joints in
    wbc_driven's order, y machine.senses.edge's. */
typedef struct
{
  int                  n;          /**< the driven joints */
  int                  q_at;       /**< y's offsets: the joints' angles, their rates, the motors' angles */
  int                  qd_at;
  int                  qm_at;
  int                  knee[2];    /**< the knees among the driven */
  int                  cervical[2];/**< the neck and the head among them, -1 none */
  double               knee_nm;    /**< the knees' spring from straight, N m, over this much bend, rad */
  double               knee_soft;
  double               leak_s;     /**< a setpoint's leak to its encoder, s */
  double               wep_hold_s; /**< a drive asked past its clamp holds its WEP this long, s */
  const int           *joints;     /**< each driven joint's index among the world's joints */
  const int           *act;        /**< its dof among the loop's accelerations */
  const double        *y;          /**< the robot's edge's array */
  const double        *qacc;       /**< the loop's accelerations, its torques, which drives it asked over */
  const double        *tau;
  const unsigned char *over;
  const double        *sea;        /**< active SEA torque-looped joints: link ESO bandwidth scale (0 rigid) */
  const double        *jeff;       /**< the inertia each drive's torque meets alone */
  const double        *clamp;      /**< each drive's clamp, its WEP, its WEP's limit, the world's clamp */
  const double        *wep;
  const double        *wep_lim;
  const double        *clamp_j;
  const double        *q_lo;       /**< its setpoint's room */
  const double        *q_hi;
  double              *eso;        /**< the observers: angle, rate, disturbance (3, n) */
  double              *ref_q;      /**< the setpoints and their rates */
  double              *ref_v;
  double              *hold;       /**< each drive's hold left, s */
  double              *sb;         /**< the knees' spring this pass */
  double              *feed;       /**< out: each drive's feed and its clamp this pass */
  double              *limit;
  const double        *release;    /**< each drive's share of its clamp: let go to its passive cone */
  const wbc_bus_k     *bus_k;      /**< the master bus insert (machine.law.supervisor): its numbers, its state */
  wbc_bus_t           *bus;
  double               posture_kd;
  double               stop_width;
  double               stop_reach;
  double               knee_under;
  double               knee_pull;
  double               knee_ramp;
  double               knee_ramp_span;
  double               knee_stop_k;
  double               knee_soft_max;
  double               knee_ramp_max;
  double               passive_damp;
  double               passive_j_cap;
  double               qacc_max;
  double               eso_z_share;
  double               eso_j_floor;
  double               eso_q_band;
  double               ref_v_max;
  double               hop_neck_lo;
  double               hop_neck_hi;
  double               hop_head_lim;
} wbc_drives_t;

/** The step, `dt` s on: `wo` the observers' bandwidth and `wo3` its cube, `ys` the robot's law's yield as
    it tilts (1 upright), `stood0` and `stood1` each sole's share of a held stride, `in_hop` whether the
    robot is in a hop, `wb` whether the raised WEP limit is its own. */
void wbc_pass_drives(wbc_drives_t *p, double dt, double wo, double wo3, double ys, double stood0, double stood1,
                     int in_hop, int wb);

/** The robot's drives' pass whole (machine.law.motion.drives): its surety field stepped, the
    robot's observers' bandwidth eased by it, a hop by the robot's axial stiffness asked, the step, each
    setpoint within its range, each clamp the robot's rest's share of the step's, its WEP's
    reserve - Python's arithmetic operation for operation. */
typedef struct
{
  wbc_drives_t        *drives;     /**< the step's */
  const wbc_imp_t     *imp;        /**< the robot's surety field's (wbc_imp_surety), its axial stiffness asked its */
  const wbc_surety_t  *field;
  const double        *rng;        /**< each setpoint's range (n, 2) */
  const double        *kept;       /**< each clamp as the step left it, and as told (n) */
  double              *limit;
  double               hop_k;      /**< the stiffness past which the robot hops, N/m */
  double               wep_s;      /**< the robot's WEP's reserve, s, and its refill */
  double               wep_fill;
  double               surety;     /**< in and out: the robot's surety, its WEP's reserve left */
  double               left;
  double               vec[5];     /**< out: the robot's surety along and across, its direction, its probe */
} wbc_tick_t;

/** The pass `dt` s on at `now`: `wo` the robot's observers' bandwidth, `limp` how far it rests limp
 * (se2.limp). */
void wbc_pass_tick(wbc_tick_t *t, double dt, double now, double wo, double limp);

/** The robot's world's drives on their setpoints (machine.world.physics.World.advance): each joint's
    PD at the world's step, a parallel pair's shared, the motors' torques and their meters; its IMU and
    encoders read. Pointers into the world's arrays and MuJoCo's. */
typedef struct
{
  int                  n;          /**< the joints */
  int                  npairs;     /**< the parallel pairs, (joint, its roll) each */
  int                  pelvis;     /**< the robot's pelvis's body */
  int                  pelvis_saved; /**< non-zero when pelvis_xmat holds pre-mj_step1 rotation */
  double               wound;      /**< where a drive reads its angle: 1 the motor's encoder, 0 the joint's */
  const int           *qadr;       /**< each joint's address in qpos, in qvel */
  const int           *vadr;
  const int           *pairs;
  const double        *qpos;       /**< MuJoCo's */
  const double        *qvel;
  const double        *qacc;
  const double        *xmat;
  double              *ctrl;
  double              *target;     /**< each drive's setpoint, its rate, the torque fed forward, its gains (n, 2) */
  const double        *rate;
  double              *feed;
  double              *gains;
  double              *limit;      /**< its clamp, its N m an amp, the share of its torque told, its phases shorted, its gates cut */
  const double        *kt;
  const double        *trim;
  const unsigned char *shorted;
  const unsigned char *cut;
  const double        *delta;      /**< each rotor's angle past its link's, its encoder's zero */
  const double        *zero;
  const double        *armature;
  double              *motor;      /**< out: the motors' torques this step; each gearbox's peak since the reset */
  double              *geared;
  double               effort;     /**< the meters since the reset: torque held (N m s), work done and braked (J) */
  double               work;
  double               brake;
  const double        *loss;       /**< each drive's copper, W/(N m)^2; numpy's BLAS its sum */
  const wbc_blas_t    *blas;
  double               heat;       /**< the meter of its heat since the reset, J */
  double               pelvis_xmat[9]; /**< pelvis xmat snapshotted before early mj_step1 */
} wbc_world_t;

/** The torques into ctrl, `span` s past the setpoints' stamp; `ahead` and `wrate` the gearboxes'
    rotors past the setpoints and the links' speeds (boxed), NULL rigid. */
void wbc_pass_ctrl(wbc_world_t *w, double span, const double *ahead, const double *wrate);

/** The motors' torques off ctrl, the effort and the copper's heat metered over `step_s`. */
void wbc_pass_motor(wbc_world_t *w, double step_s);

/** After the world's step: the work done and braked on `speed` (NULL: the joints'), each gearbox's peak. */
void wbc_pass_metered(wbc_world_t *w, const double *speed, double step_s);

/** Whether any of `ncon` contacts pairs a geom `a` marks with one `b` marks under `below` m up: each
    contact's geom pair two ints at `geom` and its point three doubles at `pos`, `stride` bytes on
    from the one before (MuJoCo's mjContact). */
int wbc_pass_paired(const unsigned char *geom, const unsigned char *pos, ptrdiff_t stride, int ncon,
                    const unsigned char *a, const unsigned char *b, double below);

/** The drives' torque (ctrl) and its power on each joint's speed eased into `torque` and `power` by
    `k` of the way (machine.process.worker's averages). */
void wbc_pass_averaged(const wbc_world_t *w, double k, double *torque, double *power);

/** The robot's IMU and encoders into `y` at its offsets (machine.senses.edge): the robot's turn, spin and
    specific force, each joint's angle and rate, each motor's angle through its gearbox. */
void wbc_pass_felt(const wbc_world_t *w, double *y, int quat_at, int gyro_at, int accel_at, int q_at, int qd_at,
                   int qm_at);

/** The robot's soles' and its skin's contacts read (machine.senses.edge.read): the contacts between a
    body of its own and one not, a contact's force its rows of the solver's (the cone elliptic),
    summed a bin a segment in the contacts' order. The contacts' fields are read at their offsets from each
    contact's `pos`, `stride` bytes a contact (MuJoCo's mjContact, laid from its arrays). */
typedef struct
{
  int                  nbody;
  int                  nskin;      /**< the segments with skin, the insoles, the feet */
  int                  ninsoles;
  int                  nfeet;
  int                  stride;     /**< a contact's bytes, and its fields' offsets from its pos */
  int                  off_geom;
  int                  off_frame;
  int                  off_dim;
  int                  off_efc;
  int                  off_friction;
  double               middle_m;   /**< a sole's middle along it: its heel's cell behind, its ball's ahead */
  const int           *gb;         /**< each geom's body */
  const unsigned char *robot_own;       /**< each body: the robot's own or not */
  const int           *sole_side;  /**< each body's sole's side, -1 none; its insole, its foot, its skin, -1 none */
  const int           *insole;
  const int           *foot;
  const int           *skin;
  const double        *xmat;       /**< MuJoCo's */
  const double        *xpos;
  double              *loads;      /**< the bins: each sole's load; each segment's touch (3); each insole's
                                        load and its moment (3); each foot's two cells; each segment's
                                        touch's size and its first moment (3) */
  double              *touch;
  double              *pressed;
  double              *at;
  double              *cells;
  double              *felt_n;
  double              *felt_at;
  double              *felt_give;  /**< the bin: each segment's support's give, the solver's impedance R on its contacts'
                                        normal rows (a_n = a_ref - R f_n, m/s^2 a N), its touch's size times */
  double              *felt_nrm;   /**< the bin: each segment's contacts' normals into the robot (3, its frame), its touch's size times */
} wbc_contacts_t;

/** The bins filled from `ncon` contacts at `pos`, their forces in `efc_force`, their rows' impedance in `efc_R`. */
void wbc_pass_contacts(wbc_contacts_t *c, int ncon, const char *pos, const double *efc_force, const double *efc_R);

/** The robot's contacts copied as they stand (machine.rig.live.raw): of `ncon` contacts at `pos`, each
    between a body of its own and one not with rows of the solver's, a row of `width` doubles in
    `out`, at most `cap` - at `at`'s offsets whether its own is the first geom, its place, frame,
    force (the solver's rows), friction and tangential velocity (the solver's velocity rows). Returns how
    many the robot has. */
int wbc_pass_tapped(const wbc_contacts_t *c, int ncon, const char *pos, const double *efc_force,
                    const double *efc_vel, const int *at, int width, int cap, double *out);

/** The bins into `y` at its offsets: the loads, the touch, the insoles' loads and centres of pressure,
    the cells, where each segment's touch is, how much more what bears each gives than the robot's floor, the
    way each segment's support pushes it (its frame, force-weighted). */
void wbc_pass_sensed(const wbc_contacts_t *c, double *y, int load_at, int touch_at, int press_at, int cop_at,
                     int cells_at, int at_at, int give_at, int nrm_at);

/** The layouts a pass reads, each held once as Python lays it, never a pass (wbc_pass_laid.c): 0 where every index
    lies within what it indexes, else 1 + the first field that does not. The contacts' maps (sole_side, insole,
    foot, skin): each body's sole one of the two, its insole, foot and skin under their counts. */
int wbc_pass_contacts_laid(const wbc_contacts_t *c);
/** The drives' (knee, cervical, joints, act, y, bus): the knees and the neck among its `n`, each joint among the
    `nq` the robot's edge reads from q_at, qd_at and qm_at of its `ny`, each dof among the loop's `nv`, the drives
    among its bus's. */
int wbc_pass_drives_laid(const wbc_drives_t *p, int nq, int nv, int ny);
/** The tick's surety field's (st, out, a): its stiffnesses among the `nst` of its state, its held ZMP among the
    `nout` of its out, its stance (two) and strides among the `na` of modal's a. */
int wbc_pass_tick_laid(const wbc_tick_t *t, int nst, int nout, int na);
/** A tapped row's fields at `at` (own, place, frame, force, friction, slips) within its `width`. */
int wbc_pass_tapped_laid(const int *at, int width);

/** The robot's drives' heat as their boards keep it (machine.body.heat.Heat): four nodes a drive - the
    switches, the laminate, the stator, the winding - on their losses, the envelope's derate and trip on
    them. */
typedef struct
{
  int                  n;
  int                  spare;      /**< explicit: its ints a whole number of doubles */
  double               at;         /**< heat seconds since the start */
  double               haste;      /**< heat's seconds a second of the clock; the room, C */
  double               ambient_c;
  double               rds_ohm;    /**< the switches' on-resistance and its temperature coefficients, the shunts' */
  double               rds_alpha;
  double               rds_beta;
  double               shunt_ohm;
  double               switching_w;/**< the legs' dry switching loss; the switches' path into the laminate, K/W */
  double               into_k_w;
  double               rth_jc;     /**< the FETs' junction over the switches, K/W */
  double               lookahead_s;/**< the envelope: a hold inside this counted as spent; the derate 1 to here */
  double               throttle_at;
  double               recover_per_s;
  double               trip_margin;/**< a trip trims every ceiling to this of its span, given back this fast */
  double               trip_recover_per_s;
  double               tj_max_c;   /**< the FETs' junction limit */
  double               substep_s;
  double               limb_air_k;
  double               limb_air_max;
  double               rotor_air_k;
  double               lam_air_share;
  double               stator_air_share;
  double               stator_rotor_share;
  const double        *kt;         /**< each drive's N m an amp, its board's scale, its rotor's krpm a rad/s */
  const double        *scale;
  const double        *ratio_k;
  const double        *cloth_air;  /**< its clothing over the air, its winding's ohm, its mount's and
                                        its winding's paths to the stator, its laminate's and its
                                        winding's to the air, each node's J/K, the housekeeping's W */
  const double        *r;
  const double        *g_ls;
  const double        *g_ws;
  const double        *lam_k_w;
  const double        *win_k_w;
  const double        *capacity;   /**< (n, 4) */
  const double        *ceiling;    /**< each node's ceiling, C (4) */
  const double        *house_w;
  const unsigned char *active;     /**< a drive at all */
  double              *t;          /**< the nodes' temperatures (n, 4) */
  double              *sq;         /**< the mean square current since the last step, and its ticks */
  double              *krpm;       /**< the rotor's speed, the limb's */
  double              *limb_rad_s;
  double              *derate;     /**< the envelope's: the derate, the span spent, the FETs' junction, the trip cap and when */
  double              *spent;
  double              *die;
  double              *cap;
  double              *cap_at;
  long long           *ticks;
  long long           *worst;      /**< the node that binds */
  long long           *trips;
  unsigned char       *gates;      /**< its gates on, its phases shorted */
  unsigned char       *shorted;
} wbc_heat_t;

/** A tick's torques and joint speeds into each drive's mean square and speeds (machine.body.heat.Heat.step_joints). */
void wbc_pass_heat_load(wbc_heat_t *h, const double *torques, const double *qd);

/** `dt` s of the clock on: the nodes on their losses, `air` and `rds` each drive's air and
    on-resistance scales or NULL as built, the envelope derating and tripping where `envelope`. */
void wbc_pass_heat(wbc_heat_t *h, double dt, const double *air, const double *rds, int envelope);

/** Each drive's hottest: its junction or its nodes' peak. */
void wbc_pass_heat_peak(const wbc_heat_t *h, double *out);

/** What the robot's drives draw now, W (machine.world.physics.World.drawn): the work they do on `speed`
    (NULL the joints'), their copper, their boards' own, the drives `driven`, switching, and a check's
    copper. */
double wbc_pass_drawn(const wbc_world_t *w, const double *tau, const double *speed, const double *loss,
                      const unsigned char *driven, const double *testing, const double *ohm, double housekeeping_w,
                      double switching_w);

/** machine.identify.wear._hems' pendulum: a hem 2-DoF about its x and z hinges with their stops, `n` steps of
    `dt` on its hinge's acceleration `ap`, spin `om` and angular acceleration `alb` (n, 3 each, its
    frame): its angles, rates and accelerations (n, 2 each), the steps it met a stop, its (qx, qz,
    vx, vz) carried in and out. `c`: its arm, mass, inertia, J, stiffness, damping, the stop's
    dmin, dmax, width, stiffness and damping, its two inverse weights, lows and highs. */
void wbc_pass_hem(int n, double dt, const double *ap, const double *om, const double *alb, const double *c,
                  double *state, double *q, double *v, double *a, unsigned char *hit);

/** The robot's 5 extremity 10 Mbit/s RS485 Modbus RTU buses and 27 SIL coaxial_63100 boards. */
#define WBC_SIL_BUSES 5
#define WBC_SIL_BAUD  10000000U

void wbc_sil_init(wbc_world_t *w, int nbuses, const int *counts, const int *joints);
int  wbc_sil_transceive(wbc_world_t *w, int bus_id, const unsigned char *frame, int len);
void wbc_sil_drive(wbc_world_t *w, int n_idx, const int *idx, const double *target,
                   const double *feed, const double *kp, const double *limit);

/** A move of the robot's own playing on its boards (machine.process.joints.played): its bed's exit,
    the robot's scoot or a move whose phases end by what it senses (wbc_sensed.c) - the one whose tables are
    given -, its state and command (deg, every joint), the robot's edge's angles read in degrees, and its joints
    told - in radians, the robot's clamps, its feed and stiffness - through wbc_sil_drive. */
typedef struct
{
  const wbc_bedexit_t  *exit;              /**< the move's tables: one of the three, the others NULL */
  const wbc_scoot_t    *scoot;
  const wbc_sensed_t   *sensed;
  double               *state;             /**< the move's state and command */
  double               *cmd;
  const double         *y;                 /**< the robot's edge's array: every joint's angle from `q_at`, `nq` of them */
  int                   q_at;
  int                   nq;
  int                   n;                 /**< the move's joints, each one's index among the robot's own */
  int                   spare;             /**< explicit: its ints a whole number of doubles */
  const int            *idx;
  const double         *clamp;             /**< the robot's clamps, every joint's; its feed and stiffness, its joints' */
  const double         *feed;
  const double         *kp;
  double               *target;            /**< out: its joints' setpoints (rad) and clamps */
  double               *limit;
  wbc_world_t          *world;
  double                q_deg[WBC_PASS_MAX]; /**< the robot's angles in degrees, as its step reads them */
} wbc_played_t;

/** The move `dt` s on at `t` on the robot's senses (its SENSED's, in order): its done; where it is not, its
    joints' setpoints and clamps laid (wbc_played_step) and, in wbc_sil_played, told. */
double wbc_played_step(wbc_played_t *p, double t, double dt, const double *senses);
double wbc_sil_played(wbc_played_t *p, double t, double dt, const double *senses);
void wbc_sil_stats(int bus_id, unsigned long long *counts, double *wire_s);
/** The line's noise: each frame on the wire a bit flipped with the chance `ber` gives its 10
    bits a character; `seed` the draw's. */
void wbc_sil_noise(double ber, uint32_t seed);
/** The next `frames` frames on bus `bus_id` corrupted, a bit each. */
void wbc_sil_burst(int bus_id, int frames);
/** The longest run of setpoint frames refused in a row on any bus, its bus in `bus_id`. */
int  wbc_sil_stalest(int *bus_id);
/** Every board's clamp at zero: the robot's drives off. */
void wbc_sil_off(wbc_world_t *w);
/** Configure RS-485 transmission-line impedance parameters on bus `bus_id` (`machine.body.cables`). */
void wbc_sil_line(int bus_id, double length_m, double z0_ohm, double z_eff_ohm, double prop_s,
                  double r_ac_ohm_m, double l_h_m, double c_f_m, double node_c_f, double term_ohm,
                  double v_launch, double cm_min_v, double cm_max_v, double v_th, double m_xtalk_h,
                  double gamma_stub);
/** Couple DC-bus return-path common-mode voltage and limb trunk current onto bus `bus_id` for `dt` s. */
void wbc_sil_couple(const wbc_world_t *w, int bus_id, double cm_v, double i_limb, double dt);
/** Set bus `bus_id` termination resistance (ohm; 120 nominal, 1e9 open, 0 short) and update eye height. */
void wbc_sil_terminate(int bus_id, double term_ohm);
/** Read bus `bus_id` line health into `out[7]`: length_m, z_eff_ohm, prop_s, gamma, v_eye_nom, v_eye, cm_v. */
void wbc_sil_health(int bus_id, double *out);
/** `frame` (`len` <= 64 bytes) across bus `bus_id`'s line into `wire` as one receiver hears it - a burst, the
    line's eye or common mode out of bounds, its noise -, the wire's bytes and time tallied: 1 if a bit flipped,
    0 if not, -1 for no such bus (a process's own bus, `tools.cores.sil_bus`). */
int  wbc_sil_wire(int bus_id, const unsigned char *frame, int len, unsigned char *wire);

#endif
