/** wbc_step.h - the robot's whole body's step on the host (wbc_step.c, wbc_rounds.c): machine.stack.wrench.step,
    numpy's arithmetic and the products and solves of the wbc_blas_t it is laid with (wbc_blas.h: the robot's own,
    wbc_fixed.h, for the upright step and the closed chains') operation for operation - its
    law's step the same bit for bit, where wbc_wrench.c is the firmware's own. Portable C11, the host's alone. */
#ifndef WBC_STEP_H
#define WBC_STEP_H

#include "wbc_blas.h"
#include "wbc_qp.h"

/** The most dofs, driven joints, contacts bearing the robot; unknowns and rows. The rows at most: a swing's and the
    spare's, U each; two stops a drive; the posture's, the drives but the legs' twelve; the centre of mass's 2, the
    height's 1, the turns' 6, the knees' 1, the folds' 2, the angular momentum's 3 and the hands' 6. */
#define WBC_STEP_N 48
#define WBC_STEP_D 32
#define WBC_STEP_C 12
#define WBC_STEP_U (WBC_STEP_D + (3 * WBC_STEP_C))
#define WBC_STEP_R ((2 * WBC_STEP_U) + (2 * WBC_STEP_D) + (WBC_STEP_D - 12) + 21)
/** The workspace's doubles: the upright step's, and the closed chains' QP's (wbc_chain_qp.c) with its maps and rows. */
#define WBC_STEP_WORK ((8 * WBC_STEP_N * WBC_STEP_U) + (14 * WBC_STEP_U * WBC_STEP_U) + (2 * WBC_STEP_R * WBC_STEP_U)    \
                       + (WBC_STEP_U * WBC_STEP_C) + (2 * WBC_STEP_C) + (2 * WBC_STEP_D * WBC_STEP_U) + (2 * WBC_STEP_U) \
                       + (3 * WBC_STEP_D) + WBC_STEP_N + WBC_QP_WORK(WBC_STEP_U, WBC_QP_M)                               \
                       + (24 * WBC_STEP_U * WBC_STEP_U) + (3 * WBC_QP_M * WBC_STEP_U))

/** The step: the robot's body and machine.stack.wrench's constants laid once; what is sensed of the
    robot (machine.stack.wbc.sense) and what is asked (machine.stack.wbc.step's ask) pointed at or
    copied each call; what it answers. */
/** The robot's rows' groups, in the order they are laid (machine.stack.wrench.GROUPS). */
#define WBC_STEP_GROUPS 11
/** Standing-leg SVD damping floor (`solve-dynamically-consistent-nullspace`), axial chest yaw column,
    and striding CoM-null face give (`machine.stack.wrench`, `machine.stack.rounds`). */
#define WBC_STEP_STANCE_DAMP 1e-4
#define WBC_STEP_CHEST_COL (12 + 2)
#define WBC_STEP_COM_GIVE 1e-3

typedef struct
{
  /* the robot's body, laid once: dofs, driven, unknowns before the contacts (NU), each driven joint's
     dof, each leg's six and each knee among the driven, its upper body's, the held dofs, the
     passive and the active, the parallel pairs; the master insert's buffers (machine.stack.wbc.Body's
     buffers): each one's driven joint, stop rad and side, 1 a low end; their width rad,
     stiffness 1/s^2, damping 1/s and reach s */
  int           n;
  int           nd;
  int           nu0;
  int           nupper;
  int           nheld;
  int           npass;
  int           nact;
  int           npairs;
  int           nbuffers;
  int           act[WBC_STEP_D];
  int           legs[2][6];
  int           knees[2];
  int           upper[WBC_STEP_D];
  int           held[WBC_STEP_N];
  int           passive[WBC_STEP_N];
  int           active[WBC_STEP_N];
  int           pairs[WBC_STEP_D][2];
  int           rounds;            /**< a stride's faces' rounds; padded explicit */
  int           rounds_pad;
  int           buffer_at[2 * WBC_STEP_D];
  int           sides[WBC_STEP_D]; /**< each upper drive's side (machine.stack.wrench.SIDES); the robot's hands' first patch
                                                (machine.senses.borne.CARPAL), a side's CARPAL on */
  int           carpal;
  double        buffer_stop[2 * WBC_STEP_D];
  double        buffer_side[2 * WBC_STEP_D];
  double        buffer[4];
  double        mass;
  double        moment[WBC_STEP_U];
  double        room[2];
  double        arms[WBC_STEP_D];
  double        stilled[WBC_STEP_D]; /**< 1 an upper drive held where it is asked (machine.stack.wrench.STILLED) */
  double        yaw_m;
  double        damp2;
  double        w_com;
  double        w_turn;
  double        w_swing;
  double        w_knee;
  double        w_posture;
  double        w_height;
  double        w_moment;
  double        w_fold;
  double        w_stop;
  double        w_part;
  double        w_air;
  double        w_pin;
  double        w_keep;
  double        w_still;
  double        grow_n;
  double        ridge;
  double        contact_k;
  double        height_band;
  double        held_k;
  double        momentum_k;
  double        mu;
  double        g;
  double        slide_m_s;
  double        posture_kd[2];
  double        swing_kd[2];
  double        turn_kd[2];
  double        hand_kd[2]; /**< a fist's pulled to a point, kp 1/s^2 and kd 1/s (machine.stack.wbc.HAND_KD) */
  double        w_hand;     /**< the hands' rows' weight (machine.stack.wrench.W_HAND) */
  wbc_blas_t    blas;
  /* sensed: M, h, v, q (driven), com, k; each foot's R, quat, J6 (6, n), dJv, sole; the pelvis's
     and the trunk's quat, Jr (3, n), dJr, w; each hand's fist's J (3, n), J' v, point and velocity, the
     robot's left first; each contact's J (3, n), p, dJv, f */
  const double *M;
  const double *h;
  const double *v;
  const double *q;
  const double *com;
  const double *k;
  const double *R[2];
  const double *quat[2];
  const double *J6[2];
  const double *dJv[2];
  const double *sole[2];
  const double *tquat[2];
  const double *Jr[2];
  const double *dJr[2];
  const double *tw[2];
  const double *hJ[2];
  const double *hdJv[2];
  const double *hp[2];
  const double *hv[2];
  int           nc;
  const double *cJ[WBC_STEP_C];
  const double *cp[WBC_STEP_C];
  const double *cdJv[WBC_STEP_C];
  const double *cf[WBC_STEP_C];
  int           cpatch[WBC_STEP_C]; /**< each contact's patch, the segments one surface bears (machine.senses.borne) */
  /* asked */
  int           stance[2];
  int           nturns;
  int           kdot_given;
  int           swing[2];
  int           fold[2];
  int           wep;
  int           let_go[2];
  int           nhands;    /**< the hands pulled to points (machine.stack.wrench's ask['hands']), by side */
  int           hside[2];  /**< each one's side, the robot's left 0 */
  double        hat[2][3]; /**< each one's point, world m */
  double        hspeed[2][3]; /**< each one's point's velocity, world m/s */
  double        hacc[2][3];   /**< each one's point's acceleration, world m/s^2 */
  double        com_acc[3];
  double        turn[2][4];
  double        kdot[3];
  double        settle[2][6];
  double        edge[2];
  double        strides;
  double        borne;
  double        hold;
  double        sat;
  double        mus[2];
  double        rests[2];
  double        slide[3]; /**< the slide the robot's contacts may take, world m/s; what bears it
                                                          off its soles' cap, N; a sliding contact's, the slide's
                                                          governor's; each of its hands' contacts' */
  double        fz_cap;
  double        slid_cap;
  double        hand_cap;
  double        residual; /**< the closed chains' step's complementarity residual answered (wbc_chain.c) */
  double        let_cap[2]; /**< each let-go foot's push's cap, N, the robot's left's first (machine.moves.emancipation) */
  double        let_hold[2]; /**< each let-go foot held still, each leg's share free on
                                                            its open chain's stiffness and damping (ask['open']) */
  double        freed[2];
  double        open_kp;
  double        open_kd;
  double        swing_at[2][3];
  double        swing_speed[2][3];
  double        swing_acc[2][3];
  double        swing_quat[2][4];
  double        fold_knee[2];
  double        fold_rate[2];
  double        fold_acc[2];
  double        knee_rate[2]; /**< each standing knee damped toward: its told rate, its told
                                   acceleration fed through the damper (posed.py) */
  const double *posture;    /* lo, hi: each drive's back-EMF bounds */
  const double *derate;
  const double *clamp;
  const double *wep_nm;
  const double *lo;
  const double *hi;
  /* answered: the drives' torques clipped, every acceleration, each sole's load, its centre of
     pressure where it stands (cop_n of them, none where it bears nothing), each contact's force,
     the share of the ask carried, each drive's load of its clamp, which drives were asked past it */
  double        tau[WBC_STEP_D];
  double        qacc[WBC_STEP_N];
  double        bears[2];
  double        cop[2][2];
  double        forces[WBC_STEP_C][3];
  double        scale;
  double        load[WBC_STEP_D];
  int           cop_n;
  int           cop_none[2];
  int           over[WBC_STEP_D];
  double        work[WBC_STEP_WORK];
  /* the closed chains' step's regime (wbc_chain.c, closed_chain_qp.lisp), after the workspace so its offset keeps
     numpy's alignment: level 2's damping m and level 1's on x, a contact's softness m/s^2 a N, a sticking contact's
     slip bled 1/s, the robot's sled's friction, a patch held from N, an anchor's friction, a held contact's stick
     rows' weight, the forces regularised toward none rad/s^2 a N */
  double        chain_lam;
  double        chain_task_lam;
  double        chain_soft;
  double        chain_bleed;
  double        chain_mu;
  double        chain_hold_n;
  double        chain_anchor_mu;
  double        chain_w_stick;
  double        chain_reg;
  double        chain_nreg;
  int           cbody[WBC_STEP_C]; /**< each contact's body of the robot's own (machine.senses.borne) */
  double        chain_w_turn;      /**< its tasks' weights */
  double        chain_w_swing;
  double        chain_w_posture;
  double        chain_turn_kp; /**< its own gains */
  double        chain_turn_kd;
  double        chain_posture_kp;
  double        chain_posture_kd;
  double        chain_w_twist; /**< the twist told the robot: its weight, its gain 1/s, its speed m/s */
  double        chain_twist_kd;
  double        chain_vx;
  double        chain_wz;          /**< the robot's text turning it, rad/s about up: its sled spun round its seat's
                                        middle (machine.stack.chain_qp.spun) */
  int           chain_free[2]; /**< the robot's feet told free, its heels stepping in turn (machine.law.somatic) */
  double        cgive[WBC_STEP_C]; /**< each contact's give, m/s^2 a N: what bears it as firm as the robot's skin feels it (borne) */
  double        hang[2];           /**< each let-go leg's share hung off a seat - its knee and ankle as gravity
                                         swings them -, damped at hang_rate 1/s (machine.moves.cascade) */
  double        hang_rate;
  const double *cn[WBC_STEP_C]; /**< each contact's normal of what bears it, world (machine.senses.borne._normal) */
  int           chain_held[2][WBC_QP_M]; /**< the rows each level held last pass, warm for the next */
  int           chain_nheld[2];
  int           chain_let[WBC_STEP_C][3]; /**< the contacts (body, patch, ordinal) the plan let
                                                                        go last pass (wbc_chain_qp.c); padded explicit */
  int           chain_nlet;
  int           chain_let_pad;
  double        chain_slide_m_s;            /**< the robot's sled's slide past this speed (kinetic), the static
                                                             sled's soft pin's weight, a slide's normal along the way
                                                             under this (closed-chain-regime) */
  double        chain_w_pin;
  double        chain_tilt;
  double        rows_free[WBC_STEP_GROUPS]; /**< each row group's summed squared weighted residual in the first
                                             answer (machine.stack.wrench.GROUPS) */
  double        soles_free[2][6];           /**< each sole's six unknowns - its wrench where it stands, its
                                                  acceleration where not - in the first answer, the floor
                                                  unbounded, and in the last (machine.stack.wrench.step) */
  double        soles[2][6];
  double        lean; /**< the robot's rise's centre of mass task's weight where its rise's gate holds its closed chains, 0 else
                           (machine.stack.chain.leaned, closed-chain-regime's com-weight) */
  double        kt[WBC_STEP_D]; /**< each drive's torque constant, N m/A (machine.stack.wbc.Body's kt) */
} wbc_step_t;

/** Upright step workspace pointers carved from p->work (wbc_step_rows.c, wbc_step.c). */
typedef struct
{
  double *T;
  double *E;
  double *t0;
  double *a6;
  double *Gm;
  double *P;
  double *full;
  double *full0;
  double *ME;
  double *sumf;
  double *about;
  double *R0;
  double *rhs;
  double *rhs0;
  double *H0;
  double *g0;
  double *kin;
  double *FM;
  double *S;
  double *r;
  double *r0;
  double *part;
  double *spare;
  double *swung;
  double *moment;
  double *whole;
  double *stood;
  double *u;
  double *tau;
  double *tau0;
  double *carried;
  double *qdd;
  double *limit;
  double *row;
  double *rest;
} wbc_step_ws_t;

/** Assemble upright step dynamics, patch constraints, and weighted task rows into H0 and R0 (wbc_step_rows.c). */
int wbc_step_rows(const wbc_step_t *p, const wbc_step_ws_t *ws, const double stance[2], double grounded,
                  const double *want, double *asked, double *felt, double *slips, double *caps, double *borne,
                  int mark[WBC_STEP_GROUPS + 1]);

/** Populate `ws->full` with `WBC_STEP_STANCE_DAMP` on standing legs for Stage 2's CoM-null increment (wbc_step_rows.c). */
int wbc_step_null_full(const wbc_step_t *p, const wbc_step_ws_t *ws, const double stance[2], const double *want);

/** The step on `p`'s laid, sensed and asked: 0, or 1 where numpy would raise LinAlgError. */
int wbc_step(wbc_step_t *p);

/** machine.stack.chain.step (wbc_chain.c): the robot's step in closed chains on `p`'s laid, sensed and asked -
    no sole standing, its tasks and the contacts' forces one QP within friction (wbc_chain_qp.c), the
    robot's posture in its null space: 0, or 1 where numpy would raise. */
int wbc_chain(wbc_step_t *p);
/** machine.stack.chain.tasks (wbc_chain_tasks.c): the rows above posture into R (m x n) and r (m), m returned - the robot's
    pelvis's turn about its own way and up, the robot's trunk's whole, a sole's swing -; the posture's want (nd); jv a 6
    scratch. */
int wbc_chain_tasks(const wbc_step_t *p, double *R, double *r, double *want, double *jv);
/** machine.stack.chain_qp (wbc_chain_qp.c): the robot's step's QP on the matrices wbc_chain.c lays - Minv (np x np),
    Mpg (np x ng), rhs0 (np), the contacts' Jp (3k x np), Jg (3k x ng), Jv and dJv (3k), their frames Q (9k), the
    tasks' RP (m1 x np), RG (m1 x ng) and r, the posture's want (nd), its sled's way `slide` (3, unit level or 0),
    its mass matrix's driven rows over (P, given) MA (nd x (np + ng)), hA (nd), the contacts' driven columns JA (3k x
    nd), its torques' bounds lo and hi (nd) - into x (nd), qddP (np), z (3k, world), tau (nd), the complementarity's
    residual and whether the laws were met, and with nothing asked of its joints (x = 0, the forces kept) qddP0 and
    tau0, the shrink's other end; the rows held kept on p, warm for the next pass; carved from *w on. 0, or 1 where
    numpy would raise. */
/** machine.stack.chain_qp.Maps: level 1's affine maps in u = (x, zeta) - the dofs no drive holds qdd_P = p0 + Px x +
    Pz zeta, the contacts' accelerations in their frames a0 + Ax x + Az zeta, the robot's tasks Rx x + Rz zeta = rr,
    its torques t0 + Tx x + Tz zeta - and the sizes they are laid on. */
typedef struct
{
  int     np;
  int     nd;
  int     nz;
  int     k3;
  int     m1;
  double *p0;
  double *Px;
  double *Pz;
  double *a0;
  double *Ax;
  double *Az;
  double *Rx;
  double *Rz;
  double *rr;
  double *t0;
  double *Tx;
  double *Tz;
} wbc_maps_t;

/** machine.stack.chain_qp.level1 (wbc_chain_rows.c): into H1, g1, G1 (nu x nu, nu), the laws A (m x nu) and b (m),
    m returned - S (k3 x nz) zeta -> z, each contact's unknowns' width, friction, whether its normal is held and its
    tangents stick, its mode (1 a static sled, 2 a kinetic) and the way's tangent in its frame (st, 2), give, Jv and f
    (3k), frames Q, the robot's torques' bounds lo and hi; stops none. -1 where the rows would pass WBC_QP_M. */
int wbc_chain_rows(const wbc_step_t *p, const wbc_maps_t *m, const double *S, const int *width, const double *mu,
                   const int *held, const int *stick, const int *mode, const double *st, const double *Jv, const double *f,
                   const double *Q, const double *lo, const double *hi, double *H1, double *g1, double *G1, double *A,
                   double *b, double **w);
/** machine.stack.chain_qp.solved (wbc_chain_rows.c): u (nu) by the two levels, the rows each held kept on p for the
    next pass, `met` whether level 1's laws were; the held hands' rows `hands` (nh of them) for the posture's
    projector; Jg (k3 x ng). 0, or 1 where numpy would raise. */
int wbc_chain_levels(wbc_step_t *p, const wbc_maps_t *m, const double *H1, const double *g1, const double *G1,
                     const double *A, const double *b, int ma, const double *Jg, int ng, const int *hands, int nh,
                     const double *want, double *u, int *met, double **w);
int wbc_chain_qp(wbc_step_t *p, int np_, int ng, int k3, const double *held, const double *Minv, const double *Mpg,
                 const double *rhs0, const double *Jp, const double *Jg, const double *Jv, const double *dJv,
                 const double *Q, const double *RP, const double *RG, const double *r, int m1, const double *want,
                 const double *slide, const double *MA, const double *hA, const double *JA, const double *lo,
                 const double *hi, double *x, double *qddP, double *z, double *tau, double *residual, int *met,
                 double *qddP0, double *tau0, double **w);

/** machine.stack.shrunk.shrunk (wbc_step.c): how far from tau0 toward tau every drive stays within [lo, hi]. */
double wbc_step_shrunk(int nd, const double *tau, const double *tau0, const double *lo, const double *hi);

/** machine.stack.shrunk.paired / paired_limit (wbc_step.c): a parallel pair's two motor currents and symmetric
    current ceiling, A; single drives stay in N m. */
void wbc_step_paired(int nd, int npairs, const int pairs[][2], const double *kt, const double *tau, double *out);
void wbc_step_paired_limit(int nd, int npairs, const int pairs[][2], const double *kt, const double *limit,
                           double *out);

/** machine.stack.wbc.turn_error: the world-frame rotation vector taking `have` to `want`, rad (wbc_maps.c). */
void wbc_step_turn_error(const wbc_blas_t *l, const double want[4], const double have[4], double out[3]);

/** machine.stack.within.stage1_turn1: `turn1` with its world-up yaw replaced by `turn0`'s (`wbc_maps.c`). */
void wbc_step_stage1_turn(const double turn0[4], const double turn1[4], double out[4]);

/** machine.stack.wrench._maps (wbc_maps.c): qdd = T base + E u + t0, each swinging sole's asked a6 and whether asked; 0
    or 1 where numpy would raise. */
int wbc_step_maps(const wbc_step_t *p, const double *want, double *T, double *E, double *t0, double *a6,
                  double asked[2], int nu, double *work);
int wbc_step_maps_damped(const wbc_step_t *p, double stance_damp2, const double *want, double *T, double *E,
                         double *t0, double *a6, double asked[2], int nu, double *work);

/** machine.stack.within.within: the unknowns `at` (nu) for the rows' normal matrix H0 and right-hand side g0, the
    contacts' held rows (S (4, nu) and r (4) each, nc of them) pressing on what they bear, within each standing
    sole's and each contact's bounds and the robot's height's band lo to hi, by the stack's dual active set
    (wbc_qp.c), each call its own; geo and stride as machine.stack.wrench lays them. 0 or 1 raised. */
typedef struct
{
  int           nu; /**< inner: both soles stand, their inner wrench kept least */
  int           k3;
  int           inner;
  const double *moment;
  const double *part;
  const double *up;
  const double *lift;
  const double *stance;
  const double *caps;
  const double *slips;
  const double *frames[2];
  const double *about;                /**< the support's moment about the centre of mass and its force, rows (3, nu) */
  const double *sumf;
  const double *full;                 /**< inputs for lazy kinetic metric (built when taken needs it) */
  const double *swung;
  const double *spare;
  double       *kinetic;              /**< kinetic metric (nu x nu) and scratch FM (nu x n) */
  double       *fm;
  int           kin_ready;            /**< 1 once kinetic metric is populated for this step */
  double        mass;                 /**< give: the share of a contact's push the robot's own to plan */
  double        grounded;
  double        strides;
  double        edges[2];
  double        mu[2];
  double        give;
} wbc_geo_t;

/** machine.stack.wrench._patch: each contact's four rows (S, 4 a contact, r and r0): its point held still, along its
    up alone where it slides along the floor's plane past slide_m_s along the said slide, and its patch's normal
    force split as felt,
    its share pinned; what it feels along the patch's normal told (`felt`, N, nc) and its slip (`slips`, 3 a
    contact: sliding, along the world's x and z; wbc_patch.c). */
void wbc_patch_rows(const wbc_step_t *p, int n, int nu, int nc, const double *full, const double *full0, double *S,
                    double *r, double *r0, double *felt, double *slips);

/** machine.stack.wrench._patches' caps: what bears the robot off its soles capped as asked (fz_cap), a
    sliding contact by the slide's governor too (slid_cap), each contact at its share of it as felt (`felt`) over
    every patch; the robot's hands' each at hand_cap, and each side whose hand bears told (`borne`, 3: left, right,
    none). */
void wbc_patch_caps(const wbc_step_t *p, int nc, const double *felt, const double *slips, double *caps, double *borne);

int wbc_within(wbc_step_t *p, wbc_geo_t *geo, const double *H0, const double *g0, const double *S,
               const double *r, const double *bears, double lo, double hi, double *at, double *first, double *work);

/** `wbc_within` holding 3D centre-of-mass acceleration `sc @ u = ac` (`machine.stack.within.within_com`). */
int wbc_within_com(wbc_step_t *p, wbc_geo_t *geo, const double *H0, const double *g0, const double *u1,
                   const double *sc, const double ac[3], const double *S, const double *r, const double *bears,
                   double *at, double *work);

/** `machine.stack.rounds.faced` on standing soles' wrenches (`wbc_rounds_taken.c`). */
void wbc_rounds_faced(const wbc_step_t *p, const wbc_geo_t *g, const double *u, double *out, double past[12],
                      double share[12], double dirs[2][2]);

/** Striding inertia-metric projection onto cone and height faces (wbc_rounds_taken.c); 0 or 1 raised. */
int wbc_rounds_taken(const wbc_step_t *p, wbc_geo_t *g, const double *restrict u0, double lo, double hi,
                     double *restrict at, double *work);

/** Striding inertia-metric projection holding 3D centre-of-mass acceleration `sc @ u = ac` (wbc_rounds_taken.c). */
int wbc_rounds_taken_com(const wbc_step_t *p, wbc_geo_t *g, const double *restrict u0, const double *restrict u1,
                         const double *restrict sc, const double ac[3], double *restrict at, double *work);

#endif
