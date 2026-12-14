/** wbc_step.h - the robot's whole body's step on the host (wbc_step.c, wbc_rounds.c): machine.stack.wrench.step,
    numpy's arithmetic and numpy's own OpenBLAS (wbc_blas.h) operation for operation - its law's
    step the same bit for bit, where wbc_wrench.c is the firmware's own. Portable C11, the
    host's alone. */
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
#define WBC_STEP_U (WBC_STEP_D + 3 * WBC_STEP_C)
#define WBC_STEP_R (2 * WBC_STEP_U + 2 * WBC_STEP_D + (WBC_STEP_D - 12) + 21)
/** The workspace's doubles: the upright step's, and the closed chains' QP's (wbc_chain_qp.c) with its maps and rows. */
#define WBC_STEP_WORK (8 * WBC_STEP_N * WBC_STEP_U + 14 * WBC_STEP_U * WBC_STEP_U + 2 * WBC_STEP_R * WBC_STEP_U \
                       + WBC_STEP_U * WBC_STEP_C + 2 * WBC_STEP_C + 2 * WBC_STEP_D * WBC_STEP_U + 2 * WBC_STEP_U    \
                       + 3 * WBC_STEP_D + WBC_STEP_N + WBC_QP_WORK(WBC_STEP_U, WBC_QP_M)                             \
                       + 24 * WBC_STEP_U * WBC_STEP_U + 3 * WBC_QP_M * WBC_STEP_U)

/** The step: the robot's body and machine.stack.wrench's constants laid once; what is sensed of the
    robot (machine.stack.wbc.sense) and what is asked (machine.stack.wbc.step's ask) pointed at or
    copied each call; what it answers. */
/** The robot's rows' groups, in the order they are laid (machine.stack.wrench.GROUPS). */
#define WBC_STEP_GROUPS 11

typedef struct
{
  /* the robot's body, laid once: dofs, driven, unknowns before the contacts (NU), each driven joint's
     dof, each leg's six and each knee among the driven, its upper body's, the held dofs, the
     passive and the active, the parallel pairs; the master insert's buffers (machine.stack.wbc.Body's
     buffers): each one's driven joint, stop rad and side, 1 a low end; their width rad,
     stiffness 1/s^2, damping 1/s and reach s */
  int           n, nd, nu0, nupper, nheld, npass, nact, npairs, nbuffers;
  int           act[WBC_STEP_D], legs[2][6], knees[2], upper[WBC_STEP_D];
  int           held[WBC_STEP_N], passive[WBC_STEP_N], active[WBC_STEP_N], pairs[WBC_STEP_D][2];
  int           rounds, rounds_pad, buffer_at[2 * WBC_STEP_D]; /**< a stride's faces' rounds; padded explicit */
  int           sides[WBC_STEP_D], carpal; /**< each upper drive's side (machine.stack.wrench.SIDES); the robot's hands' first patch
                                                (machine.senses.borne.CARPAL), a side's CARPAL on */
  double        buffer_stop[2 * WBC_STEP_D], buffer_side[2 * WBC_STEP_D], buffer[4];
  double        mass, moment[WBC_STEP_U], room[2], arms[WBC_STEP_D], yaw_m, damp2;
  double        w_com, w_turn, w_swing, w_knee, w_posture, w_height, w_moment, w_fold, w_stop, w_part, w_air;
  double        w_pin, w_keep, w_still, grow_n, ridge, contact_k, height_band, held_k, momentum_k, mu, g, slide_m_s;
  double        posture_kd[2], swing_kd[2], turn_kd[2];
  double        hand_kd[2]; /**< a fist's pulled to a point, kp 1/s^2 and kd 1/s (machine.stack.wbc.HAND_KD) */
  double        w_hand;     /**< the hands' rows' weight (machine.stack.wrench.W_HAND) */
  wbc_blas_t    blas;
  /* sensed: M, h, v, q (driven), com, k; each foot's R, quat, J6 (6, n), dJv, sole; the pelvis's
     and the trunk's quat, Jr (3, n), dJr, w; each hand's fist's J (3, n), J' v, point and velocity, the
     robot's left first; each contact's J (3, n), p, dJv, f */
  const double *M, *h, *v, *q, *com, *k;
  const double *R[2], *quat[2], *J6[2], *dJv[2], *sole[2];
  const double *tquat[2], *Jr[2], *dJr[2], *tw[2];
  const double *hJ[2];
  const double *hdJv[2];
  const double *hp[2];
  const double *hv[2];
  int           nc;
  const double *cJ[WBC_STEP_C], *cp[WBC_STEP_C], *cdJv[WBC_STEP_C], *cf[WBC_STEP_C];
  int           cpatch[WBC_STEP_C]; /**< each contact's patch, the segments one surface bears (machine.senses.borne) */
  /* asked */
  int           stance[2], nturns, kdot_given, swing[2], fold[2], wep, let_go[2];
  int           nhands;    /**< the hands pulled to points (machine.stack.wrench's ask['hands']), by side */
  int           hside[2];  /**< each one's side, the robot's left 0 */
  double        hat[2][3]; /**< each one's point, world m */
  double        com_acc[3], turn[2][4], kdot[3], settle[2][6], edge[2], strides, borne, hold, sat, mus[2], rests[2];
  double        slide[3], fz_cap, slid_cap, hand_cap; /**< the slide the robot's contacts may take, world m/s; what bears it
                                                          off its soles' cap, N; a sliding contact's, the slide's
                                                          governor's; each of its hands' contacts' */
  double        residual; /**< the closed chains' step's complementarity residual answered (wbc_chain.c) */
  double        let_cap[2]; /**< each let-go foot's push's cap, N, the robot's left's first (machine.moves.emancipation) */
  double        let_hold[2], freed[2], open_kp, open_kd; /**< each let-go foot held still, each leg's share free on
                                                            its open chain's stiffness and damping (ask['open']) */
  double        swing_at[2][3], swing_speed[2][3], swing_acc[2][3], swing_quat[2][4];
  double        fold_knee[2], fold_rate[2], fold_acc[2], knee_rate[2];
  const double *posture, *derate, *clamp, *wep_nm, *lo, *hi; /* lo, hi: each drive's back-EMF bounds */
  /* answered: the drives' torques clipped, every acceleration, each sole's load, its centre of
     pressure where it stands (cop_n of them, none where it bears nothing), each contact's force,
     the share of the ask carried, each drive's load of its clamp, which drives were asked past it */
  double        tau[WBC_STEP_D], qacc[WBC_STEP_N], bears[2], cop[2][2], forces[WBC_STEP_C][3], scale;
  double        load[WBC_STEP_D];
  int           cop_n, cop_none[2], over[WBC_STEP_D];
  double        work[WBC_STEP_WORK];
  /* the closed chains' step's regime (wbc_chain.c, closed_chain_qp.lisp), after the workspace so its offset keeps
     numpy's alignment: level 2's damping m and level 1's on x, a contact's softness m/s^2 a N, a sticking contact's
     slip bled 1/s, the robot's sled's friction, a patch held from N, an anchor's friction, a held contact's stick
     rows' weight, the forces regularised toward none rad/s^2 a N */
  double        chain_lam, chain_task_lam, chain_soft, chain_bleed, chain_mu, chain_hold_n;
  double        chain_anchor_mu, chain_w_stick, chain_reg, chain_nreg;
  int           cbody[WBC_STEP_C]; /**< each contact's body of the robot's own (machine.senses.borne) */
  double        chain_w_turn, chain_w_swing, chain_w_posture; /**< its tasks' weights */
  double        chain_turn_kp, chain_turn_kd, chain_posture_kp, chain_posture_kd; /**< its own gains */
  double        chain_w_twist, chain_twist_kd, chain_vx; /**< the twist told the robot: its weight, its gain 1/s, its speed m/s */
  int           chain_free[2]; /**< the robot's feet told free, its heels stepping in turn (machine.law.somatic) */
  double        cgive[WBC_STEP_C]; /**< each contact's give, m/s^2 a N: what bears it as firm as the robot's skin feels it (borne) */
  double        hang[2], hang_rate; /**< each let-go leg's share hung off a seat - its knee and ankle as gravity
                                         swings them -, damped at hang_rate 1/s (machine.moves.cascade) */
  const double *cn[WBC_STEP_C]; /**< each contact's normal of what bears it, world (machine.senses.borne._normal) */
  int           chain_held[2][WBC_QP_M], chain_nheld[2]; /**< the rows each level held last pass, warm for the next */
  int           chain_let[WBC_STEP_C][3], chain_nlet, chain_let_pad; /**< the contacts (body, patch, ordinal) the plan let
                                                                        go last pass (wbc_chain_qp.c); padded explicit */
  double        chain_slide_m_s, chain_w_pin, chain_tilt; /**< the robot's sled's slide past this speed (kinetic), the static
                                                             sled's soft pin's weight, a slide's normal along the way
                                                             under this (closed-chain-regime) */
  double        rows_free[WBC_STEP_GROUPS]; /**< each row group's summed squared weighted residual in the first
                                             answer (machine.stack.wrench.GROUPS) */
  double        soles_free[2][6], soles[2][6]; /**< each sole's six unknowns - its wrench where it stands, its
                                                  acceleration where not - in the first answer, the floor
                                                  unbounded, and in the last (machine.stack.wrench.step) */
  double        lean; /**< the robot's rise's centre of mass task's weight where its rise's gate holds its closed chains, 0 else
                           (machine.stack.chain.leaned, closed-chain-regime's com-weight) */
  double        kt[WBC_STEP_D]; /**< each drive's torque constant, N m/A (machine.stack.wbc.Body's kt) */
} wbc_step_t;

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
  int     np, nd, nz, k3, m1;
  double *p0, *Px, *Pz, *a0, *Ax, *Az, *Rx, *Rz, *rr, *t0, *Tx, *Tz;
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

/** machine.stack.wrench._maps (wbc_maps.c): qdd = T base + E u + t0, each swinging sole's asked a6 and whether asked; 0
    or 1 where numpy would raise. */
int wbc_step_maps(const wbc_step_t *p, const double *want, double *T, double *E, double *t0, double *a6,
                  double asked[2], int nu, double *work);

/** machine.stack.within.within: the unknowns `at` (nu) for the rows' normal matrix H0 and right-hand side g0, the
    contacts' held rows (S (4, nu) and r (4) each, nc of them) pressing on what they bear, within each standing
    sole's and each contact's bounds and the robot's height's band lo to hi, by the stack's dual active set
    (wbc_qp.c), each call its own; geo and stride as machine.stack.wrench lays them. 0 or 1 raised. */
typedef struct
{
  int           nu, k3, inner; /**< inner: both soles stand, their inner wrench kept least */
  const double *moment, *part, *up, *lift, *stance, *caps, *slips, *frames[2];
  const double *about, *sumf; /**< the support's moment about the centre of mass and its force, rows (3, nu) */
  const double *full, *swung, *spare; /**< inputs for lazy kinetic metric (built when taken needs it) */
  double       *kinetic, *fm;         /**< kinetic metric (nu x nu) and scratch FM (nu x n) */
  int           kin_ready;            /**< 1 once kinetic metric is populated for this step */
  double        mass, grounded, strides, edges[2], mu[2], give; /**< give: the share of a contact's push the robot's own to plan */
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

#endif
