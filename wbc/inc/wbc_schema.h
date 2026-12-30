/** wbc_schema.h - the robot's 22-capsule body schema on the room (proprioceptive_body_schema.lisp):
    18 body capsules and 4 spliced payload slots on 64-byte aligned SoA arrays, 3 foliated SDF slabs,
    exact piecewise-analytic tapered-capsule-to-OBB clearance, affordance contact permeability windows,
    Khatib dynamically-consistent contact and ankle-null ECBF QP, and balance-bus spillover.
    Portable C11, the host's alone. */
#ifndef WBC_SCHEMA_H
#define WBC_SCHEMA_H

#include "wbc.h"
#include "wbc_blas.h"
#include "wbc_qp.h"

#include <stdint.h>

/** Schema sizes (anatomical-capsule-schema, configure-foliated-sdf-bands). */
#define WBC_SCHEMA_BODY 18
#define WBC_SCHEMA_PAYLOAD 4
#define WBC_SCHEMA_CAPS (WBC_SCHEMA_BODY + WBC_SCHEMA_PAYLOAD)
#define WBC_SCHEMA_SLABS 3
#define WBC_SCHEMA_CRURAL 8
#define WBC_SCHEMA_ANKLES 4
#define WBC_SCHEMA_SKIN 20
#define WBC_SCHEMA_MAX_BOXES 256
#define WBC_SCHEMA_MAX_ROWS 32
#define WBC_SCHEMA_MAX_CONTACTS 36
#define WBC_SCHEMA_MAX_SYN 12
#define WBC_SCHEMA_QP_N (WBC_SCHEMA_MAX_SYN + WBC_SCHEMA_MAX_ROWS)
#define WBC_SCHEMA_QP_M ((2 * WBC_SCHEMA_MAX_ROWS) + (2 * WBC_SCHEMA_MAX_SYN))
#define WBC_SCHEMA_QP_WORK WBC_QP_WORK(WBC_SCHEMA_QP_N, WBC_SCHEMA_QP_M)

/** Box permeability modes passed into `wbc_schema_room_step`. */
#define WBC_SCHEMA_PERM_FULL 0U
#define WBC_SCHEMA_PERM_RAMP 1U
#define WBC_SCHEMA_PERM_OPEN 2U

/** One carried payload capsule spliced onto a robot link (splice-carried-payload-envelope). */
typedef struct
{
  double p0[3];
  double p1[3];
  double r0;
  double r1;
  int    link;
  int    source_slot;
} wbc_schema_payload_t;

/** Box kind codes for permeability gating. */
#define WBC_SCHEMA_KIND_PLAIN 0U
#define WBC_SCHEMA_KIND_DOOR 1U

/** Door permeability codes for `wbc_schema_in_t.door_open` (1 push leaf, 2 ramp tall ajar frame). */
#define WBC_SCHEMA_DOOR_PUSH 1
#define WBC_SCHEMA_DOOR_AJAR 2

/** Inputs to one room-schema shield evaluation pass. */
typedef struct
{
  const double               *base;
  const double               *q;
  const double               *v;
  const double               *M;
  const double               *qacc0;
  const double               *tau0;
  const double               *lo;
  const double               *hi;
  const double               *bemf_lo;
  const double               *bemf_hi;
  const double               *jc;
  const double               *box_c;
  const double               *box_h;
  const double               *box_r;
  const int                  *box_slot;
  const uint8_t              *box_kind;
  const uint8_t              *box_perm;
  const uint8_t              *cap_yield;
  const double               *skin_touch;
  const wbc_schema_payload_t *payloads;
  const int                  *act;
  const int                  *ankles;
  double                      floor_y;
  double                      kp;
  double                      kd;
  double                      floor_room;
  double                      influence;
  double                      horizon;
  double                      approach_window;
  double                      priority_ratio;
  double                      damp;
  double                      alpha;
  double                      spill_kg;
  double                      slab_lo[WBC_SCHEMA_SLABS];
  double                      slab_hi[WBC_SCHEMA_SLABS];
  double                      step_min_m;
  double                      furn_max_h;
  double                      surprise_n;
  int                         n_c;
  int                         n_box;
  int                         npayload;
  int                         target_slot;
  int                         furn_mode;
  int                         door_open;
} wbc_schema_in_t;

/** Outputs from one room-schema shield evaluation pass. */
typedef struct
{
  double  tau[WBC_DRIVEN];
  double  dtau[WBC_DRIVEN];
  double  qacc[WBC_N];
  double  dqdd[WBC_N];
  double  com_acc[3];
  double  lse_d;
  double  min_d;
  double  crural_d[WBC_SCHEMA_CRURAL];
  double  crural_n[WBC_SCHEMA_CRURAL * 3];
  double  row_d[WBC_SCHEMA_MAX_ROWS];
  double  row_h[WBC_SCHEMA_MAX_ROWS];
  double  row_spill[WBC_SCHEMA_MAX_ROWS];
  double  row_kkt[WBC_SCHEMA_MAX_ROWS];
  double  row_n[WBC_SCHEMA_MAX_ROWS * 3];
  int     row_cap[WBC_SCHEMA_MAX_ROWS];
  int     row_box[WBC_SCHEMA_MAX_ROWS];
  uint8_t cap_slab[WBC_SCHEMA_CAPS];
  uint8_t box_slab[WBC_SCHEMA_MAX_BOXES];
  int     n_rows;
  int     n_held;
  int     evaded;
  int     spare_out;
} wbc_schema_out_t;

/** 64-byte aligned SoA workspace for the 22-capsule body schema and Khatib ankle-null QP. */
typedef struct
{
  _Alignas(64) double  p0[WBC_SCHEMA_CAPS * 3];
  _Alignas(64) double  p1[WBC_SCHEMA_CAPS * 3];
  _Alignas(64) double  lp0[WBC_SCHEMA_CAPS * 3];
  _Alignas(64) double  lp1[WBC_SCHEMA_CAPS * 3];
  _Alignas(64) double  r0[WBC_SCHEMA_CAPS];
  _Alignas(64) double  r1[WBC_SCHEMA_CAPS];
  _Alignas(64) double  mid[WBC_SCHEMA_CAPS * 3];
  _Alignas(64) double  hlen[WBC_SCHEMA_CAPS];
  int                  cap_link[WBC_SCHEMA_CAPS];
  int                  cap_link1[WBC_SCHEMA_CAPS];
  int                  cap_source[WBC_SCHEMA_CAPS];
  uint8_t              cap_on[WBC_SCHEMA_CAPS];
  uint8_t              cap_slab[WBC_SCHEMA_CAPS];
  uint8_t              box_slab[WBC_SCHEMA_MAX_BOXES];
  uint8_t              box_mode[WBC_SCHEMA_MAX_BOXES];
  wbc_body_t           body;
  _Alignas(64) double  row_j[WBC_SCHEMA_MAX_ROWS * WBC_N];
  _Alignas(64) double  row_short[WBC_SCHEMA_MAX_ROWS];
  _Alignas(64) double  row_rate[WBC_SCHEMA_MAX_ROWS];
  _Alignas(64) double  row_h[WBC_SCHEMA_MAX_ROWS];
  _Alignas(64) double  row_d[WBC_SCHEMA_MAX_ROWS];
  _Alignas(64) double  row_n[WBC_SCHEMA_MAX_ROWS * 3];
  int                  row_cap[WBC_SCHEMA_MAX_ROWS];
  int                  row_box[WBC_SCHEMA_MAX_ROWS];
  int                  n_rows;
  int                  spare_rows;
  _Alignas(64) double  minv[WBC_N * WBC_N];
  _Alignas(64) double  nc[WBC_N * WBC_N];
  _Alignas(64) double  phi[WBC_N * WBC_DRIVEN];
  _Alignas(64) double  jc_minv[WBC_SCHEMA_MAX_CONTACTS * WBC_N];
  _Alignas(64) double  lam[WBC_SCHEMA_MAX_CONTACTS * WBC_SCHEMA_MAX_CONTACTS];
  _Alignas(64) double  lam_x[WBC_SCHEMA_MAX_CONTACTS * WBC_N];
  _Alignas(64) double  at_mat[WBC_SCHEMA_MAX_SYN * WBC_SCHEMA_ANKLES];
  _Alignas(64) double  qr_q[WBC_SCHEMA_MAX_SYN * WBC_SCHEMA_MAX_SYN];
  _Alignas(64) double  qr_r[WBC_SCHEMA_MAX_SYN * WBC_SCHEMA_ANKLES];
  _Alignas(64) double  z_mat[WBC_SCHEMA_MAX_SYN * WBC_SCHEMA_MAX_SYN];
  _Alignas(64) double  jz[WBC_SCHEMA_MAX_ROWS * WBC_SCHEMA_MAX_SYN];
  _Alignas(64) double  h_qp[WBC_SCHEMA_QP_N * WBC_SCHEMA_QP_N];
  _Alignas(64) double  g_qp[WBC_SCHEMA_QP_N];
  _Alignas(64) double  a_qp[WBC_SCHEMA_QP_M * WBC_SCHEMA_QP_N];
  _Alignas(64) double  b_qp[WBC_SCHEMA_QP_M];
  _Alignas(64) double  x_qp[WBC_SCHEMA_QP_N];
  _Alignas(64) double  u_qp[WBC_SCHEMA_QP_N + WBC_SCHEMA_QP_M];
  int                  act_qp[WBC_SCHEMA_QP_N + WBC_SCHEMA_QP_M];
  _Alignas(64) double  solve_work[2 * WBC_N * (WBC_N + WBC_N)];
  _Alignas(64) double  qp_work[WBC_SCHEMA_QP_WORK];
} wbc_schema_t;

/** Initialize the 18 body capsules' static room geometry and link indices in `ws`. */
void wbc_schema_init(wbc_schema_t *ws);

/** Pose the 18 body capsules and `npayload` (0..4) spliced payload capsules into world coordinates. */
void wbc_schema_pose(wbc_schema_t *ws, const wbc_frame_t *base, const double q[WBC_N - 6],
                     const wbc_schema_payload_t *payloads, int npayload);

/** Exact piecewise-analytic tapered-capsule-to-OBB clearance, world outward normal `out[0..2]`
    (from box to capsule), and axis parameter `out[3]` in [0, 1]. */
double wbc_schema_cap_box(const double p0[3], const double p1[3], const double rad[2], const double c[3],
                          const double h[3], const double R[9], double out[4]);

/** Evaluate the 22-capsule foliated room schema, Khatib ankle-null ECBF QP, and balance-bus spillover.
    Returns 0 on success. */
int wbc_schema_room_step(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                         wbc_schema_out_t *out);

/** Internal geometry helpers (wbc_schema_geom.c). */
uint8_t wbc_schema_slab_mask(double y_lo, double y_hi, const double s_lo[WBC_SCHEMA_SLABS],
                             const double s_hi[WBC_SCHEMA_SLABS]);
void    wbc_schema_rot3(const double R[9], const double v[3], int bt, double out[3]);
int     wbc_schema_broadphase(const double mid[3], double bound, const double c[3], const double h[3],
                              const double R[9]);
double  wbc_schema_cap_cap(const wbc_schema_t *ws, int ci, int cj, double n_out[3], double st[2]);

/** Internal helper (wbc_schema_qp.c): Khatib contact + ankle-null QP solve and balance-bus spillover. */
int wbc_schema_solve_qp(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                        wbc_schema_out_t *out);

#endif
