/** wbc_schema.c - 22-capsule body schema posing, 3-slab foliation, exact capsule-OBB clearance,
    and ECBF row assembly in qvel coordinates (wbc_schema.h). Portable C11, the host's alone. */
#include "wbc_schema.h"
#include "wbc_libm.h"
#include "wbc_np.h"

#include <math.h>
#include <string.h>

/** Static `wbc_body_t` link indices for the 18 body capsules' p0 and p1 endpoints (CAP_LINKS, CAP_LINKS1). */
static const int CAP_LINKS[WBC_SCHEMA_BODY] = {
  25, 34, 21, 30, 20, 29, 0, 3, 3, 5, 9, 14, 10, 15, 11, 16, 21, 30
};
static const int CAP_LINKS1[WBC_SCHEMA_BODY] = {
  25, 34, 21, 30, 20, 29, 0, 3, 3, 5, 9, 14, 10, 15, 12, 17, 21, 30
};

/** Crural capsule indices exported for foothold sensitivity (foot, shank, thigh, knee). */
static const int CRURAL_IDX[WBC_SCHEMA_CRURAL] = {0, 1, 2, 3, 4, 5, 16, 17};

/** Primary and secondary `edge.SKIN` indices per body capsule, plus secondary `wbc_body_t` link. */
static const int CAP_SKIN0[WBC_SCHEMA_BODY] = {
  10, 18, 9, 17, 8, 16, 0, 1, 1, 3, 4, 12, 5, 13, 6, 14, 9, 17
};
static const int CAP_SKIN1[WBC_SCHEMA_BODY] = {
  11, 19, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 7, 15, -1, -1
};
static const int CAP_SLINK1[WBC_SCHEMA_BODY] = {
  26, 35, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 12, 17, -1, -1
};

/** Room-envelope local endpoints p0 (m) of the 18 body capsules (capsules.ROOM_P0). */
static const double BODY_P0[WBC_SCHEMA_BODY][3] = {
  {0.0, -0.03, -0.01}, {0.0, -0.03, -0.01}, {0.0, -0.04, 0.0}, {0.0, -0.04, 0.0},
  {0.012, -0.04, 0.022}, {-0.012, -0.04, 0.022}, {-0.07, -0.012, -0.02}, {-0.032, 0.0, 0.0},
  {-0.052, 0.26, 0.0}, {0.0, 0.095, 0.012}, {0.0, -0.02, 0.0}, {0.0, -0.02, 0.0},
  {0.0, -0.02, 0.0}, {0.0, -0.02, 0.0}, {0.0, -0.07, 0.01}, {0.0, -0.07, 0.01},
  {0.0, -0.02, 0.02}, {0.0, -0.02, 0.02}
};

/** Room-envelope local endpoints p1 (m) of the 18 body capsules (hand-carpal p1 in left/right_gripper frame). */
static const double BODY_P1[WBC_SCHEMA_BODY][3] = {
  {0.0, -0.03, 0.072}, {0.0, -0.03, 0.072}, {0.0, -0.33, 0.0}, {0.0, -0.33, 0.0},
  {0.0, -0.36, 0.0}, {0.0, -0.36, 0.0}, {0.07, -0.012, -0.02}, {0.032, 0.0, 0.0},
  {0.052, 0.26, 0.0}, {0.0, 0.095, 0.012}, {0.0, -0.26, 0.0}, {0.0, -0.26, 0.0},
  {0.0, -0.23, 0.0}, {0.0, -0.23, 0.0}, {0.0, -0.06, 0.0}, {0.0, -0.06, 0.0},
  {0.0, 0.02, 0.02}, {0.0, 0.02, 0.02}
};

/** Room-envelope radii r0, r1 (m) of the 18 body capsules (capsules.ROOM_R0, ROOM_R1). */
static const double BODY_R0[WBC_SCHEMA_BODY] = {
  0.045, 0.045, 0.05, 0.05, 0.072, 0.072, 0.095, 0.07, 0.078,
  0.085, 0.034, 0.034, 0.025, 0.025, 0.03, 0.03, 0.05, 0.05
};

static const double BODY_R1[WBC_SCHEMA_BODY] = {
  0.045, 0.045, 0.036, 0.036, 0.058, 0.058, 0.095, 0.07, 0.078,
  0.085, 0.034, 0.034, 0.025, 0.025, 0.014, 0.014, 0.05, 0.05
};

/** Braking reach floor (m/s^2) guarding division in `v^2 / (2 a)`. */
#define SCHEMA_REACH_MIN 1e-9
/** Contact-proximity yield gate multiple of `floor_room` (28 mm at 14 mm floor). */
#define SCHEMA_YIELD_MULT 2.0
/** First non-crural capsule index (`pelvic-girdle`) and crural knee capsule indices. */
#define CAP_UPPER_FIRST 6
#define CAP_KNEE_L 16
#define CAP_KNEE_R 17

/** Running minimum and LSE accumulator across room boxes. */
typedef struct
{
  double min_d;
  double lse_sum;
  int    lse_n;
} lse_acc_t;

void wbc_schema_init(wbc_schema_t *ws)
{
  (void)memset(ws, 0, sizeof(*ws));
  for (int i = 0; i < WBC_SCHEMA_BODY; i++)
  {
    ws->cap_link[i] = CAP_LINKS[i];
    ws->cap_link1[i] = CAP_LINKS1[i];
    ws->cap_source[i] = -1;
    ws->cap_on[i] = 1U;
    ws->r0[i] = BODY_R0[i];
    ws->r1[i] = BODY_R1[i];
    for (int k = 0; k < 3; k++)
    {
      ws->lp0[(3 * i) + k] = BODY_P0[i][k];
      ws->lp1[(3 * i) + k] = BODY_P1[i][k];
    }
  }
  for (int i = WBC_SCHEMA_BODY; i < WBC_SCHEMA_CAPS; i++)
  {
    ws->cap_link[i] = -1;
    ws->cap_link1[i] = -1;
    ws->cap_source[i] = -1;
    ws->cap_on[i] = 0U;
  }
}

/** Pose one capsule `i` from local endpoints into world endpoints, midpoint, and bounding reach. */
static void pose_cap(wbc_schema_t *ws, int i)
{
  double *p0 = &ws->p0[3 * i];
  double *p1 = &ws->p1[3 * i];
  double *mid = &ws->mid[3 * i];
  double  l2 = 0.0;

  wbc_body_point(&ws->body, ws->cap_link[i], &ws->lp0[3 * i], p0);
  wbc_body_point(&ws->body, ws->cap_link1[i], &ws->lp1[3 * i], p1);
  for (int k = 0; k < 3; k++)
  {
    const double df = p1[k] - p0[k];

    mid[k] = 0.5 * (p0[k] + p1[k]);
    l2 += df * df;
  }
  ws->hlen[i] = (0.5 * sqrt(l2)) + npmaximum(ws->r0[i], ws->r1[i]);
}

/** Load and pose one payload slot `ci` from `pl` when valid. */
static void load_payload(wbc_schema_t *ws, int ci, const wbc_schema_payload_t *pl)
{
  if ((pl != NULL) && (pl->link >= 0) && (pl->link < WBC_LINKS))
  {
    ws->cap_on[ci] = 1U;
    ws->cap_link[ci] = pl->link;
    ws->cap_link1[ci] = pl->link;
    ws->cap_source[ci] = pl->source_slot;
    ws->r0[ci] = pl->r0;
    ws->r1[ci] = pl->r1;
    for (int d = 0; d < 3; d++)
    {
      ws->lp0[(3 * ci) + d] = pl->p0[d];
      ws->lp1[(3 * ci) + d] = pl->p1[d];
    }
    pose_cap(ws, ci);
  }
}

void wbc_schema_pose(wbc_schema_t *ws, const wbc_frame_t *base, const double q[WBC_N - 6],
                     const wbc_schema_payload_t *payloads, int npayload)
{
  const int np = (npayload < 0) ? 0 : ((npayload > WBC_SCHEMA_PAYLOAD) ? WBC_SCHEMA_PAYLOAD : npayload);

  wbc_body_pose(&ws->body, base, q);
  for (int i = 0; i < WBC_SCHEMA_BODY; i++)
  {
    ws->cap_on[i] = 1U;
    pose_cap(ws, i);
  }
  for (int k = 0; k < WBC_SCHEMA_PAYLOAD; k++)
  {
    const int ci = WBC_SCHEMA_BODY + k;

    ws->cap_on[ci] = 0U;
    ws->cap_link[ci] = -1;
    ws->cap_link1[ci] = -1;
    ws->cap_source[ci] = -1;
    if ((payloads != NULL) && (k < np))
    {
      load_payload(ws, ci, &payloads[k]);
    }
  }
}

/** Point Jacobian row along world unit normal `n_w` in MuJoCo `qvel` coordinates. */
static void jac_row_qvel(const wbc_body_t *b, int link, const double r_loc[3], const double n_w[3],
                         double sign, double row[WBC_N])
{
  double j6[6][WBC_N];

  wbc_body_jacobian(b, link, r_loc, j6);
  for (int c = 0; c < 3; c++)
  {
    row[c] += sign * n_w[c];
  }
  for (int c = 0; c < 3; c++)
  {
    const double d = ((n_w[0] * j6[3][c]) + (n_w[1] * j6[4][c])) + (n_w[2] * j6[5][c]);

    row[3 + c] += sign * d;
  }
  for (int c = 6; c < WBC_N; c++)
  {
    const double d = ((n_w[0] * j6[3][c]) + (n_w[1] * j6[4][c])) + (n_w[2] * j6[5][c]);

    row[c] += sign * d;
  }
}

/** Exact Jacobian row of capsule point `p(sv) = (1 - sv) p0 + sv p1` along `n_w` (supports two-link capsules). */
static void cap_jac_row(const wbc_schema_t *ws, int ci, double sv, const double n_w[3], double sign,
                        double row[WBC_N])
{
  const int lk0 = ws->cap_link[ci];
  const int lk1 = ws->cap_link1[ci];

  if (lk0 == lk1)
  {
    double r_loc[3];

    for (int k = 0; k < 3; k++)
    {
      r_loc[k] = ws->lp0[(3 * ci) + k] + (sv * (ws->lp1[(3 * ci) + k] - ws->lp0[(3 * ci) + k]));
    }
    jac_row_qvel(&ws->body, lk0, r_loc, n_w, sign, row);
  }
  else
  {
    jac_row_qvel(&ws->body, lk0, &ws->lp0[3 * ci], n_w, sign * (1.0 - sv), row);
    jac_row_qvel(&ws->body, lk1, &ws->lp1[3 * ci], n_w, sign * sv, row);
  }
}

/** Compute braking reach `sum_j max(C_j lo_j, C_j hi_j)` where `C = (M^-1 J^T)[act]` clamped to `wbc_peak`. */
static double braking_reach(const wbc_schema_t *ws, const wbc_schema_in_t *in, const double row[WBC_N])
{
  double reach = 0.0;

  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const double *m_row = &ws->minv[in->act[j] * WBC_N];
    const double  pk = wbc_peak[wbc_driven[j]];
    const double  lo_j = npmaximum(-pk, npminimum(0.0, in->bemf_lo[j]));
    const double  hi_j = npminimum(pk, npmaximum(0.0, in->bemf_hi[j]));
    double        c_val = 0.0;

    for (int k = 0; k < WBC_N; k++)
    {
      c_val += m_row[k] * row[k];
    }
    const double a = c_val * lo_j;
    const double b = c_val * hi_j;

    reach += (a >= b) ? a : b;
  }
  return reach;
}

/** Push one active ECBF row if its permeability-weighted shortfall is positive and room remains. */
static void try_push_row(wbc_schema_t *ws, const wbc_schema_in_t *in, const int ids[2], const double cp[2],
                         const double n_w[3], const double row[WBC_N])
{
  double rate = 0.0;
  double qdd0 = 0.0;

  for (int k = 0; k < WBC_N; k++)
  {
    rate += row[k] * in->v[k];
    qdd0 += row[k] * in->qacc0[k];
  }
  const double closing = npmaximum(0.0, -rate);
  const double reach = npmaximum(braking_reach(ws, in, row), SCHEMA_REACH_MIN);
  const double brake = npminimum((closing * closing) / (2.0 * reach), closing * in->horizon);
  const double h_val = (cp[0] - in->floor_room) - brake;
  const double sh = cp[1] * ((((-in->kd) * rate) - (in->kp * h_val)) - qdd0);

  if ((sh > 0.0) && (ws->n_rows < WBC_SCHEMA_MAX_ROWS))
  {
    const int r = ws->n_rows;

    (void)memcpy(&ws->row_j[r * WBC_N], row, (size_t)WBC_N * sizeof(double));
    ws->row_short[r] = sh;
    ws->row_rate[r] = rate;
    ws->row_h[r] = h_val;
    ws->row_d[r] = cp[0];
    ws->row_cap[r] = ids[0];
    ws->row_box[r] = ids[1];
    ws->row_n[3 * r] = n_w[0];
    ws->row_n[(3 * r) + 1] = n_w[1];
    ws->row_n[(3 * r) + 2] = n_w[2];
    ws->n_rows++;
  }
}

/** Resolve automatic permeability mode for room box `b` at top height `yhi` above `in->floor_y`. */
static uint8_t auto_box_mode(const wbc_schema_in_t *in, int b, double yhi)
{
  const int     is_door = ((in->box_kind != NULL) ? ((in->box_kind[b] == WBC_SCHEMA_KIND_DOOR) ? 1 : 0) : 0);
  const int     is_tgt = ((in->target_slot >= 0) ? 1 : 0)
                         * ((in->box_slot != NULL) ? ((in->box_slot[b] == in->target_slot) ? 1 : 0) : 0);
  const int     door_hit = ((in->door_open == WBC_SCHEMA_DOOR_PUSH) ? 1 : 0) * is_door;
  const int     ajar_hit = ((in->door_open == WBC_SCHEMA_DOOR_AJAR) ? 1 : 0) * ((yhi > in->furn_max_h) ? 1 : 0);
  const int     furn_hit = ((in->furn_mode != 0) ? 1 : 0) * ((yhi <= in->furn_max_h) ? 1 : 0);
  const uint8_t f_mode = (in->furn_mode == (int)WBC_SCHEMA_PERM_OPEN) ? WBC_SCHEMA_PERM_OPEN : WBC_SCHEMA_PERM_RAMP;
  const uint8_t t_mode = (in->furn_mode == (int)WBC_SCHEMA_PERM_OPEN) ? WBC_SCHEMA_PERM_OPEN : WBC_SCHEMA_PERM_RAMP;
  const uint8_t base_m = (is_tgt != 0) ? t_mode : ((furn_hit != 0) ? f_mode : WBC_SCHEMA_PERM_FULL);
  const uint8_t ajar_m = (ajar_hit != 0) ? WBC_SCHEMA_PERM_RAMP : base_m;

  return (door_hit != 0) ? WBC_SCHEMA_PERM_OPEN : ajar_m;
}

/** Assign 3-slab occupancy masks and affordance permeability modes to all `n_box` room boxes and 22 capsules. */
static void foliate(wbc_schema_t *ws, const wbc_schema_in_t *in, int nb, double thresh)
{
  for (int b = 0; b < nb; b++)
  {
    const double *c = &in->box_c[3 * b];
    const double *h = &in->box_h[3 * b];
    const double *R = &in->box_r[9 * b];
    const double  ry = ((fabs(R[3]) * h[0]) + (fabs(R[4]) * h[1])) + (fabs(R[5]) * h[2]);
    const double  ylo = (c[1] - ry) - in->floor_y;
    const double  yhi = (c[1] + ry) - in->floor_y;
    const uint8_t auto_m = auto_box_mode(in, b, yhi);

    ws->box_slab[b] = (yhi > in->step_min_m) ? wbc_schema_slab_mask(ylo, yhi, in->slab_lo, in->slab_hi) : 0U;
    ws->box_mode[b] = (in->box_perm != NULL) ? in->box_perm[b] : auto_m;
  }
  for (int i = 0; i < WBC_SCHEMA_CAPS; i++)
  {
    const double rmax = npmaximum(ws->r0[i], ws->r1[i]);
    const double p0y = ws->p0[(3 * i) + 1];
    const double p1y = ws->p1[(3 * i) + 1];
    const double ylo = ((npminimum(p0y, p1y) - rmax) - thresh) - in->floor_y;
    const double yhi = ((npmaximum(p0y, p1y) + rmax) + thresh) - in->floor_y;

    ws->cap_slab[i] = (ws->cap_on[i] != 0U) ? wbc_schema_slab_mask(ylo, yhi, in->slab_lo, in->slab_hi) : 0U;
  }
}

/** Check one crural capsule `ci` against box `b`, updating `best[0]` (clearance) and `best[1..3]` (normal). */
static void scan_crural_box(const wbc_schema_t *ws, const wbc_schema_in_t *in, int ci, int b, double thresh,
                            double best[4])
{
  const int hit = ((ws->cap_slab[ci] & ws->box_slab[b]) != 0U)
                  ? wbc_schema_broadphase(&ws->mid[3 * ci], ws->hlen[ci] + thresh, &in->box_c[3 * b],
                                          &in->box_h[3 * b], &in->box_r[9 * b])
                  : 0;

  if (hit != 0)
  {
    const double rad[2] = {ws->r0[ci], ws->r1[ci]};
    double       ns[4];
    const double clr = wbc_schema_cap_box(&ws->p0[3 * ci], &ws->p1[3 * ci], rad,
                                          &in->box_c[3 * b], &in->box_h[3 * b], &in->box_r[9 * b], ns);
    const double better = (clr < best[0]) ? 1.0 : 0.0;
    const double keep = 1.0 - better;

    best[0] = (better * clr) + (keep * best[0]);
    best[1] = (better * ns[0]) + (keep * best[1]);
    best[2] = (better * ns[1]) + (keep * best[2]);
    best[3] = (better * ns[2]) + (keep * best[3]);
  }
}

/** Evaluate crural capsule clearances and outward normals for foothold sensitivity export. */
static void scan_crural(const wbc_schema_t *ws, const wbc_schema_in_t *in, int nb, double thresh,
                        wbc_schema_out_t *out)
{
  for (int c_i = 0; c_i < WBC_SCHEMA_CRURAL; c_i++)
  {
    const int ci = CRURAL_IDX[c_i];
    double    best[4] = {DBL_MAX, 0.0, 1.0, 0.0};

    for (int b = 0; b < nb; b++)
    {
      scan_crural_box(ws, in, ci, b, thresh, best);
    }
    out->crural_d[c_i] = best[0];
    out->crural_n[3 * c_i] = best[1];
    out->crural_n[(3 * c_i) + 1] = best[2];
    out->crural_n[(3 * c_i) + 2] = best[3];
  }
}

/** World-frame tactile force component on body capsule `ci` along box outward normal `ns` (N). */
static double cap_normal_force(const wbc_schema_t *ws, const double *skin, int ci, const double ns[3])
{
  double fn = 0.0;

  if ((skin != NULL) && (ci >= 0) && (ci < WBC_SCHEMA_BODY))
  {
    const int s0 = CAP_SKIN0[ci];
    double    fw[3];

    wbc_schema_rot3(ws->body.t[ws->cap_link[ci]].r, &skin[3 * s0], 0, fw);
    fn += ((fw[0] * ns[0]) + (fw[1] * ns[1])) + (fw[2] * ns[2]);
  }
  const int s1 = ((skin != NULL) && (ci >= 0) && (ci < WBC_SCHEMA_BODY)) ? CAP_SKIN1[ci] : -1;
  const int l1 = (s1 >= 0) ? CAP_SLINK1[ci] : -1;

  if (l1 >= 0)
  {
    double f1[3];

    wbc_schema_rot3(ws->body.t[l1].r, &skin[3 * s1], 0, f1);
    fn += ((f1[0] * ns[0]) + (f1[1] * ns[1])) + (f1[2] * ns[2]);
  }
  return fn;
}

/** Record one box hit inside `thresh` into LSE accumulator and, where permeable, into ECBF rows. */
static void record_cap_box(wbc_schema_t *ws, const wbc_schema_in_t *in, const int ids[2],
                           double clr, const double ns[4], lse_acc_t *acc)
{
  const int     ci = ids[0];
  const int     b = ids[1];
  const double  old_min = acc->min_d;
  const double  new_min = (clr < old_min) ? clr : old_min;
  const double  shift = (acc->lse_n > 0) ? wbc_exp((-in->alpha) * (old_min - new_min)) : 0.0;
  const uint8_t mode = ws->box_mode[b];
  const uint8_t yld = (in->cap_yield != NULL) ? in->cap_yield[ci] : 0U;
  const double  fn = cap_normal_force(ws, in->skin_touch, ci, ns);
  const int     yld_f = ((in->skin_touch != NULL) && (fn >= in->surprise_n)) ? 1 : 0;
  const double  ramp = (in->approach_window > SCHEMA_REACH_MIN)
                       ? npclip((clr - in->floor_room) / in->approach_window, 0.0, 1.0)
                       : 0.0;
  const double  p_box = (mode == WBC_SCHEMA_PERM_OPEN) ? 0.0 : ((mode == WBC_SCHEMA_PERM_RAMP) ? ramp : 1.0);
  const int     near_y = (clr <= (SCHEMA_YIELD_MULT * in->floor_room)) ? 1 : 0;
  const int     yld_near = (((yld != 0U) ? 1 : 0) + yld_f) * near_y;
  const double  perm = (yld_near != 0) ? 0.0 : p_box;

  acc->min_d = new_min;
  acc->lse_sum = (acc->lse_sum * shift) + wbc_exp((-in->alpha) * (clr - new_min));
  acc->lse_n++;
  if (perm > 0.0)
  {
    double       row[WBC_N];
    const double cp[2] = {clr, perm};

    (void)memset(row, 0, sizeof(row));
    cap_jac_row(ws, ci, ns[3], ns, 1.0, row);
    try_push_row(ws, in, ids, cp, ns, row);
  }
}

/** Record one box hit inside `thresh` or update the running minimum clearance past `thresh`. */
static void dispatch_cap_box(wbc_schema_t *ws, const wbc_schema_in_t *in, const int ids[2], double clr,
                             double thresh, const double ns[4], lse_acc_t *acc)
{
  if (clr < thresh)
  {
    record_cap_box(ws, in, ids, clr, ns, acc);
  }
  else if (clr < acc->min_d)
  {
    const double old_min = acc->min_d;
    const double shift = (acc->lse_n > 0) ? wbc_exp((-in->alpha) * (old_min - clr)) : 0.0;

    acc->min_d = clr;
    acc->lse_sum *= shift;
  }
  else
  {
    /* clearance past threshold and current minimum */
  }
}

/** Check one non-crural capsule `ci` against one foliated room box `b` (permeability + ECBF row). */
static void check_cap_box(wbc_schema_t *ws, const wbc_schema_in_t *in, int ci, int b, double thresh,
                          lse_acc_t *acc)
{
  const int skip_self = ((ws->cap_source[ci] >= 0) && (in->box_slot != NULL)
                         && (in->box_slot[b] == ws->cap_source[ci])) ? 1 : 0;
  const int hit = ((skip_self == 0) && ((ws->cap_slab[ci] & ws->box_slab[b]) != 0U))
                  ? wbc_schema_broadphase(&ws->mid[3 * ci], ws->hlen[ci] + thresh, &in->box_c[3 * b],
                                          &in->box_h[3 * b], &in->box_r[9 * b])
                  : 0;

  if (hit != 0)
  {
    const double rad[2] = {ws->r0[ci], ws->r1[ci]};
    double       ns[4];
    const double clr = wbc_schema_cap_box(&ws->p0[3 * ci], &ws->p1[3 * ci], rad,
                                          &in->box_c[3 * b], &in->box_h[3 * b], &in->box_r[9 * b], ns);
    const int    ids[2] = {ci, b};

    dispatch_cap_box(ws, in, ids, clr, thresh, ns, acc);
  }
}

/** Measure non-adjacent payload `ci` against body capsule `j` and push an ECBF row when inside `thresh`. */
static void eval_payload_body(wbc_schema_t *ws, const wbc_schema_in_t *in, int ci, int j, double thresh,
                              double *min_d)
{
  double       nw[3];
  double       st[2];
  const double clr = wbc_schema_cap_cap(ws, ci, j, nw, st);

  *min_d = (clr < *min_d) ? clr : *min_d;
  if (clr < thresh)
  {
    double       row[WBC_N];
    const int    ids[2] = {ci, -(j + 1)};
    const double cp[2] = {clr, 1.0};

    (void)memset(row, 0, sizeof(row));
    cap_jac_row(ws, ci, st[0], nw, 1.0, row);
    cap_jac_row(ws, j, st[1], nw, -1.0, row);
    try_push_row(ws, in, ids, cp, nw, row);
  }
}

/** Check one active spliced payload `ci` against one body capsule `j`. */
static void check_payload_body(wbc_schema_t *ws, const wbc_schema_in_t *in, int ci, int j, double thresh,
                               double *min_d)
{
  const int lp = ws->cap_link[ci];
  const int lb = ws->cap_link[j];
  const int lb1 = ws->cap_link1[j];
  const int par_p = (lp > 0) ? wbc_parent[lp] : -1;
  const int adj = ((lb == lp) || (lb1 == lp) || (lb == par_p) || ((lb > 0) && (wbc_parent[lb] == lp))) ? 1 : 0;

  if (adj == 0)
  {
    eval_payload_body(ws, in, ci, j, thresh, min_d);
  }
}

/** Pre-scan non-crural capsules against room boxes; return 1 if any is within `thresh` or any payload active. */
static int any_near(const wbc_schema_t *ws, const wbc_schema_in_t *in, int nb, double thresh)
{
  int hit = (in->npayload > 0) ? 1 : 0;

  for (int ci = CAP_UPPER_FIRST; (ci < WBC_SCHEMA_CAPS) && (hit == 0); ci++)
  {
    const int active = ((ci != CAP_KNEE_L) && (ci != CAP_KNEE_R) && (ws->cap_on[ci] != 0U)) ? 1 : 0;

    for (int b = 0; (b < nb) && (hit == 0) && (active != 0); b++)
    {
      const int overlap = ((ws->cap_slab[ci] & ws->box_slab[b]) != 0U) ? 1 : 0;

      hit = (overlap != 0)
            ? wbc_schema_broadphase(&ws->mid[3 * ci], ws->hlen[ci] + thresh, &in->box_c[3 * b],
                                    &in->box_h[3 * b], &in->box_r[9 * b])
            : 0;
    }
  }
  return hit;
}

/** Collect all active ECBF rows for non-crural body capsules and spliced payloads. */
static void collect_rows(wbc_schema_t *ws, const wbc_schema_in_t *in, int nb, double thresh, lse_acc_t *acc)
{
  for (int ci = CAP_UPPER_FIRST; ci < WBC_SCHEMA_CAPS; ci++)
  {
    const int active = ((ci != CAP_KNEE_L) && (ci != CAP_KNEE_R) && (ws->cap_on[ci] != 0U)) ? 1 : 0;

    for (int b = 0; (b < nb) && (active != 0); b++)
    {
      check_cap_box(ws, in, ci, b, thresh, acc);
    }
  }
  for (int ci = WBC_SCHEMA_BODY; ci < WBC_SCHEMA_CAPS; ci++)
  {
    const int active = ((ws->cap_on[ci] != 0U) && (ws->cap_link[ci] >= 0)) ? 1 : 0;

    for (int j = 0; (j < WBC_SCHEMA_BODY) && (active != 0); j++)
    {
      check_payload_body(ws, in, ci, j, thresh, &acc->min_d);
    }
  }
}

/** Invert `M`, collect active ECBF rows, and solve the ankle-null QP when boxes or payloads are near. */
static int solve_near_room(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                           lse_acc_t *acc, wbc_schema_out_t *out)
{
  const int        nb = (in->n_box < 0) ? 0 : ((in->n_box > WBC_SCHEMA_MAX_BOXES) ? WBC_SCHEMA_MAX_BOXES : in->n_box);
  const double     thresh = in->floor_room + in->influence;
  const wbc_view_t vm = {in->M, WBC_N, 1};
  int              rc = wbc_inv(blas, vm, WBC_N, ws->minv, ws->solve_work);

  if (rc == 0)
  {
    collect_rows(ws, in, nb, thresh, acc);
  }
  if ((rc == 0) && (ws->n_rows > 0))
  {
    rc = wbc_schema_solve_qp(blas, ws, in, out);
  }
  return rc;
}

int wbc_schema_room_step(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                         wbc_schema_out_t *out)
{
  const int    nb = (in->n_box < 0) ? 0 : ((in->n_box > WBC_SCHEMA_MAX_BOXES) ? WBC_SCHEMA_MAX_BOXES : in->n_box);
  const double thresh = in->floor_room + in->influence;
  wbc_frame_t  base;
  lse_acc_t    acc = {DBL_MAX, 0.0, 0};
  int          rc = 0;

  (void)memset(out, 0, sizeof(*out));
  (void)memcpy(out->tau, in->tau0, (size_t)WBC_DRIVEN * sizeof(double));
  (void)memcpy(out->qacc, in->qacc0, (size_t)WBC_N * sizeof(double));
  (void)memcpy(base.r, in->base, 9U * sizeof(double));
  (void)memcpy(base.p, &in->base[9], 3U * sizeof(double));
  wbc_schema_pose(ws, &base, in->q, in->payloads, in->npayload);
  foliate(ws, in, nb, thresh);
  (void)memcpy(out->cap_slab, ws->cap_slab, sizeof(out->cap_slab));
  (void)memcpy(out->box_slab, ws->box_slab, (size_t)nb * sizeof(uint8_t));
  scan_crural(ws, in, nb, thresh, out);
  ws->n_rows = 0;
  if (any_near(ws, in, nb, thresh) != 0)
  {
    rc = solve_near_room(blas, ws, in, &acc, out);
  }
  out->min_d = acc.min_d;
  out->lse_d = (acc.lse_n > 0) ? (acc.min_d - (wbc_log(npmaximum(acc.lse_sum, 1.0)) / in->alpha)) : acc.min_d;
  return rc;
}
