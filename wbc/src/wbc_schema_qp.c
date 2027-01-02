/** wbc_schema_qp.c - Khatib dynamically-consistent contact + ankle-null projector, active-set ECBF QP,
    and centroidal balance-bus spillover for the 22-capsule body schema (wbc_schema.h). Portable C11. */
#include "wbc_schema.h"
#include "wbc_np.h"

#include <math.h>
#include <string.h>

/** Upper-body driven joint indices (bemf.DRIVEN order). */
#define SYN_SPINE_ROLL 0U
#define SYN_SPINE 1U
#define SYN_WAIST 2U
#define SYN_NECK 3U
#define SYN_HEAD 4U
#define SYN_L_SH_ROLL 5U
#define SYN_L_EL 7U
#define SYN_R_SH_ROLL 14U
#define SYN_R_EL 16U

/** Head link index in `wbc_body_t` and capsule index bounds for synergy and balance-bus spill. */
#define LINK_HEAD 5
#define CAP_HEAD 9
#define CAP_TRUNK_LO 6
#define CAP_SH_HI 11

/** Diagonal inertia floor (kg m^2), QP Hessian ridge, planar balance-bus cap (m/s^2), and BEMF margin floor (N m). */
#define SCHEMA_METRIC_FLOOR 1e-4
#define SCHEMA_REG_EPS 1e-9
#define SCHEMA_COM_CAP 1.5
#define SCHEMA_MARGIN_FLOOR 1e-6

/** Synergy joint bitmask for one capsule `ci` (kernel 7-DOF limb-retraction synergy: 0 ankle bits). */
static uint32_t cap_synergy_bits(int ci, int link)
{
  const uint32_t trunk = ((uint32_t)1U << SYN_WAIST) | ((uint32_t)1U << SYN_SPINE) | ((uint32_t)1U << SYN_SPINE_ROLL);
  const uint32_t l_arm = ((uint32_t)1U << SYN_L_SH_ROLL) | ((uint32_t)1U << SYN_L_EL);
  const uint32_t r_arm = ((uint32_t)1U << SYN_R_SH_ROLL) | ((uint32_t)1U << SYN_R_EL);
  const uint32_t upper = trunk | l_arm | r_arm;
  const uint32_t head = upper | ((uint32_t)1U << SYN_NECK) | ((uint32_t)1U << SYN_HEAD);
  const int      pay = (ci >= WBC_SCHEMA_BODY) ? 1 : 0;
  const int      is_h = ((ci == CAP_HEAD) || ((pay != 0) && (link == LINK_HEAD))) ? 1 : 0;

  return (is_h != 0) ? head : upper;
}

/** Collect sorted synergy driven-joint indices `syn[0..nsyn-1]` across all active ECBF rows. */
static int gather_synergy(const wbc_schema_t *ws, int syn[WBC_SCHEMA_MAX_SYN + 1])
{
  uint32_t bits = 0U;
  int      nsyn = 0;

  for (int r = 0; r < ws->n_rows; r++)
  {
    const int ci = ws->row_cap[r];

    bits |= cap_synergy_bits(ci, ws->cap_link[ci]);
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const uint32_t bit = (bits >> (unsigned int)j) & 1U;
    const int      on = (int)bit;
    const int      room = (nsyn < WBC_SCHEMA_MAX_SYN) ? 1 : 0;

    syn[nsyn] = j;
    nsyn += on * room;
  }
  return nsyn;
}

/** Subtract `M^-1 Jc^T (Jc M^-1 Jc^T + d^2 I)^-1 Jc` from identity `ws->nc`. */
static int build_nc(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in, int nc)
{
  const wbc_view_t vjc = {in->jc, WBC_N, 1};
  const wbc_view_t vminv = {ws->minv, WBC_N, 1};
  const wbc_view_t vjct = {in->jc, 1, WBC_N};
  const wbc_view_t vjcm = {ws->jc_minv, WBC_N, 1};
  const wbc_view_t vlam = {ws->lam, nc, 1};
  const wbc_view_t vlamx = {ws->lam_x, WBC_N, 1};
  const wbc_view_t vmc_t = {ws->jc_minv, 1, WBC_N};
  const double     d2 = in->damp * in->damp;
  int              rc;

  wbc_matmul(blas, vjc, vminv, ws->jc_minv, WBC_N, 1, nc, WBC_N, WBC_N);
  wbc_matmul(blas, vjcm, vjct, ws->lam, nc, 1, nc, WBC_N, nc);
  for (int i = 0; i < nc; i++)
  {
    ws->lam[(i * nc) + i] += d2;
  }
  rc = wbc_solve(blas, vlam, vjc, nc, WBC_N, ws->lam_x, ws->solve_work);
  if (rc == 0)
  {
    double corr[WBC_N * WBC_N];

    wbc_matmul(blas, vmc_t, vlamx, corr, WBC_N, 1, WBC_N, nc, WBC_N);
    for (int i = 0; i < (WBC_N * WBC_N); i++)
    {
      ws->nc[i] -= corr[i];
    }
  }
  return rc;
}

/** Build Khatib dynamically-consistent contact projector `Nc` and `Phi = Nc M^-1 B` (`41 x 23`). */
static int build_phi(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in)
{
  const int nc = (in->n_c < 0) ? 0 : ((in->n_c > WBC_SCHEMA_MAX_CONTACTS) ? WBC_SCHEMA_MAX_CONTACTS : in->n_c);
  int       rc = 0;

  (void)memset(ws->nc, 0, sizeof(ws->nc));
  for (int i = 0; i < WBC_N; i++)
  {
    ws->nc[(i * WBC_N) + i] = 1.0;
  }
  if ((nc > 0) && (in->jc != NULL))
  {
    rc = build_nc(blas, ws, in, nc);
  }
  if (rc == 0)
  {
    double b_minv[WBC_N * WBC_DRIVEN];

    for (int i = 0; i < WBC_N; i++)
    {
      for (int j = 0; j < WBC_DRIVEN; j++)
      {
        b_minv[(i * WBC_DRIVEN) + j] = ws->minv[(i * WBC_N) + in->act[j]];
      }
    }
    const wbc_view_t vnc = {ws->nc, WBC_N, 1};
    const wbc_view_t vbm = {b_minv, WBC_DRIVEN, 1};

    wbc_matmul(blas, vnc, vbm, ws->phi, WBC_DRIVEN, 1, WBC_N, WBC_N, WBC_DRIVEN);
  }
  return rc;
}

/** Assemble QP Hessian `H` and projected Jacobian `Jz = J_rows Phi[:, syn] Z`. */
static void build_qp_h(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                       const int syn[WBC_SCHEMA_MAX_SYN + 1], int nsyn, int fz)
{
  const int kr = ws->n_rows;
  const int nvar = fz + kr;
  double    phi_s[WBC_N * WBC_SCHEMA_MAX_SYN];
  double    phi_z[WBC_N * WBC_SCHEMA_MAX_SYN];

  for (int i = 0; i < WBC_N; i++)
  {
    for (int j = 0; j < nsyn; j++)
    {
      phi_s[(i * nsyn) + j] = ws->phi[(i * WBC_DRIVEN) + syn[j]];
    }
  }
  const wbc_view_t vps = {phi_s, nsyn, 1};
  const wbc_view_t vz = {ws->z_mat, fz, 1};
  const wbc_view_t vjr = {ws->row_j, WBC_N, 1};
  const wbc_view_t vpz = {phi_z, fz, 1};

  wbc_matmul(blas, vps, vz, phi_z, fz, 1, WBC_N, nsyn, fz);
  wbc_matmul(blas, vjr, vpz, ws->jz, fz, 1, kr, WBC_N, fz);
  (void)memset(ws->h_qp, 0, ((size_t)nvar * (size_t)nvar) * sizeof(double));
  (void)memset(ws->g_qp, 0, (size_t)nvar * sizeof(double));
  for (int a = 0; a < fz; a++)
  {
    for (int b = 0; b < fz; b++)
    {
      double acc = 0.0;

      for (int j = 0; j < nsyn; j++)
      {
        const int    dof = in->act[syn[j]];
        const double w = 1.0 / npmaximum(in->M[(dof * WBC_N) + dof], SCHEMA_METRIC_FLOOR);

        acc += ws->z_mat[(j * fz) + a] * w * ws->z_mat[(j * fz) + b];
      }
      ws->h_qp[(a * nvar) + b] = acc + ((a == b) ? SCHEMA_REG_EPS : 0.0);
    }
  }
  for (int r = 0; r < kr; r++)
  {
    ws->h_qp[((fz + r) * nvar) + fz + r] = in->spill_kg;
  }
}

/** Assemble QP inequality constraints `A y <= b` (ECBF shortfall, non-negative slack, BEMF box). */
static void build_qp_ab(wbc_schema_t *ws, const wbc_schema_in_t *in, const int syn[WBC_SCHEMA_MAX_SYN + 1],
                        int nsyn, int fz)
{
  const int kr = ws->n_rows;
  const int nvar = fz + kr;
  const int mcon = (2 * kr) + (2 * nsyn);

  (void)memset(ws->a_qp, 0, ((size_t)mcon * (size_t)nvar) * sizeof(double));
  (void)memset(ws->b_qp, 0, (size_t)mcon * sizeof(double));
  for (int r = 0; r < kr; r++)
  {
    for (int a = 0; a < fz; a++)
    {
      ws->a_qp[(r * nvar) + a] = -ws->jz[(r * fz) + a];
    }
    ws->a_qp[(r * nvar) + fz + r] = -1.0;
    ws->b_qp[r] = -ws->row_short[r];
    ws->a_qp[((kr + r) * nvar) + fz + r] = -1.0;
  }
  for (int j = 0; j < nsyn; j++)
  {
    const int dj = syn[j];
    const int r_hi = (2 * kr) + j;
    const int r_lo = (2 * kr) + nsyn + j;

    for (int a = 0; a < fz; a++)
    {
      ws->a_qp[(r_hi * nvar) + a] = ws->z_mat[(j * fz) + a];
      ws->a_qp[(r_lo * nvar) + a] = -ws->z_mat[(j * fz) + a];
    }
    ws->b_qp[r_hi] = npmaximum(0.0, in->hi[dj] - in->tau0[dj]);
    ws->b_qp[r_lo] = npmaximum(0.0, in->tau0[dj] - in->lo[dj]);
  }
}

/** Scatter solved ankle-null evasion torques `dtau` and accelerations `dqdd`; return peak BEMF saturation share. */
static double scatter_torques(const wbc_blas_t *blas, const wbc_schema_t *ws, const wbc_schema_in_t *in,
                              const int syn[WBC_SCHEMA_MAX_SYN + 1], const int dims[2], wbc_schema_out_t *out)
{
  const int nsyn = dims[0];
  const int fz = dims[1];
  double    sat_share = 0.0;

  for (int j = 0; j < nsyn; j++)
  {
    const int dj = syn[j];
    double    dt = 0.0;

    for (int a = 0; a < fz; a++)
    {
      dt += ws->z_mat[(j * fz) + a] * ws->x_qp[a];
    }
    out->dtau[dj] = dt;
    const double mar = (dt >= 0.0) ? npmaximum(in->hi[dj] - in->tau0[dj], SCHEMA_MARGIN_FLOOR)
                                   : npmaximum(in->tau0[dj] - in->lo[dj], SCHEMA_MARGIN_FLOOR);
    const double sh = fabs(dt) / mar;

    sat_share = (sh > sat_share) ? sh : sat_share;
  }
  for (int k = 0; k < WBC_SCHEMA_ANKLES; k++)
  {
    out->dtau[in->ankles[k]] = 0.0;
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    out->tau[j] = npclip(in->tau0[j] + out->dtau[j], in->lo[j], in->hi[j]);
  }
  wbc_mv(blas, ws->phi, WBC_N, WBC_DRIVEN, out->dtau, out->dqdd);
  for (int k = 0; k < WBC_SCHEMA_ANKLES; k++)
  {
    out->dqdd[in->act[in->ankles[k]]] = 0.0;
  }
  for (int i = 0; i < WBC_N; i++)
  {
    out->qacc[i] = in->qacc0[i] + out->dqdd[i];
  }
  return sat_share;
}

/** Export KKT multipliers, row summaries, and centroidal balance-bus spillover past `priority_ratio`. */
static void scatter_spill(const wbc_schema_t *ws, const wbc_schema_in_t *in, int fz, int nact,
                          double sat_share, wbc_schema_out_t *out)
{
  const int kr = ws->n_rows;
  double    kkt_buf[WBC_SCHEMA_MAX_ROWS + 1];
  int       n_held = 0;

  (void)memset(kkt_buf, 0, sizeof(kkt_buf));
  for (int r = 0; r < kr; r++)
  {
    out->row_d[r] = ws->row_d[r];
    out->row_h[r] = ws->row_h[r];
    out->row_spill[r] = ws->x_qp[fz + r];
    out->row_cap[r] = ws->row_cap[r];
    out->row_box[r] = ws->row_box[r];
    out->row_n[3 * r] = ws->row_n[3 * r];
    out->row_n[(3 * r) + 1] = ws->row_n[(3 * r) + 1];
    out->row_n[(3 * r) + 2] = ws->row_n[(3 * r) + 2];
  }
  for (int a = 0; a < nact; a++)
  {
    const int r = ws->act_qp[a];
    const int ok = ((r >= 0) ? 1 : 0) * ((r < kr) ? 1 : 0);
    const int dst = (ok != 0) ? r : kr;

    kkt_buf[dst] = ws->u_qp[a];
    n_held += ok;
  }
  (void)memcpy(out->row_kkt, kkt_buf, (size_t)kr * sizeof(double));
  out->n_rows = kr;
  out->n_held = n_held;
  out->evaded = 1;
  const double over_sat = npclip((sat_share - in->priority_ratio) / npmaximum(1.0 - in->priority_ratio, 1e-6),
                                 0.0, 1.0);
  double       cx = 0.0;
  double       cz = 0.0;

  for (int r = 0; r < kr; r++)
  {
    const int    ci = ws->row_cap[r];
    const int    trunk_sh = ((ci >= CAP_TRUNK_LO) ? 1 : 0) * ((ci <= CAP_SH_HI) ? 1 : 0);
    const double raw = npmaximum(0.0, ((-in->kp) * ws->row_h[r]) - (in->kd * ws->row_rate[r]));
    const double mag = (trunk_sh != 0) ? (out->row_spill[r] + (over_sat * raw)) : 0.0;

    cx += mag * ws->row_n[3 * r];
    cz += mag * ws->row_n[(3 * r) + 2];
  }
  const double cn = sqrt((cx * cx) + (cz * cz));
  const double sc = (cn > SCHEMA_COM_CAP) ? (SCHEMA_COM_CAP / cn) : 1.0;

  out->com_acc[0] = cx * sc;
  out->com_acc[1] = 0.0;
  out->com_acc[2] = cz * sc;
}

/** Extract `Z = Q[:, 4:]`, build the active-set QP, solve it, and scatter torques and spillover. */
static void run_qp_in_z(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                        const int syn[WBC_SCHEMA_MAX_SYN + 1], const int dims[2], wbc_schema_out_t *out)
{
  const int nsyn = dims[0];
  const int fz = dims[1];

  for (int j = 0; j < nsyn; j++)
  {
    for (int a = 0; a < fz; a++)
    {
      ws->z_mat[(j * fz) + a] = ws->qr_q[(j * nsyn) + WBC_SCHEMA_ANKLES + a];
    }
  }
  build_qp_h(blas, ws, in, syn, nsyn, fz);
  build_qp_ab(ws, in, syn, nsyn, fz);
  const int nvar = fz + ws->n_rows;
  const int mcon = (2 * ws->n_rows) + (2 * nsyn);
  int       nact = 0;
  const int qrc = wbc_qp_solve(blas, ws->h_qp, ws->g_qp, ws->a_qp, ws->b_qp, nvar, mcon, NULL, 0, 0,
                               ws->x_qp, ws->act_qp, &nact, ws->u_qp, ws->qp_work);

  if (qrc == 0)
  {
    const double sat = scatter_torques(blas, ws, in, syn, dims, out);

    scatter_spill(ws, in, fz, nact, sat, out);
  }
}

/** Form ankle-null basis `Z = Q[:, 4:]` via Householder QR and solve the active-set QP. */
static int solve_in_z(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                      const int syn[WBC_SCHEMA_MAX_SYN + 1], const int dims[2], wbc_schema_out_t *out)
{
  const int nsyn = dims[0];

  for (int j = 0; j < nsyn; j++)
  {
    for (int a = 0; a < WBC_SCHEMA_ANKLES; a++)
    {
      ws->at_mat[(j * WBC_SCHEMA_ANKLES) + a] = ws->phi[(in->act[in->ankles[a]] * WBC_DRIVEN) + syn[j]];
    }
  }
  const wbc_view_t vat = {ws->at_mat, WBC_SCHEMA_ANKLES, 1};
  const int        rc = wbc_qr(blas, vat, nsyn, WBC_SCHEMA_ANKLES, ws->qr_q, ws->qr_r, ws->solve_work,
                               (nsyn * WBC_SCHEMA_ANKLES) + nsyn + WBC_SCHEMA_ANKLES);

  if (rc == 0)
  {
    run_qp_in_z(blas, ws, in, syn, dims, out);
  }
  return rc;
}

int wbc_schema_solve_qp(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                        wbc_schema_out_t *out)
{
  int       syn[WBC_SCHEMA_MAX_SYN + 1];
  const int nsyn = gather_synergy(ws, syn);
  const int fz = nsyn - WBC_SCHEMA_ANKLES;
  const int dims[2] = {nsyn, fz};
  int       rc = 0;

  if (fz >= 1)
  {
    rc = build_phi(blas, ws, in);
  }
  if ((fz >= 1) && (rc == 0))
  {
    rc = solve_in_z(blas, ws, in, syn, dims, out);
  }
  return rc;
}
