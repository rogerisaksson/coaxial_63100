/** wbc_link.c - implicit O(N) Norton tree sweep for daisy-chain DC-bus cables and per-board
    hot_swap.asc input impedance coupled to the 2-RC electro-thermal battery with pack lead inductance.
    Bit-exact with machine.body.dclink via wbc_libm.h. The host's alone. */
#include "wbc_world.h"
#include "wbc_libm.h"
#include "wbc_np.h"
#include "board_units.h"

#include <math.h>

typedef struct
{
  double gb[WBC_PASS_MAX];
  double gd[WBC_PASS_MAX];
  double gi[WBC_PASS_MAX];
  double ji[WBC_PASS_MAX];
  double al[WBC_PASS_MAX];
  double gu[WBC_PASS_MAX];
  double ju[WBC_PASS_MAX];
  double dju[WBC_PASS_MAX];
} wbc_link_tree_t;

/* dclink._settled: the link's volts a step on along one of its packs' branches, a v + sink c(v)^2 = r */
static double settled(const wbc_steps_t *s, double a, double r, double sink)
{
  const double band = a * (s->clamp_v - s->onset_v);
  const double past = npmaximum(r - (a * s->onset_v), 0.0);
  const double share = npminimum((2.0 * past) / (band + sqrt((band * band) + (4.0 * sink) * past)), 1.0);

  return (r - (sink * share) * share) / a;
}

/* Exact implicit Norton reduction from distal boards to central hub across all daisy-chain limbs,
   carrying the exact linear hub sensitivity `dj_out` to per-board d-axis bleed. */
static void backward_limb(const wbc_steps_t *s, const double *i_mot, const double *i_sink, wbc_link_tree_t *t,
                          int b, double *g_bus, double *j_bus, double *dj_bus)
{
  const double           dt = s->step_s;
  const double           inv_dt = 1.0 / dt;
  const int              off = s->chain_off[b];
  const int              len = s->chain_len[b];
  double                 g_down = 0.0;
  double                 j_down = 0.0;
  double                 dj_down = 0.0;

  for (int c = len - 1; c >= 0; c--)
  {
    const int    j = s->chain_idx[off + c];
    const double gb = s->link_c_bulk[j] / (dt + (s->link_r_bulk[j] * s->link_c_bulk[j]));
    const double gd = s->link_c_damp[j] / (dt + (s->link_r_damp[j] * s->link_c_damp[j]));
    const double g_int = gb + gd;
    const double j_int = (i_mot[j] - (gb * s->link_v_bulk[j])) - (gd * s->link_v_damp[j]);
    const double r_br = s->link_r_in[j] + s->link_stub_r[j];
    const double li_dt = (s->link_l_in[j] + s->link_stub_l[j]) * inv_dt;
    const double alpha = 1.0 / (1.0 + (r_br + li_dt) * g_int);
    const double ce_dt = s->link_c_emi[j] * inv_dt;
    const double g_sub = ((s->link_g_div[j] + ce_dt) + (alpha * g_int)) + g_down;
    const double j_sub = (alpha * (j_int + (g_int * li_dt) * s->link_i_in[j]) - (ce_dt * s->link_v_tap[j])) + j_down;
    const double dj_sub = (alpha * i_sink[j]) + dj_down;
    const double ls_dt = s->link_seg_l[j] * inv_dt;
    const double beta = 1.0 / (1.0 + (s->link_seg_r[j] + ls_dt) * g_sub);

    t->gb[j] = gb;
    t->gd[j] = gd;
    t->gi[j] = g_int;
    t->ji[j] = j_int;
    t->al[j] = alpha;
    t->gu[j] = beta * g_sub;
    t->ju[j] = beta * (j_sub + (g_sub * ls_dt) * s->link_i_seg[j]);
    t->dju[j] = beta * dj_sub;
    g_down = t->gu[j];
    j_down = t->ju[j];
    dj_down = t->dju[j];
  }
  *g_bus = *g_bus + g_down;
  *j_bus = *j_bus + j_down;
  *dj_bus = *dj_bus + dj_down;
}

static void sweep_backward(const wbc_steps_t *s, const double *i_mot, const double *i_sink, wbc_link_tree_t *t,
                           double *g_out, double *j_out, double *dj_out)
{
  double g_bus = 0.0;
  double j_bus = 0.0;
  double dj_bus = 0.0;

  for (int b = 0; b < s->nchains; b++)
  {
    if (s->chain_len[b] > 0)
    {
      backward_limb(s, i_mot, i_sink, t, b, &g_bus, &j_bus, &dj_bus);
    }
  }
  *g_out = g_bus;
  *j_out = j_bus;
  *dj_out = dj_bus;
}

/* Electro-thermal 2-RC battery + pack lead inductance + implicit hub solve. */
static double solve_battery(wbc_steps_t *s, double rest, double sink, double g_bus, double j_bus)
{
  const double left = s->link_left[0];
  const double v_rc1 = s->link_v_rc1[0];
  const double v_rc2 = s->link_v_rc2[0];
  const double v_hyst = s->link_v_hyst[0];
  const double temp_c = s->link_temp_c[0];
  const double i_pack_prev = s->link_i_pack[0];
  const double dt = s->step_s;
  const double inv_dt = 1.0 / dt;
  const double t_k = npmaximum(temp_c + KELVIN_AT_ZERO_C_D, s->temp_min_k);
  const double ft = wbc_exp(s->r_temp_k * ((1.0 / t_k) - (1.0 / s->temp_ref_k)));
  const double u_low = npmaximum(0.0, (s->soc_low_knee - left) / s->soc_low_knee);
  const double r_eff = (s->pack_ohm * ft) * (1.0 + (s->r_soc_low * (u_low * u_low)));
  const double r1_eff = s->r1_ohm * ft;
  const double r2_eff = s->r2_ohm * ft;
  const double emf = ((rest - v_rc1) - v_rc2) - v_hyst;
  const double lp_dt = s->pack_l_h * inv_dt;
  const double inv_z = 1.0 / (r_eff + lp_dt);
  const double emf_eff = emf + (lp_dt * i_pack_prev);
  const double v_new = settled(s, g_bus + inv_z, (emf_eff * inv_z) - j_bus, sink);
  const double drawn = (emf_eff - v_new) * inv_z;
  const double eff_i = (drawn < 0.0) ? (s->coulomb_eff * drawn) : drawn;
  const double left_new = npmaximum(npminimum(left - (eff_i * s->per_a), 1.0), 0.0);
  const double a1 = wbc_exp(-dt / s->tau1_s);
  const double a2 = wbc_exp(-dt / s->tau2_s);
  const double v_rc1_new = (a1 * v_rc1) + (r1_eff * (1.0 - a1)) * drawn;
  const double v_rc2_new = (a2 * v_rc2) + (r2_eff * (1.0 - a2)) * drawn;
  const double ah_f = wbc_exp(-(fabs(drawn) * dt) * s->hyst_inv_as);
  const double v_hyst_new = (ah_f * v_hyst) + (1.0 - ah_f) * (npsign(drawn) * s->hyst_v);
  const double p_heat = ((((drawn * drawn) * r_eff) + (v_rc1 * v_rc1) / r1_eff) + (v_rc2 * v_rc2) / r2_eff)
                        + fabs(drawn * v_hyst);
  const double a_th = wbc_exp(-dt / (s->r_th_k_w * s->c_th_j_k));
  const double t_eq = s->ambient_c + (p_heat * s->r_th_k_w);
  const double temp_new = t_eq + (a_th * (temp_c - t_eq));
  const double t_k_next = npmaximum(temp_new + KELVIN_AT_ZERO_C_D, s->temp_min_k);
  const double ft_next = wbc_exp(s->r_temp_k * ((1.0 / t_k_next) - (1.0 / s->temp_ref_k)));
  const double u_low_next = npmaximum(0.0, (s->soc_low_knee - left_new) / s->soc_low_knee);
  const double r_next = (s->pack_ohm * ft_next) * (1.0 + (s->r_soc_low * (u_low_next * u_low_next)));

  s->link_v[0] = v_new;
  s->link_left[0] = left_new;
  s->link_v_rc1[0] = v_rc1_new;
  s->link_v_rc2[0] = v_rc2_new;
  s->link_v_hyst[0] = v_hyst_new;
  s->link_temp_c[0] = temp_new;
  s->link_r_eff[0] = r_next;
  s->link_i_pack[0] = drawn;
  return v_new;
}

typedef struct
{
  double i_seg[WBC_PASS_MAX];
  double i_in[WBC_PASS_MAX];
  double iseg2[WBC_PASS_MAX];
  double iin2[WBC_PASS_MAX];
  double v_tap[WBC_PASS_MAX];
  double v_board[WBC_PASS_MAX];
  double v_bulk[WBC_PASS_MAX];
  double v_damp[WBC_PASS_MAX];
  double board_w;
} wbc_link_fwd_t;

static void forward_limb(wbc_steps_t *s, double v_new, const wbc_link_tree_t *t, const double *i_sink,
                         double s2, int b, wbc_link_fwd_t *fw)
{
  const double dt = s->step_s;
  const double inv_dt = 1.0 / dt;
  const int    off = s->chain_off[b];
  const int    len = s->chain_len[b];

  if (len > 0)
  {
    double v_prev = v_new;

    for (int c = 0; c < len; c++)
    {
      const int    j = s->chain_idx[off + c];
      const double i_s = (t->gu[j] * v_prev) + (t->ju[j] + (s2 * t->dju[j]));
      const double ls_dt = s->link_seg_l[j] * inv_dt;
      const double vt = v_prev - (((s->link_seg_r[j] + ls_dt) * i_s) - (ls_dt * s->link_i_seg[j]));
      const double r_br = s->link_r_in[j] + s->link_stub_r[j];
      const double li_dt = (s->link_l_in[j] + s->link_stub_l[j]) * inv_dt;
      const double i_b = t->al[j] * (((t->gi[j] * vt) + (t->ji[j] + (s2 * i_sink[j])))
                                     + (t->gi[j] * li_dt) * s->link_i_in[j]);
      const double vb = vt - (((r_br + li_dt) * i_b) - (li_dt * s->link_i_in[j]));
      const double i_bulk = t->gb[j] * (vb - s->link_v_bulk[j]);
      const double i_damp = t->gd[j] * (vb - s->link_v_damp[j]);

      fw->board_w += (((s->link_r_in[j] * (i_b * i_b)) + (s->link_r_bulk[j] * (i_bulk * i_bulk)))
                      + (s->link_r_damp[j] * (i_damp * i_damp))) + (s->link_g_div[j] * (vt * vt));
      fw->i_seg[j] = i_s;
      fw->i_in[j] = i_b;
      fw->v_tap[j] = vt;
      fw->v_board[j] = vb;
      fw->v_bulk[j] = s->link_v_bulk[j] + (dt / s->link_c_bulk[j]) * i_bulk;
      fw->v_damp[j] = s->link_v_damp[j] + (dt / s->link_c_damp[j]) * i_damp;
      v_prev = vt;
    }
    s->link_i_limb[b] = fw->i_seg[s->chain_idx[off]];
    s->link_cm_v[b] = 0.5 * (v_new - fw->v_tap[s->chain_idx[(off + len) - 1]]);
  }
  else
  {
    s->link_i_limb[b] = 0.0;
    s->link_cm_v[b] = 0.0;
  }
  wbc_sil_couple(s->pass, b, s->link_cm_v[b], s->link_i_limb[b], dt);
}

/* Forward back-substitution from central hub to every board's connector, hot-swap stage, and RC banks,
   distributing active d-axis bleed (`s2 * i_sink`) locally onto each board. */
static void sweep_forward(wbc_steps_t *s, int n, double v_new, const wbc_link_tree_t *t, const double *i_sink,
                          double s2)
{
  const double   dt = s->step_s;
  wbc_link_fwd_t fw = {0};

  for (int i = 0; i < n; i++)
  {
    fw.v_tap[i] = v_new;
    fw.v_board[i] = v_new;
    fw.v_bulk[i] = v_new;
    fw.v_damp[i] = v_new;
  }
  for (int b = 0; b < s->nchains; b++)
  {
    forward_limb(s, v_new, t, i_sink, s2, b, &fw);
  }
  for (int i = 0; i < n; i++)
  {
    fw.iseg2[i] = fw.i_seg[i] * fw.i_seg[i];
    fw.iin2[i] = fw.i_in[i] * fw.i_in[i];
    s->link_i_seg[i] = fw.i_seg[i];
    s->link_i_in[i] = fw.i_in[i];
    s->link_v_tap[i] = fw.v_tap[i];
    s->link_v_board[i] = fw.v_board[i];
    s->link_v_bulk[i] = fw.v_bulk[i];
    s->link_v_damp[i] = fw.v_damp[i];
  }
  {
    const double cable_w = wbc_dot(s->blas, s->link_seg_r, 1, fw.iseg2, 1, n)
                           + wbc_dot(s->blas, s->link_stub_r, 1, fw.iin2, 1, n);
    double v_min = s->link_v_board[0];
    double v_max = s->link_v_board[0];

    for (int i = 1; i < n; i++)
    {
      v_min = npminimum(v_min, s->link_v_board[i]);
      v_max = npmaximum(v_max, s->link_v_board[i]);
    }
    s->link_v_min[0] = v_min;
    s->link_v_max[0] = v_max;
    s->link_cable_w[0] = cable_w;
    s->link_cable_j[0] += cable_w * dt;
    s->link_board_w[0] = fw.board_w;
    s->link_board_j[0] += fw.board_w * dt;
  }
}

void wbc_world_link_step(wbc_steps_t *s, int n, const double *i_mot, const double *i_sink, double rest,
                         double *v_new_out, double *share_out)
{
  wbc_link_tree_t tree = {0};
  double          g_bus = 0.0;
  double          j_bus = 0.0;
  double          dj_bus = 0.0;

  sweep_backward(s, i_mot, i_sink, &tree, &g_bus, &j_bus, &dj_bus);
  const double v_new = solve_battery(s, rest, dj_bus, g_bus, j_bus);
  const double share = npclip((v_new - s->onset_v) / (s->clamp_v - s->onset_v), 0.0, 1.0);
  sweep_forward(s, n, v_new, &tree, i_sink, share * share);
  *v_new_out = v_new;
  *share_out = share;
}
