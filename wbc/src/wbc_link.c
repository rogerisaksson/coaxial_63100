/** wbc_link.c - implicit O(N) Norton tree sweep for daisy-chain DC-bus cables and per-board
    hot_swap.asc input impedance coupled to the 2-RC electro-thermal battery with pack lead inductance.
    Bit-exact with machine.body.dclink via wbc_libm.h. The host's alone. */
#include "wbc_world.h"
#include "wbc_libm.h"
#include "wbc_np.h"

#include <math.h>

typedef struct
{
  double gb[WBC_PASS_MAX], gd[WBC_PASS_MAX];
  double gi[WBC_PASS_MAX], ji[WBC_PASS_MAX], al[WBC_PASS_MAX];
  double gu[WBC_PASS_MAX], ju[WBC_PASS_MAX], dju[WBC_PASS_MAX];
} wbc_link_tree_t;

/* dclink._settled: the link's volts a step on along one of its packs' branches, a v + sink c(v)^2 = r */
static double settled(const wbc_steps_t *s, double a, double r, double sink)
{
  const double band = a * (s->clamp_v - s->onset_v);
  const double past = npmaximum(r - a * s->onset_v, 0.0);
  const double share = npminimum((2.0 * past) / (band + sqrt(band * band + (4.0 * sink) * past)), 1.0);

  return (r - (sink * share) * share) / a;
}

/* Exact implicit Norton reduction from distal boards to central hub across all daisy-chain limbs,
   carrying the exact linear hub sensitivity `dj_out` to per-board d-axis bleed. */
static void sweep_backward(const wbc_steps_t *s, const double *i_mot, const double *i_sink, wbc_link_tree_t *t,
                           double *g_out, double *j_out, double *dj_out)
{
  const double           dt = s->step_s, inv_dt = 1.0 / dt;
  const double *restrict seg_r = s->link_seg_r, *restrict seg_l = s->link_seg_l;
  const double *restrict stub_r = s->link_stub_r, *restrict stub_l = s->link_stub_l;
  const double *restrict r_in = s->link_r_in, *restrict l_in = s->link_l_in;
  const double *restrict c_bulk = s->link_c_bulk, *restrict r_bulk = s->link_r_bulk;
  const double *restrict c_damp = s->link_c_damp, *restrict r_damp = s->link_r_damp;
  const double *restrict c_emi = s->link_c_emi, *restrict g_div = s->link_g_div;
  double                 g_bus = 0.0, j_bus = 0.0, dj_bus = 0.0;

  for (int b = 0; b < s->nchains; b++)
  {
    const int off = s->chain_off[b], len = s->chain_len[b];

    if (len > 0)
    {
      double g_down = 0.0, j_down = 0.0, dj_down = 0.0;

      for (int c = len - 1; c >= 0; c--)
      {
        const int    j = s->chain_idx[off + c];
        const double gb = c_bulk[j] / (dt + r_bulk[j] * c_bulk[j]);
        const double gd = c_damp[j] / (dt + r_damp[j] * c_damp[j]);
        const double g_int = gb + gd;
        const double j_int = (i_mot[j] - gb * s->link_v_bulk[j]) - gd * s->link_v_damp[j];
        const double r_br = r_in[j] + stub_r[j];
        const double l_br = l_in[j] + stub_l[j];
        const double li_dt = l_br * inv_dt;
        const double alpha = 1.0 / (1.0 + (r_br + li_dt) * g_int);
        const double ce_dt = c_emi[j] * inv_dt;
        const double g_port = (g_div[j] + ce_dt) + alpha * g_int;
        const double j_port = alpha * (j_int + (g_int * li_dt) * s->link_i_in[j]) - ce_dt * s->link_v_tap[j];
        const double dj_port = alpha * i_sink[j];
        const double g_sub = g_port + g_down, j_sub = j_port + j_down, dj_sub = dj_port + dj_down;
        const double ls_dt = seg_l[j] * inv_dt;
        const double beta = 1.0 / (1.0 + (seg_r[j] + ls_dt) * g_sub);
        const double g_up = beta * g_sub;
        const double j_up = beta * (j_sub + (g_sub * ls_dt) * s->link_i_seg[j]);
        const double dj_up = beta * dj_sub;

        t->gb[j] = gb;
        t->gd[j] = gd;
        t->gi[j] = g_int;
        t->ji[j] = j_int;
        t->al[j] = alpha;
        t->gu[j] = g_up;
        t->ju[j] = j_up;
        t->dju[j] = dj_up;
        g_down = g_up;
        j_down = j_up;
        dj_down = dj_up;
      }
      g_bus = g_bus + g_down;
      j_bus = j_bus + j_down;
      dj_bus = dj_bus + dj_down;
    }
  }
  *g_out = g_bus;
  *j_out = j_bus;
  *dj_out = dj_bus;
}

/* Electro-thermal 2-RC battery + pack lead inductance + implicit hub solve. */
static double solve_battery(wbc_steps_t *s, double rest, double sink, double g_bus, double j_bus)
{
  const double left = s->link_left[0], v_rc1 = s->link_v_rc1[0], v_rc2 = s->link_v_rc2[0];
  const double v_hyst = s->link_v_hyst[0], temp_c = s->link_temp_c[0], i_pack_prev = s->link_i_pack[0];
  const double dt = s->step_s, inv_dt = 1.0 / dt;
  const double t_k = npmaximum(temp_c + 273.15, s->temp_min_k);
  const double ft = wbc_exp(s->r_temp_k * (1.0 / t_k - 1.0 / s->temp_ref_k));
  const double u_low = npmaximum(0.0, (0.20 - left) / 0.20);
  const double r_eff = (s->pack_ohm * ft) * (1.0 + s->r_soc_low * (u_low * u_low));
  const double r1_eff = s->r1_ohm * ft, r2_eff = s->r2_ohm * ft;
  const double emf = ((rest - v_rc1) - v_rc2) - v_hyst;
  const double lp_dt = s->pack_l_h * inv_dt;
  const double inv_z = 1.0 / (r_eff + lp_dt);
  const double emf_eff = emf + lp_dt * i_pack_prev;
  const double v_new = npmaximum(settled(s, g_bus + inv_z, emf_eff * inv_z - j_bus, sink),
                                 settled(s, g_bus, -s->charge_a - j_bus, sink));
  const double drawn = npmaximum((emf_eff - v_new) * inv_z, -s->charge_a);
  const double eff_i = (drawn < 0.0) ? (s->coulomb_eff * drawn) : drawn;
  const double left_new = npmaximum(npminimum(left - eff_i * s->per_a, 1.0), 0.0);
  const double a1 = wbc_exp(-dt / s->tau1_s), a2 = wbc_exp(-dt / s->tau2_s);
  const double v_rc1_new = a1 * v_rc1 + (r1_eff * (1.0 - a1)) * drawn;
  const double v_rc2_new = a2 * v_rc2 + (r2_eff * (1.0 - a2)) * drawn;
  const double ah_f = wbc_exp(-(fabs(drawn) * dt) * s->hyst_inv_as);
  const double v_hyst_new = ah_f * v_hyst + (1.0 - ah_f) * (npsign(drawn) * s->hyst_v);
  const double p_heat = (((drawn * drawn) * r_eff + (v_rc1 * v_rc1) / r1_eff) + (v_rc2 * v_rc2) / r2_eff)
                        + fabs(drawn * v_hyst);
  const double a_th = wbc_exp(-dt / (s->r_th_k_w * s->c_th_j_k));
  const double t_eq = s->ambient_c + p_heat * s->r_th_k_w;
  const double temp_new = t_eq + a_th * (temp_c - t_eq);
  const double t_k_next = npmaximum(temp_new + 273.15, s->temp_min_k);
  const double ft_next = wbc_exp(s->r_temp_k * (1.0 / t_k_next - 1.0 / s->temp_ref_k));
  const double u_low_next = npmaximum(0.0, (0.20 - left_new) / 0.20);
  const double r_next = (s->pack_ohm * ft_next) * (1.0 + s->r_soc_low * (u_low_next * u_low_next));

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

/* Forward back-substitution from central hub to every board's connector, hot-swap stage, and RC banks,
   distributing active d-axis bleed (`s2 * i_sink`) locally onto each board. */
static void sweep_forward(wbc_steps_t *s, int n, double v_new, const wbc_link_tree_t *t, const double *i_sink,
                          double s2)
{
  const double           dt = s->step_s, inv_dt = 1.0 / dt;
  const double *restrict seg_r = s->link_seg_r, *restrict seg_l = s->link_seg_l;
  const double *restrict stub_r = s->link_stub_r, *restrict stub_l = s->link_stub_l;
  const double *restrict r_in = s->link_r_in, *restrict l_in = s->link_l_in;
  const double *restrict c_bulk = s->link_c_bulk, *restrict r_bulk = s->link_r_bulk;
  const double *restrict c_damp = s->link_c_damp, *restrict r_damp = s->link_r_damp;
  const double *restrict g_div = s->link_g_div;
  double                 i_seg[WBC_PASS_MAX] = {0.0}, i_in[WBC_PASS_MAX] = {0.0};
  double                 iseg2[WBC_PASS_MAX] = {0.0}, iin2[WBC_PASS_MAX] = {0.0};
  double                 v_tap[WBC_PASS_MAX] = {0.0}, v_board[WBC_PASS_MAX] = {0.0};
  double                 v_bulk[WBC_PASS_MAX] = {0.0}, v_damp[WBC_PASS_MAX] = {0.0};
  double                 board_w = 0.0, cable_w, v_min, v_max;

  for (int i = 0; i < n; i++)
  {
    v_tap[i] = v_new;
    v_board[i] = v_new;
    v_bulk[i] = v_new;
    v_damp[i] = v_new;
  }
  for (int b = 0; b < s->nchains; b++)
  {
    const int off = s->chain_off[b], len = s->chain_len[b];

    if (len > 0)
    {
      double v_prev = v_new;

      for (int c = 0; c < len; c++)
      {
        const int    j = s->chain_idx[off + c];
        const double i_s = t->gu[j] * v_prev + (t->ju[j] + s2 * t->dju[j]);
        const double ls_dt = seg_l[j] * inv_dt;
        const double vt = v_prev - ((seg_r[j] + ls_dt) * i_s - ls_dt * s->link_i_seg[j]);
        const double r_br = r_in[j] + stub_r[j];
        const double l_br = l_in[j] + stub_l[j];
        const double li_dt = l_br * inv_dt;
        const double i_b = t->al[j] * ((t->gi[j] * vt + (t->ji[j] + s2 * i_sink[j]))
                                       + (t->gi[j] * li_dt) * s->link_i_in[j]);
        const double vb = vt - ((r_br + li_dt) * i_b - li_dt * s->link_i_in[j]);
        const double i_bulk = t->gb[j] * (vb - s->link_v_bulk[j]);
        const double i_damp = t->gd[j] * (vb - s->link_v_damp[j]);
        const double p_bd = (((r_in[j] * (i_b * i_b) + r_bulk[j] * (i_bulk * i_bulk))
                              + r_damp[j] * (i_damp * i_damp)) + g_div[j] * (vt * vt));

        board_w = board_w + p_bd;
        i_seg[j] = i_s;
        i_in[j] = i_b;
        v_tap[j] = vt;
        v_board[j] = vb;
        v_bulk[j] = s->link_v_bulk[j] + (dt / c_bulk[j]) * i_bulk;
        v_damp[j] = s->link_v_damp[j] + (dt / c_damp[j]) * i_damp;
        v_prev = vt;
      }
      s->link_i_limb[b] = i_seg[s->chain_idx[off]];
      s->link_cm_v[b] = 0.5 * (v_new - v_tap[s->chain_idx[(off + len) - 1]]);
    }
    else
    {
      s->link_i_limb[b] = 0.0;
      s->link_cm_v[b] = 0.0;
    }
    wbc_sil_couple(s->pass, b, s->link_cm_v[b], s->link_i_limb[b], dt);
  }
  for (int i = 0; i < n; i++)
  {
    iseg2[i] = i_seg[i] * i_seg[i];
    iin2[i] = i_in[i] * i_in[i];
    s->link_i_seg[i] = i_seg[i];
    s->link_i_in[i] = i_in[i];
    s->link_v_tap[i] = v_tap[i];
    s->link_v_board[i] = v_board[i];
    s->link_v_bulk[i] = v_bulk[i];
    s->link_v_damp[i] = v_damp[i];
  }
  cable_w = wbc_dot(s->blas, seg_r, 1, iseg2, 1, n) + wbc_dot(s->blas, stub_r, 1, iin2, 1, n);
  v_min = s->link_v_board[0];
  v_max = s->link_v_board[0];
  for (int i = 1; i < n; i++)
  {
    v_min = npminimum(v_min, s->link_v_board[i]);
    v_max = npmaximum(v_max, s->link_v_board[i]);
  }
  s->link_v_min[0] = v_min;
  s->link_v_max[0] = v_max;
  s->link_cable_w[0] = cable_w;
  s->link_cable_j[0] += cable_w * dt;
  s->link_board_w[0] = board_w;
  s->link_board_j[0] += board_w * dt;
}

void wbc_world_link_step(wbc_steps_t *s, int n, const double *i_mot, const double *i_sink, double rest,
                         double *v_new_out, double *share_out)
{
  wbc_link_tree_t tree = {0};
  double          g_bus = 0.0, j_bus = 0.0, dj_bus = 0.0, v_new, share;

  sweep_backward(s, i_mot, i_sink, &tree, &g_bus, &j_bus, &dj_bus);
  v_new = solve_battery(s, rest, dj_bus, g_bus, j_bus);
  share = npclip((v_new - s->onset_v) / (s->clamp_v - s->onset_v), 0.0, 1.0);
  sweep_forward(s, n, v_new, &tree, i_sink, share * share);
  *v_new_out = v_new;
  *share_out = share;
}
