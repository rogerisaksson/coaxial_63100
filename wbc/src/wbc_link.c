/** wbc_link.c - realistic 2-RC electro-thermal battery model and DC-bus daisy-chain harness helpers
    for wbc_world.c::linked (machine.body.dclink). Bit-exact with Python via wbc_libm.h. The host's alone. */
#include "wbc_world.h"
#include "wbc_libm.h"
#include "wbc_np.h"

#include <math.h>

/* dclink._settled: the link's volts a step on along one of its packs' branches, a v + sink c(v)^2 = r */
static double settled(const wbc_steps_t *s, double a, double r, double sink)
{
  const double band = a * (s->clamp_v - s->onset_v);
  const double past = npmaximum(r - a * s->onset_v, 0.0);
  const double share = npminimum((2.0 * past) / (band + sqrt(band * band + (4.0 * sink) * past)), 1.0);

  return (r - (sink * share) * share) / a;
}

/* Daisy-chain suffix currents, prefix resistive+inductive drops, limb currents, and return-path common-mode. */
void wbc_world_link_chains(wbc_steps_t *s, const double *i_node, double *i_seg, double *v_drop)
{
  const double *restrict seg_r = s->link_seg_r;
  const double *restrict seg_l = s->link_seg_l;
  const double *restrict link_i_seg = s->link_i_seg;
  const double           inv_dt = 1.0 / s->step_s;

  for (int b = 0; b < s->nchains; b++)
  {
    const int off = s->chain_off[b];
    const int len = s->chain_len[b];

    if (len > 0)
    {
      const int last = s->chain_idx[(off + len) - 1];
      double    acc = i_node[last];

      i_seg[last] = acc;
      for (int c = len - 2; c >= 0; c--)
      {
        const int j = s->chain_idx[off + c];

        acc = acc + i_node[j];
        i_seg[j] = acc;
      }
      s->link_i_limb[b] = acc;
      {
        const int j0 = s->chain_idx[off];
        double    drop = seg_r[j0] * i_seg[j0] + seg_l[j0] * ((i_seg[j0] - link_i_seg[j0]) * inv_dt);

        v_drop[j0] = drop;
        for (int c = 1; c < len; c++)
        {
          const int    j = s->chain_idx[off + c];
          const double dv = seg_r[j] * i_seg[j] + seg_l[j] * ((i_seg[j] - link_i_seg[j]) * inv_dt);

          drop = drop + dv;
          v_drop[j] = drop;
        }
        s->link_cm_v[b] = 0.5 * drop;
      }
    }
    else
    {
      s->link_i_limb[b] = 0.0;
      s->link_cm_v[b] = 0.0;
    }
    wbc_sil_couple(s->pass, b, s->link_cm_v[b], s->link_i_limb[b], s->step_s);
  }
}

/* Electro-thermal 2-RC battery step with Plett hysteresis, Arrhenius/low-SoC R, and implicit DC-link solve. */
double wbc_world_link_battery(wbc_steps_t *s, double v, double rest, double sink, double load)
{
  const double left = s->link_left[0];
  const double v_rc1 = s->link_v_rc1[0];
  const double v_rc2 = s->link_v_rc2[0];
  const double v_hyst = s->link_v_hyst[0];
  const double temp_c = s->link_temp_c[0];
  const double dt = s->step_s;
  const double t_k = npmaximum(temp_c + 273.15, s->temp_min_k);
  const double ft = wbc_exp(s->r_temp_k * (1.0 / t_k - 1.0 / s->temp_ref_k));
  const double u_low = npmaximum(0.0, (0.20 - left) / 0.20);
  const double f_soc = 1.0 + s->r_soc_low * (u_low * u_low);
  const double r_eff = (s->pack_ohm * ft) * f_soc;
  const double r1_eff = s->r1_ohm * ft;
  const double r2_eff = s->r2_ohm * ft;
  const double emf = ((rest - v_rc1) - v_rc2) - v_hyst;
  const double held = s->link_f / dt;
  const double inv_r = 1.0 / r_eff;
  const double v_new = npmaximum(settled(s, held + inv_r, (held * v + emf * inv_r) - load, sink),
                                 settled(s, held, (held * v - s->charge_a) - load, sink));
  const double drawn = npmaximum((emf - v_new) * inv_r, -s->charge_a);
  const double eff_i = (drawn < 0.0) ? (s->coulomb_eff * drawn) : drawn;
  const double left_new = npmaximum(npminimum(left - eff_i * s->per_a, 1.0), 0.0);
  const double a1 = wbc_exp(-dt / s->tau1_s);
  const double a2 = wbc_exp(-dt / s->tau2_s);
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
  return v_new;
}
