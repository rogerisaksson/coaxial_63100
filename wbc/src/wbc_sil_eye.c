/** wbc_sil_eye.c - a bus's line (wbc_sil.c): its cable, its ends and what they leave of a bit's eye, what the drives' current
    couples into it. Portable C11. */
#include "wbc_sil_internal.h"

#include "wbc_libm.h"

#include <stdbool.h>
#include <math.h>
#include <stddef.h>

/* Recompute reflection coefficient, attenuation, and nominal differential eye height from termination. */
static void sil_recompute_eye(wbc_sil_bus_t *bus)
{
  const double z = bus->z_eff_ohm;
  const double rt = (bus->term_ohm > 0.0) ? bus->term_ohm : 0.0;
  const double denom = rt + z;
  const double gamma = (denom > 0.0) ? ((rt - z) / denom) : -1.0;
  const double alpha = (z > 0.0) ? (bus->r_ac_ohm_m / (2.0 * z)) : 0.0;
  const double atten = wbc_exp(-alpha * bus->length_m);
  const double ag = fabs(gamma);
  const double div = (denom > 0.0) ? ((2.0 * rt) / denom) : 0.0;

  bus->gamma = gamma;
  bus->atten = atten;
  bus->v_eye_nom = bus->v_launch * atten * div * ((1.0 - ag) / (1.0 + ag)) * (1.0 - bus->gamma_stub);
  bus->v_eye = bus->v_eye_nom;
}

void wbc_sil_line(int bus_id, double length_m, double z0_ohm, double z_eff_ohm, double prop_s,
                  double r_ac_ohm_m, double l_h_m, double c_f_m, double node_c_f, double term_ohm,
                  double v_launch, double cm_min_v, double cm_max_v, double v_th, double m_xtalk_h,
                  double gamma_stub)
{
  wbc_sil_bus_t *bus = wbc_sil_bus_of(bus_id);

  if (bus != NULL)
  {
    bus->length_m = length_m;
    bus->z0_ohm = z0_ohm;
    bus->z_eff_ohm = z_eff_ohm;
    bus->prop_s = prop_s;
    bus->r_ac_ohm_m = r_ac_ohm_m;
    bus->l_h_m = l_h_m;
    bus->c_f_m = c_f_m;
    bus->node_c_f = node_c_f;
    bus->term_ohm = term_ohm;
    bus->v_launch = v_launch;
    bus->cm_v = 0.0;
    bus->cm_min_v = cm_min_v;
    bus->cm_max_v = cm_max_v;
    bus->v_th = v_th;
    bus->m_xtalk_h = m_xtalk_h;
    bus->gamma_stub = gamma_stub;
    bus->i_prev = 0.0;
    bus->line_set = 1;
    sil_recompute_eye(bus);
  }
}

void wbc_sil_couple(const wbc_world_t *w, int bus_id, double cm_v, double i_limb, double dt)
{
  wbc_sil_bus_t *bus = ((w == NULL) || wbc_sil_of(w)) ? wbc_sil_bus_of(bus_id) : NULL;

  if (bus != NULL)
  {
    const bool   coupled = (bus->line_set != 0) && (dt > 0.0);
    const double v_noise = coupled ? (bus->m_xtalk_h * fabs(i_limb - bus->i_prev) / dt) : 0.0;
    const double left = (bus->v_eye_nom > v_noise) ? (bus->v_eye_nom - v_noise) : 0.0;

    bus->cm_v = cm_v;
    bus->v_eye = coupled ? left : bus->v_eye;
    bus->i_prev = i_limb;
  }
}

void wbc_sil_terminate(int bus_id, double term_ohm)
{
  wbc_sil_bus_t *bus = wbc_sil_bus_of(bus_id);

  if (bus != NULL)
  {
    bus->term_ohm = term_ohm;
  }
  if ((bus != NULL) && (bus->line_set != 0))
  {
    sil_recompute_eye(bus);
  }
}

void wbc_sil_health(int bus_id, double *out)
{
  const wbc_sil_bus_t *bus = wbc_sil_bus_of(bus_id);

  if ((bus != NULL) && (out != NULL))
  {
    out[0] = bus->length_m;
    out[1] = bus->z_eff_ohm;
    out[2] = bus->prop_s;
    out[3] = bus->gamma;
    out[4] = bus->v_eye_nom;
    out[5] = bus->v_eye;
    out[6] = bus->cm_v;
  }
}
