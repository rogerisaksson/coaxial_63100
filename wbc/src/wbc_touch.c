/** wbc_touch.c - what the robot's skin and its soles feel (wbc_imp.h): machine.senses.touch.stepped on its law's
    arrays, numpy's and Python's arithmetic operation for operation (wbc_np.h). Portable C11, the
    host's alone. */
#include "wbc_imp.h"
#include "wbc_np.h"
#include "wbc_libm_arc.h"

#include <math.h>
#include <string.h>

/** Python's math.hypot of two. */
static double hypot2(double a, double b)
{
  const double v[2] = {a, b};

  return pyhypot(v, 2);
}

/** machine.senses.touch.against: `tw` less any axis aimed into what the robot felt (`ox`, `oz`). */
static void against(double ox, double oz, double heading, double along_cos, double felt_ramp_s, const double tw[3],
                    double got[3])
{
  const double rem = hypot2(ox, oz);
  const double w = npmin(1.0, rem / felt_ramp_s);
  const wbc_sc_t at = wbc_sc(heading);
  const double nx = ox / npmax(rem, 1e-9);
  const double nz = oz / npmax(rem, 1e-9);
  const double sh = at.s;
  const double ch = at.c;
  const double cx = (sh * nx) + (ch * nz);
  const double cy = (ch * nx) - (sh * nz);
  const double kx = 1.0 - (w * (1.0 - npmin(1.0, npmax(0.0, ((copysign(1.0, tw[0]) * cx) + along_cos) / (1.0 - along_cos)))));
  const double ky = 1.0 - (w * (1.0 - npmin(1.0, npmax(0.0, ((copysign(1.0, tw[1]) * cy) + along_cos) / (1.0 - along_cos)))));

  got[0] = kx * tw[0];
  got[1] = ky * tw[1];
  got[2] = tw[2];
}

typedef struct
{
  double   f[3];
  double   tw[3];
  double   sway[WBC_IMP_N];
  double   psi[WBC_IMP_N];
  double   z0[WBC_IMP_N];
  double   zb[WBC_IMP_N];
  double   z_new[WBC_IMP_N];
  double   sway_b[WBC_IMP_N];
  double   sway_new[WBC_IMP_N];
  double   sine_new[WBC_IMP_N];
  double   kb[WBC_IMP_N];
  double   db[WBC_IMP_N];
  double   aloft[2];
  double   clear[2];
  wbc_sc_t beat[WBC_IMP_N];
  double   pushed[2][2][3];
  double   sizes[2][2];
  double   lowest[2];
  double   floors[2];
  double   up[2];
  double   w_up[2];
  double   w_edge[2];
  double   unfelt[2];
  double   stance[2];
  double   c_max;
  double   w_opp;
  double   u_b;
  double   u_s;
} touch_ws_t;

static void touch_felt(const wbc_imp_t *k, const wbc_touch_t *t, const double asked[3], double heading, double dt,
                       const double *vel, touch_ws_t *ws)
{
  const double af = npmin(1.0, npmax(0.0, (ws->c_max - t->touched_n) / t->touched_n));
  const double ox = t->state[t->s_felt];
  const double oz = t->state[t->s_felt + 1];
  const double rem = hypot2(ox, oz);
  const double rem_d = npmax(0.0, rem - dt);
  const double fn = hypot2(ws->f[0], ws->f[2]);
  const double vn = hypot2(vel[0], vel[2]);
  const double cv = ((ws->f[0] * vel[0]) + (ws->f[2] * vel[2])) / npmax(fn * vn, 1e-9);
  const double drv0 = fabs(t->out[k->o_sway + k->drive]);

  t->state[t->s_felt] = ((1.0 - af) * (ox * (rem_d / npmax(rem, 1e-9)))) + (af * t->felt_s) * (ws->f[0] / npmax(fn, 1e-9));
  t->state[t->s_felt + 1] = ((1.0 - af) * (oz * (rem_d / npmax(rem, 1e-9)))) + (af * t->felt_s) * (ws->f[2] / npmax(fn, 1e-9));
  ws->w_opp = ((af * npmin(1.0, npmax(0.0, (t->along_cos - cv) / t->opp_cos_band)))
               * npmin(1.0, npmax(0.0, (drv0 - t->drv_on) / t->drv_band))) * (1.0 - t->a[k->a_borne]);
  t->a[k->a_going] = t->a[k->a_going] * (1.0 - ws->w_opp);
  against(t->state[t->s_felt], t->state[t->s_felt + 1], heading, t->along_cos, t->felt_ramp_s, asked, ws->tw);
}

static void touch_brake(const wbc_imp_t *k, const wbc_touch_t *t, const double asked[3], double tw_on, double dt,
                        touch_ws_t *ws)
{
  const double blocked = tw_on * npmin(1.0, npmax(0.0, (hypot2(asked[0], asked[1]) - hypot2(ws->tw[0], ws->tw[1]))
                                                       / t->blocked_m_s));
  const double gain_on = npmin(1.0, npmax(0.0, (npmax(t->st[t->st_now_gain], t->st[t->st_to_gain]) - t->gain_on) / t->gain_band));
  const double hold = gain_on * npmax(npmax(npmax(0.0, t->state[t->s_hold] - dt), blocked * t->blocked_hold_s),
                                      ws->w_opp * t->resume_s);
  const double u_act = npmin(1.0, hold / t->act_ramp_s);
  const double need = t->a[k->a_need] + npmaximum(t->a[k->a_swings], t->a[k->a_swings + 1]);
  double       u_b;
  double       u_s;
  double       u_set;

  t->state[t->s_hold] = hold;
  u_b = npmin(1.0, npmax(0.0, t->state[t->s_brake] + ((2.0 * u_act) - 1.0)
                                                      * (dt / ((t->brake_on_s * u_act) + (t->brake_off_s * (1.0 - u_act))))));
  u_set = (u_act * npmin(1.0, npmax(0.0, (u_b - t->set_brake) / t->set_band)))
          * npmin(1.0, npmax(0.0, 1.0 - (need / t->set_need)));
  u_s = npmin(1.0, npmax(0.0, (t->state[t->s_stand] + (u_set * (dt / t->stand_on_s)))
                              - (1.0 - u_act) * (dt / t->stand_off_s)));
  t->state[t->s_brake] = u_b;
  t->state[t->s_stand] = u_s;
  ws->u_b = u_b;
  ws->u_s = u_s;
  t->state[t->s_drv] = npmin(1.0, npmax(0.0, (t->state[t->s_drv] * (1.0 - ws->w_opp) + (1.0 - u_act) * (dt / t->brake_off_s))
                                             - (u_act * (dt / t->brake_on_s))));
}

static void touch_z0(const wbc_imp_t *k, const wbc_touch_t *t, touch_ws_t *ws)
{ /* measured(FN_AOS): a mode's sine and cosine are one value, wbc_sc's */
  const int n = k->n;

  for (int m = 0; m < n; m++)
  {
    ws->sway[m] = t->out[k->o_sway + m];
    ws->psi[m] = t->out[k->o_psi + m];
    ws->beat[m] = wbc_sc(ws->psi[m]);
    ws->z0[m] = t->out[k->o_ref + m] - (ws->sway[m] * ws->beat[m].s);
    ws->zb[m] = (m == k->axial) ? t->brake_axial : 0.0;
    ws->z_new[m] = (((1.0 - ws->u_b) * ws->z0[m]) + (ws->u_b * (1.0 - ws->u_s)) * ws->zb[m])
                   + (ws->u_b * ws->u_s) * t->rest[t->r_z + m];
    ws->sway_b[m] = 0.0;
  }
  ws->sway_b[k->lateral] = t->brake_lateral * (1.0 - ws->u_s);
  ws->sway_b[k->lift] = ws->sway[k->lift] * (1.0 - ws->u_s);
}

static void touch_write_out(const wbc_imp_t *k, const wbc_touch_t *t, touch_ws_t *ws)
{ /* measured(FN_AOS): a mode's sine and cosine are one value, wbc_sc's */
  const int    n = k->n;
  const double turns = t->out[k->o_turns];

  ws->kb[k->axial] = t->brake_k_axial_n_m;
  ws->kb[k->lateral] = t->brake_k_lat_n_m;
  ws->kb[k->sagittal] = 0.0;
  ws->kb[k->rock] = t->brake_k_rock_n_m;
  ws->db[k->axial] = t->brake_d_axial_n_s_m;
  ws->db[k->lateral] = t->brake_d_lat_n_s_m;
  ws->db[k->sagittal] = t->brake_d_sag_n_s_m;
  ws->db[k->rock] = t->brake_d_rock_n_s_m;
  for (int m = 0; m < n; m++)
  {
    t->out[k->o_ref + m] = ws->z_new[m] + ws->sine_new[m];
    t->out[k->o_rate + m] = (1.0 - ws->u_b) * (t->out[k->o_rate + m] - (ws->sway[m] * turns) * ws->beat[m].c)
                            + (ws->sway_new[m] * turns) * ws->beat[m].c;
    t->out[k->o_acc + m] = ((1.0 - ws->u_b) * t->out[k->o_bend + m]) * (1.0 - npclip(t->out[k->o_held], 0.0, 1.0))
                           - (ws->sine_new[m] * turns) * turns;
    t->out[k->o_sway + m] = ws->sway_new[m];
    t->out[k->o_ks + m] = (((1.0 - ws->u_b) * t->out[k->o_ks + m]) + (ws->u_b * (1.0 - ws->u_s)) * ws->kb[m])
                           + (ws->u_b * ws->u_s) * t->rest[t->r_k + m];
    t->out[k->o_ds + m] = (((1.0 - ws->u_b) * t->out[k->o_ds + m]) + (ws->u_b * (1.0 - ws->u_s)) * ws->db[m])
                           + (ws->u_b * ws->u_s) * t->rest[t->r_d + m];
  }
}

static void touch_soles(const wbc_imp_t *k, const wbc_touch_t *t, touch_ws_t *ws)
{
  const double *touch = &t->y_in[t->touch_at];

  for (int s = 0; s < 2; s++)
  {
    const int     toes = t->ids[t->soles[s][1]];
    const double *r = &t->xmat[9 * toes];
    const double *xp = &t->xpos[3 * toes];
    double        tips[2][3];
    double        tip[2];

    for (int j = 0; j < 2; j++)
    {
      const int seg = t->soles[s][j];

      wbc_mv(&k->blas, &t->xmat[9 * t->ids[seg]], 3, 3, &touch[3 * seg], ws->pushed[s][j]);
      ws->sizes[s][j] = sqrt(wbc_dot(&k->blas, ws->pushed[s][j], 1, ws->pushed[s][j], 1, 3));
    }
    wbc_mm3(&k->blas, t->tips, 2, r, 1, &tips[0][0]);
    for (int p = 0; p < 2; p++)
    {
      tip[p] = xp[1] + tips[p][1];
    }
    ws->lowest[s] = npminimum(tip[0], tip[1]);
    ws->aloft[s] = npclip(1.0 - t->a[k->a_stance + s], 0.0, 1.0);
    ws->clear[s] = t->state[t->s_clear + s];
    ws->stance[s] = t->a[k->a_stance + s];
  }
  (void)wbc_imp_under(k, t->y, t->fr, ws->stance, ws->floors);
  for (int s = 0; s < 2; s++)
  {
    ws->up[s] = npminimum(t->y[k->y_lowest + s], ws->lowest[s]) - ws->floors[s];
    ws->w_up[s] = npclip((ws->up[s] - t->edge_m) / t->edge_ramp_m, 0.0, 1.0) * npmaximum(ws->up[s], 0.0);
    ws->unfelt[s] = npclip(1.0 - npmaximum(ws->sizes[s][0], ws->sizes[s][1]) / t->touched_n, 0.0, 1.0);
  }
  ws->f[0] = 0.0;
  ws->f[1] = 0.0;
  ws->f[2] = 0.0;
  ws->c_max = 0.0;
}

void wbc_touch_step(const wbc_imp_t *k, const wbc_touch_t *t, const double asked[3], double twist[3], double tw_on,
                    double heading, double dt, const double *vel)
{ /* measured(FN_AOS): a mode's sine and cosine are one value, wbc_sc's */
  const int     n = k->n;
  const double *touch = &t->y_in[t->touch_at];
  touch_ws_t    ws;

  (void)memset(ws.f, 0, sizeof(ws.f));
  ws.c_max = 0.0;
  for (int b = 0; b < 4; b++)
  {
    const double *tc = &touch[3 * t->core[b]];
    const double  size = sqrt(((tc[0] * tc[0]) + (tc[1] * tc[1])) + (tc[2] * tc[2]));
    double        turned[3];

    wbc_mv(&k->blas, &t->xmat[9 * t->ids[t->core[b]]], 3, 3, tc, turned);
    for (int j = 0; j < 3; j++)
    {
      ws.f[j] = ws.f[j] + turned[j];
    }
    ws.c_max = (b == 0) ? size : npmaximum(ws.c_max, size);
  }
  touch_felt(k, t, asked, heading, dt, vel, &ws);
  for (int i = 0; i < 3; i++)
  {
    twist[i] = (tw_on * ws.tw[i]) + (1.0 - tw_on) * twist[i];
  }
  touch_brake(k, t, asked, tw_on, dt, &ws);
  touch_z0(k, t, &ws);
  for (int m = 0; m < n; m++)
  {
    ws.sway_new[m] = ((1.0 - ws.u_b) * ws.sway[m]) + (ws.u_b * ws.sway_b[m]);
  }
  ws.sway_new[k->drive] = (t->state[t->s_drv] * ws.sway[k->drive])
                          + ((1.0 - t->state[t->s_drv]) * npmin(ws.sway[k->drive], t->drv_floor)) * (1.0 - ws.u_b);
  for (int m = 0; m < n; m++)
  {
    ws.sine_new[m] = ws.sway_new[m] * ws.beat[m].s;
    ws.kb[m] = t->out[k->o_ks + m];
    ws.db[m] = t->out[k->o_ds + m];
  }
  touch_write_out(k, t, &ws);
  touch_soles(k, t, &ws);
  for (int s = 0; s < 2; s++)
  {
    double edge[2];
    for (int j = 0; j < 2; j++)
    {
      const double *p = ws.pushed[s][j];

      edge[j] = npclip((ws.sizes[s][j] - t->touched_n) / t->touched_n, 0.0, 1.0)
                * npclip((wbc_hypot(p[0], p[2]) - fabs(p[1])) / t->touched_n, 0.0, 1.0);
    }
    ws.w_edge[s] = npmaximum(edge[0], edge[1]);
  }
  t->a[k->a_raise] = npmax(t->a[k->a_raise], npmaximum((ws.clear[0] * ws.w_edge[0]) * ws.w_up[0],
                                                       (ws.clear[1] * ws.w_edge[1]) * ws.w_up[1]));
  for (int s = 0; s < 2; s++)
  {
    t->state[t->s_clear + s] = ws.aloft[s] * npmaximum(ws.clear[s], ws.unfelt[s]);
  }
}
