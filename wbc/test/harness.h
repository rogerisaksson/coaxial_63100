/** harness.h - the flat C API harness.c lays over wbc/, declared once: test_wbc_core.py calls it through
    ctypes. */
#ifndef WBC_HARNESS_H
#define WBC_HARNESS_H

#include "wbc.h"
#include "wbc_beat.h"
#include "wbc_registry.h"
#include "wbc_imp.h"
#include "wbc_move.h"
#include "wbc_step.h"
#include "wbc_pass.h"
#include "wbc_rcu.h"
#include "wbc_gmo.h"
#include "wbc_soa.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API int wbh_links(void);
API int wbh_n(void);
API const char *wbh_name(int link);
API int wbh_parent(int link);
API void wbh_pose(const double *base, const double *q, double *t);
API void wbh_mass(double *m);
API void wbh_bias(const double *u, double *h);
API void wbh_point(int link, const double *r, double *out);
API void wbh_jacobian(int link, const double *r, double *j);
API double wbh_seconds(const double *base, const double *q, const double *u, int a, int b,
                       int reps);
API void wbh_com(double *com, double *j);
API void wbh_drift(int link, const double *r, double *out);
API void wbh_momentum(const double *com, double *k);
API void wbh_stack_init(void);
API void wbh_stack(const double *base, const double *q, const double *u, const wbc_ask_t *ask,
                   wbc_out_t *out);
API double wbh_stack_seconds(const double *base, const double *q, const double *u,
                             const wbc_ask_t *ask, int reps);
API void wbh_wrench_init(void);
API void wbh_wrench(const double *base, const double *q, const double *u, const wbc_ask_t *ask,
                    wbc_out_t *out);
API double wbh_wrench_seconds(const double *base, const double *q, const double *u,
                              const wbc_ask_t *ask, int reps);
API int wbh_ortho_row_size(void);
API void wbh_ortho_row(const void *wire, uint32_t *head, float *p);
API void wbh_pass_drives(wbc_drives_t *p, double dt, double wo, double wo3, double ys, double stood0, double stood1,
                         int in_hop, int wb);
API void wbh_pass_tick(wbc_tick_t *t, double dt, double now, double wo, double limp);
API int wbh_tick_size(void);
API int wbh_beat_size(void);
API void wbh_beat_felt(wbc_beat_t *b, double dt);
API void wbh_beat_drive(wbc_beat_t *b, double dt, double now, double wo, double limp);
API void wbh_beat_passed(wbc_beat_t *b, double dt, double now, double wo, double limp);
API void wbh_pass_ctrl(wbc_world_t *w, double span, const double *ahead, const double *wrate);
API void wbh_pass_motor(wbc_world_t *w, double step_s);
API int wbh_pass_paired(const unsigned char *geom, const unsigned char *pos, ptrdiff_t stride, int ncon,
                        const unsigned char *a, const unsigned char *b, double below);
API void wbh_pass_averaged(const wbc_world_t *w, double k, double *torque, double *power);
API int wbh_world_size(void);
API void wbh_pass_metered(wbc_world_t *w, const double *speed, double step_s);
API void wbh_pass_felt(const wbc_world_t *w, double *y, int quat_at, int gyro_at, int accel_at, int q_at,
                       int qd_at, int qm_at);
API void wbh_pass_contacts(wbc_contacts_t *c, int ncon, const char *pos, const double *efc_force, const double *efc_R);
API int wbh_pass_tapped(const wbc_contacts_t *c, int ncon, const char *pos, const double *efc_force,
                        const double *efc_vel, const int *at, int width, int cap, double *out);
API void wbh_pass_sensed(const wbc_contacts_t *c, double *y, int load_at, int touch_at, int press_at, int cop_at,
                         int cells_at, int at_at, int give_at, int nrm_at);
API void wbh_pass_heat_load(wbc_heat_t *h, const double *torques, const double *qd);
API void wbh_pass_heat(wbc_heat_t *h, double dt, const double *air, const double *rds, int envelope);
API void wbh_pass_heat_peak(const wbc_heat_t *h, double *out);
API double wbh_pass_drawn(const wbc_world_t *w, const double *tau, const double *speed, const double *loss,
                          const unsigned char *driven, const double *testing, const double *ohm,
                          double housekeeping_w, double switching_w);
API int wbh_imp_size(void);
API double wbh_imp_surety(const wbc_imp_t *k, const wbc_surety_t *s, double prev, double dt, double ct, double t,
                          double *vec);
API int wbh_surety_size(void);
API void wbh_touch_step(const wbc_imp_t *k, const wbc_touch_t *t, const double *asked, double *twist, double tw_on,
                        double heading, double dt, const double *vel);
API int wbh_touch_size(void);
API void wbh_registry_passed(wbc_registry_t *r, const int64_t *live, int nl, const double *movable, const double *pos,
                             const double *quat, double dt);
API int wbh_registry_seen(wbc_registry_t *r, int n, const double *centre, const double *half, const double *R,
                          const int64_t *ids, const double *clear, const int64_t *codes, const int64_t *live, int nl,
                          const int64_t *slot_codes, double t, int everywhere, const double *pos, const double *quat);
API int wbh_registry_size(void);
API void wbh_twist_step(const wbc_imp_t *k, const wbc_twist_t *t, double dt, const double *vel, const double *held,
                        const double *prior);
API int wbh_twist_size(void);
API void wbh_wait_held(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *a, const double *out,
                       double t, double dt, double held_s, double *got);
API void wbh_wait_risen(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                        const double *a, const double *st, double t, double dt, double prop_until, double *got);
API void wbh_wait_landed(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *st,
                         double t, double dt, double *got);
API void wbh_wait_sunk(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                       double t, double dt, double *got);
API void wbh_wait_borne(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                        double t, double dt, double *got);
API void wbh_wait_backs(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *a, const double *out,
                        const double *y, const double *fr, double *st, double t, double dt, double *got);
API void wbh_wait_played(const wbc_wait_t *w, double *tab, int n, double t, double dt, double *got);
API void wbh_wait_latched(const wbc_imp_t *k, const wbc_wait_t *w, const double *tab, int n, const double *y,
                          const double *fr, const double *a, double *st, double t, double dt);
API int wbh_wait_size(void);
API void wbh_wait_woken(const wbc_imp_t *k, const wbc_wait_t *w, const double *tab, int n, double *st, double t,
                        double dt);
API int wbh_wait_rows(void);
API int wbh_bedexit_size(void);
API void wbh_bedexit_laid(const wbc_bedexit_t *b, const double *q_deg, double t, double *state);
API double wbh_bedexit_step(const wbc_bedexit_t *b, double *state, double *cmd, const double *q_deg, double t,
                            double dt, double soles, double shins, double pitch);
API int wbh_scoot_size(void);
API void wbh_scoot_laid(double *state);
API double wbh_scoot_step(const wbc_scoot_t *s, double *state, double *cmd, double dt, double pitch, double hands,
                          double left, double right, double back, double turn, double heading);
API int wbh_sensed_size(void);
API void wbh_sensed_laid(double *state);
API double wbh_sensed_step(const wbc_sensed_t *b, double *state, double *cmd, double dt, double soles, double along,
                           double half, double pitch, double speed, double over);
API void wbh_brace_scaled(const wbc_brace_t *b, const double *M, const double *w_up, double *Ms);
API void wbh_brace_blend(const wbc_brace_t *b, const double *M, const double *Ms, const double *q, const double *v,
                         const double *h, const double *posture, double *qacc, double *tau, unsigned char *over,
                         double sw, double bw, double d_ax, double d_lat, double w_hop, const double *w_up,
                         const double *stance, double *jeff, double *leg_kp);
API int wbh_brace_size(void);
API void wbh_np_probe(int which, const double *a, const double *b, double *out, int n, const wbc_blas_t *l);
API void wbh_np_libm(int n, const double *in, double *out);
API int wbh_step(wbc_step_t *p);
API int wbh_chain(wbc_step_t *p);
API void wbh_step_sizes(int *out);
API void wbh_pass_hem(int n, double dt, const double *ap, const double *om, const double *alb, const double *c,
                      double *state, double *q, double *v, double *a, unsigned char *hit);
API void wbh_sil_init(wbc_world_t *w, int nbuses, const int *counts, const int *joints);
API void wbh_sil_drive(wbc_world_t *w, int n_idx, const int *idx, const double *target,
                       const double *feed, const double *kp, const double *limit);
API double wbh_played_step(wbc_played_t *p, double t, double dt, const double *senses);
API double wbh_sil_played(wbc_played_t *p, double t, double dt, const double *senses);
API int wbh_played_size(void);
API void wbh_sil_stats(int bus_id, unsigned long long *counts, double *wire_s);
API void wbh_sil_noise(double ber, unsigned int seed);
API void wbh_sil_burst(int bus_id, int frames);
API int wbh_sil_stalest(int *bus_id);
API void wbh_sil_off(wbc_world_t *w);
API void wbh_sil_line(int bus_id, double length_m, double z0_ohm, double z_eff_ohm, double prop_s,
                      double r_ac_ohm_m, double l_h_m, double c_f_m, double node_c_f, double term_ohm,
                      double v_launch, double cm_min_v, double cm_max_v, double v_th, double m_xtalk_h,
                      double gamma_stub);
API void wbh_sil_couple(const wbc_world_t *w, int bus_id, double cm_v, double i_limb, double dt);
API void wbh_sil_terminate(int bus_id, double term_ohm);
API void wbh_sil_health(int bus_id, double *out);
API int wbh_sil_wire(int bus_id, const unsigned char *frame, int len, unsigned char *wire);
API long long wbh_rcu_at(const void *block, int what, int k);
API int wbh_rcu_tap(void *block, int ring, const double *sample, int n);
API long long wbh_rcu_taken(void *block, double *table, long long *rows);
API long long wbh_rcu_published(void *block, const double *table, long long rows);
API int wbh_gmo_size(void);
API void wbh_gmo_offsets(long long *out);
API void wbh_gmo_felt(wbc_gmo_t *o, const double *r, const double *accel, const double *tau, const double *qm,
                      const double *q, double dt);
API void wbh_gmo_step(wbc_gmo_t *o, const double *base, const double *q, const double *u, double dt);
API void wbh_soa_offsets(long long *out);
API void wbh_soa_biquad(const void *words, int k, const float *x, float *y, int n);

#endif
