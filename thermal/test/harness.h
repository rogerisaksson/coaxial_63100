/** harness.h - The flat C API harness.c lays over thermal/, as test_thermal_core.py binds it. */
#ifndef THERMAL_HARNESS_H
#define THERMAL_HARNESS_H

#include "thermal.h"
#include "thermal_ident.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

/** An identification beside an observer: the host holds it by its address alone. */
typedef struct ident_box ident_box_t;

API int thm_nodes(void);
API int thm_edges(void);
API int thm_budget_slots(void);
API int thm_load_slots(void);
API int thm_loss_slots(void);
API int thm_edge_end(int edge, int which);
API thermal_t *thm_new(float celsius);
API void thm_free(thermal_t *th);
API void thm_ambient(thermal_t *th, float celsius);
API void thm_place(thermal_t *th, int node, float celsius);
API float thm_at(const thermal_t *th, int node);
API int thm_set_node(thermal_t *th, int node, float k_per_w, float capacity);
API int thm_set_edge(thermal_t *th, int edge, float k_per_w);
API int thm_set_board(thermal_t *th, float to_ambient, float capacity);
API float thm_edge_r(const thermal_t *th, int edge);
API void thm_cfg(const thermal_t *th, float *out);
API void thm_bulk(const thermal_t *th, float *out);
API void thm_application(thermal_t *th, int app);
API float thm_air_rpm(int app, float speed_rpm, float airspeed_m_s);
API void thm_set_rad_board_stator(thermal_t *th, float w_per_k);
API float thm_ntc(const thermal_t *th);
API float thm_capacity(const thermal_t *th, int node);
API float thm_to_ambient_at(const thermal_t *th, int node, float rise_k, float speed_rpm);
API void thm_step_at(thermal_t *th, const float *watt, float ntc_c, float afe_c, float mcu_c,
                     float speed_rpm, float dt_s);
API void thm_budget_capped(const thermal_t *th, const float *watt, const float *limit_c,
                           const float *trip_c, float throttle_at, float lookahead_s,
                           const float *undriven, float *out);
API void thm_budget(const thermal_t *th, const float *watt, const float *limit_c,
                    float throttle_at, float lookahead_s, const float *undriven, float *out);
API float thm_node_derate(const thermal_t *th, const float *watt, const float *limit_c,
                          float throttle_at, float lookahead_s, const float *undriven, int node);
API float thm_junction(const thermal_t *th, const float *watt, int node);
API void thm_power_r(const float *load, const float *phase_c, float r_phase, float *out);
API float thm_coss_energy(float volts);
API ident_box_t *thm_ident_new(const thermal_t *th, float noise_k);
API void thm_ident_free(ident_box_t *box);
API int thm_ident_run(ident_box_t *box, thermal_t *th, const float *watt, float ntc_c,
                      float afe_c, float mcu_c, float speed_rpm, float dt_s);
API float thm_ident_scale(const ident_box_t *box, int which);
API float thm_ident_sigma(const ident_box_t *box, int which);
API int thm_ident_state(const ident_box_t *box);
API float thm_ident_innovation(const ident_box_t *box);
API int thm_ident_updates(const ident_box_t *box);
API float thm_ident_margin(const ident_box_t *box, float floor);
API float thm_ident_doubt(const ident_box_t *box);
API float thm_ident_ambient(const ident_box_t *box);
API void thm_losses(float *out);

#endif /* THERMAL_HARNESS_H */
