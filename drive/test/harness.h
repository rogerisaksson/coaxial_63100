/** harness.h - The flat C API harness.c lays over drive/, as tools/cores/drive.py binds it. */
#ifndef DRIVE_HARNESS_H
#define DRIVE_HARNESS_H

#include "drive.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API drive_t *drv_new(float ts);
API void drv_free(drive_t *d);
API int drv_param_count(void);
API void drv_params_set(drive_t *d, const float *v, int n);
API void drv_params_get(const drive_t *d, float *v, int n);
API void drv_setpoints_set(drive_t *d, const float *v, int n);
API void drv_setpoints_get(const drive_t *d, float *v, int n);
API const char *drv_mode_refused(const drive_t *d, int mode, int enabled, int powered);
API const char *drv_set_mode(drive_t *d, int mode, int enabled, int powered);
API void drv_set_theta(drive_t *d, float theta);
API int drv_step(drive_t *d, const float *i3, float vdc, int enabled, float *duty3);
API int drv_state_count(void);
API void drv_state(const drive_t *d, float *v, int n);
API int drv_window_count(void);
API void drv_window(drive_t *d, double *v, int n);
API void drv_moments_arm(drive_t *d, unsigned periods);
API void drv_moments_feed(drive_t *d, const int *codes4);
API int drv_moments_count(void);
API void drv_moments(const drive_t *d, double *v, int n);
API int drv_model_param_count(void);
API void drv_model_params_set(drive_t *d, const float *v, int n);
API void drv_source(drive_t *d, int model);
API void drv_model_state(const drive_t *d, float *v);
API void drv_obs_step(drive_t *d, float va, float vb, float ia, float ib);
API void drv_obs_sync(drive_t *d, float theta, float omega);
API void drv_obs(const drive_t *d, float *v, int n);
API int drv_step_virtual(drive_t *d, float *duty3);
API float drv_svm(float va, float vb, float vdc, float *duty3);
API void drv_clarke(const float *iabc, float *ab);
API void drv_park(float alpha, float beta, float theta, float *dq);
API void drv_inv_park(float dd, float q, float theta, float *ab);
API float drv_wrap(float theta);
API float drv_tanh(float x);
API float drv_dt_volts(const drive_t *d, float amps);
API float drv_room(const drive_t *d);
API float drv_hex_clamp(float *ab, float vdc, float v_frac);
API int drv_thermal_param_count(void);
API void drv_thermal_params_get(const drive_t *d, float *v, int n);
API void drv_thermal_params_set(drive_t *d, const float *v, int n);
API void drv_thermal_init(drive_t *d, float t_pcb);
API void drv_set_pcb_temp(drive_t *d, float t_ntc);
API void drv_set_leg_path(drive_t *d, float k_per_w);
API void drv_set_wep(drive_t *d, float gamma_wep);
API int drv_thermal_state_count(void);
API void drv_thermal_state(const drive_t *d, float *v, int n);

#endif /* DRIVE_HARNESS_H */
