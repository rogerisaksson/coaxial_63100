/** harness_world.h - the flat C API harness_world.c lays over wbc_world.c, declared once: tools.cores.world
    calls it through ctypes. */
#ifndef WBC_HARNESS_WORLD_H
#define WBC_HARNESS_WORLD_H

#include "wbc_world.h"
#include "wbc_gmo.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

/** A stage of MuJoCo's step (mj_step1): its model, its data. */
typedef void (*wbh_stage_t)(const void *model, void *data);

/** The stage asked last joined: waited for where it still runs; 1 where one was asked, else 0. */
API int wbh_world_behind(void);
/** `stage` of `model` on `data` begun on the thread beside - started at its first -, one asked before joined first:
    1, or 0 where the host gives no thread (nothing begun). */
API int wbh_world_ahead(wbh_stage_t stage, const void *model, void *data);
API int wbh_steps_size(void);
API int wbh_link_knots(void);
API int wbh_boxes_size(void);
API void wbh_world_rated(wbc_steps_t *s, double span);
API void wbh_world_drives(wbc_steps_t *s, double since);
API void wbh_world_stuck_step(wbc_steps_t *s);
API void wbh_world_before(wbc_steps_t *s, double since);
API void wbh_world_contacts_after(wbc_steps_t *s);
API void wbh_world_rest_after(wbc_steps_t *s);
API void wbh_world_after(wbc_steps_t *s);
API int wbh_world_ahead_pelvis(wbc_steps_t *s, wbh_stage_t stage, const void *model, void *data);
API void wbh_world_join_before(wbc_steps_t *s, double since);
API int wbh_world_split_after(wbc_steps_t *s, wbh_stage_t stage, const void *model, void *data);
API int wbh_world_advance(wbc_steps_t *s, wbh_stage_t step1, wbh_stage_t step2, const void *model,
                          double span, double now, int ahead);
API void wbh_world_posed(wbc_kinematics_t kin, const struct mjModel_ *m, struct mjData_ *d, int n, int nq,
                         const double *qpos, int nb, const int *bodies, int nj, const int *jnt,
                         double *xpos, double *xmat, double *axis, double *anchor);
API int wbh_world_paired(const wbc_steps_t *s, const unsigned char *a, const unsigned char *b, double below);
API int wbh_world_contacted(const struct mjData_ *d, wbc_contacts_t *c);
API int wbh_held_size(void);
API int wbh_world_held(struct mjData_ *d, const wbc_held_t *h);
API int wbh_stuck_size(void);
API void wbh_world_stuck(struct mjData_ *d, wbc_stuck_t *k);
API void wbh_world_slipped(const struct mjData_ *d, wbc_stuck_t *k);
API int wbh_gmo_behind(void);
API int wbh_gmo_ahead(wbc_gmo_t *o, const double *base, const double *q, const double *u, double dt);
API void wbh_gmo_prepare(double *base, double *q, double *u, int nu, const double *qpos, const double *v);

#endif
