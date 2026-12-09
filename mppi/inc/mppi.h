/** mppi.h - plane rollout layout: written by host/tools/cores/defaults.py, not by hand. */
#ifndef MPPI_H
#define MPPI_H

/* Single-source rollout constants, weights, and reference row indices for CPU (gcc/ctypes)
 * and CUDA (NVRTC); generated from tools.cores.defaults and consumed by machine.aircraft.se3mpc. */

/* The model's constants, in this order (machine.aircraft.se3mpc.CONSTS). */
enum {
    MP_MASS, MP_GRAVITY, MP_K_THRUST, MP_K_PITCH, MP_K_ROLL, MP_K_YAW, MP_K_DRAG, MP_RHO,
    MP_AREA, MP_CL_ALPHA, MP_SPAN, MP_STAB, MP_FIN, MP_ARM, MP_WQ, MP_STALL, MP_BLEND,
    MP_CD_LIFT, MP_J0, MP_PITCH, MP_PROP_R, MP_CL_ALPHA_A, MP_CDA, MP_AREA_A, MP_CD0, MP_CDI,
    MP_SHARE, MP_IX, MP_IY, MP_IZ, MP_K_FLOOR, MP_C_FLOOR, MP_SIDE, MP_A_DISC, MP_PROP_BASE,
    MP_PROP_LOAD, MP_PROP_SURF, MP_INFLOW_FLOOR, MP_WAKE_FLOOR, MP_TOUCH, MP_SKIM,
    MP_INFLOW_GAIN, MP_CLE_GAIN, MP_SLIP_REG_SQ, MP_RESERVE_LIM, MP_CONSTS
};

/* Branchless step ramp, numerical guards, tail-skim height sentinel, and rollout cost ceiling. */
#define MPPI_POS_SLOPE 1e12
#define MPPI_V2_EPS    1e-6
#define MPPI_SP_EPS    1e-12
#define MPPI_LOW_INIT  1e3
#define MPPI_COST_CAP  1e18

/* The cost's weights, in this order (machine.aircraft.se3mpc.WEIGHTS); each a sum over steps. */
enum {
    MW_X, MW_Y, MW_Z, MW_SPEED, MW_BELLY, MW_NOSE, MW_SPIN, MW_RESERVE, MW_TOUCH, MW_CRASH,
    MW_EASE, MW_THRUST, MW_SKIM, MW_WEIGHTS
};

/* A step's reference: place, speed, belly and nose directions and weights, tail skim and height. */
enum {
    MR_PLACE = 0, MR_SPEED = 3, MR_BELLY = 6, MR_NOSE = 9, MR_W_BELLY = 12, MR_W_NOSE, MR_SKIM,
    MR_W_SKIM, MR_W_HEIGHT, MR_REF
};

#ifndef MPPI_FN
#define MPPI_FN
#endif

MPPI_FN double mppi_plane_rollout(const double *x0, const double *u, const double *ref,
                                  const double *k, const double *c, int nc, int ns,
                                  const double *r, int nr, const double *weight, const double *u0,
                                  int h, double dt, double w_p, double w_v, const double *wind);

void mppi_plane_costs(const double *x0, const double *u, const double *ref, const double *k,
                      const double *c, int nc, int ns, const double *r, int nr,
                      const double *weight, const double *u0, int n, int h, double dt, double w_p,
                      double w_v, const double *wind, double *cost);

#endif /* MPPI_H */
