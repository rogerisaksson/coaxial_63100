/** mppi_plane.c - a plane's rollouts and their costs (mppi.h): no branch the data decides */
#ifndef __CUDACC_RTC__
#include <math.h>
#include <stddef.h>
#include "board_units.h"
#include "mppi.h"
#define MPPI_RESTRICT restrict
#endif
#ifdef __CUDACC_RTC__
#define MPPI_RESTRICT
#endif

#define SQ(a) ((a) * (a))
/* 1 over 0, 0 at or under it, a ramp below 1 / MPPI_POS_SLOPE: a step the data takes, as arithmetic. */
#define POS(x) fmin(1.0, fmax(0.0, (x) * MPPI_POS_SLOPE))

/* The air's constants a rollout's steps read (`plane_air`), made once a rollout of the plane's own, its propeller's
   speed and the wind: what each step would make again of them. */
typedef struct {
    double wx;
    double wy;
    double wz;
    double mg;
    double wp2;
    double j_den;
    double wake_den;
    double c_inf;
    double k_thr_wp2;
    double neg_rho_side;
    double k_cle;
    double span2;
} mppi_air_t;

/* A step's air forces on the plane at `v`, `R` and controls `ut`: `F` and intermediates `air[5]`. */
static MPPI_FN void plane_air_forces(const mppi_air_t *ka, const double *MPPI_RESTRICT k, const double *MPPI_RESTRICT v,
                                     const double *MPPI_RESTRICT R, const double *MPPI_RESTRICT ut,
                                     double *MPPI_RESTRICT F, double air_s[5])
{
    const double ax = v[0] - ka->wx;
    const double ay = v[1] - ka->wy;
    const double az = v[2] - ka->wz;
    const double sx = R[0];
    const double sy = R[3];
    const double sz = R[6];
    const double nx = R[1];
    const double ny = R[4];
    const double nz = R[7];
    const double bx = R[2];
    const double by = R[5];
    const double bz = R[8];
    const double along = (ax * nx) + (ay * ny) + (az * nz);
    const double vh = hypot(ax, az);
    const double air = sqrt((ax * ax) + (ay * ay) + (az * az));
    const double uxb = (ax * sx) + (ay * sy) + (az * sz);
    const double jj = fmax(0.0, 1.0 - (along / ka->j_den));
    const double share = jj * (1.0 + (ka->c_inf * fmin(k[MP_INFLOW_FLOOR], vh / ka->wake_den)));
    const double lift = ka->k_thr_wp2 * share;
    const double uy = fmax(0.0, along);
    const double uz = (ax * bx) + (ay * by) + (az * bz);
    const double v2 = (uy * uy) + (uz * uz);
    const double on = POS(uy) * POS(v2 - MPPI_V2_EPS);
    const double alpha = atan2(uz, (on * uy) + (1.0 - on));
    const double flat = fmin(1.0, fmax(0.0, (fabs(alpha) - k[MP_STALL]) / k[MP_BLEND]));
    const double sa = sin(alpha);
    const double ca = cos(alpha);
    const double cln = k[MP_CL_ALPHA] * alpha;
    const double cl = ((1.0 - flat) * cln) + (flat * 2.0 * sa * ca);
    const double cd = ((1.0 - flat) * k[MP_CD_LIFT] * cln * cln) + (flat * 2.0 * sa * sa);
    const double q = on * 0.5 * k[MP_RHO] * k[MP_AREA] * v2;
    const double sp = sqrt(fmax(v2, MPPI_SP_EPS));
    const double dx = ((uy * nx) + (uz * bx)) / sp;
    const double dy = ((uy * ny) + (uz * by)) / sp;
    const double dz = ((uy * nz) + (uz * bz)) / sp;
    const double lx = ((uz * nx) - (uy * bx)) / sp;
    const double ly = ((uz * ny) - (uy * by)) / sp;
    const double lz = ((uz * nz) - (uy * bz)) / sp;
    const double slip = ka->neg_rho_side * air * uxb;
    const double cle = ka->k_cle * hypot(ut[1], ut[2]);
    const double dn = 0.5 * k[MP_RHO] * (k[MP_CDA] + (k[MP_AREA_A] * (k[MP_CD0] + (k[MP_CDI] * cle * cle)))) * air;

    F[0] = (lift * nx) + (q * cl * lx) - (q * cd * dx) + (slip * sx) - (dn * ax);
    F[1] = (lift * ny) + (q * cl * ly) - (q * cd * dy) + (slip * sy) - (dn * ay) - ka->mg;
    F[2] = (lift * nz) + (q * cl * lz) - (q * cd * dz) + (slip * sz) - (dn * az);
    air_s[0] = along;
    air_s[1] = share;
    air_s[2] = uy;
    air_s[3] = uz;
    air_s[4] = uxb;
}

/* A step's air moments `T` on the plane from `plane_air_forces`'s `air_s`. */
static MPPI_FN void plane_air(const mppi_air_t *ka, const double *MPPI_RESTRICT k, const double *MPPI_RESTRICT v,
                              const double *MPPI_RESTRICT R, const double *MPPI_RESTRICT w,
                              const double *MPPI_RESTRICT ut, double *MPPI_RESTRICT F, double *MPPI_RESTRICT T)
{
    double       air_s[5];
    plane_air_forces(ka, k, v, R, ut, F, air_s);
    const double along = air_s[0];
    const double share = air_s[1];
    const double uy = air_s[2];
    const double uz = air_s[3];
    const double uxb = air_s[4];
    const double el = ut[1];
    const double ai = ut[2];
    const double ru = ut[3];
    const double lift = ka->k_thr_wp2 * share;
    const double wq = k[MP_WQ];
    const double qw = wq * along;
    const double qd = wq * fabs(along);
    const double qs = (0.5 * k[MP_RHO] * uy * uy) + (fmax(0.0, lift) / k[MP_A_DISC]);
    const double prop = (k[MP_PROP_BASE] + (k[MP_PROP_LOAD] * share) + (k[MP_PROP_SURF] * ((el * el) + (ai * ai))))
                        * k[MP_K_DRAG] * ka->wp2;
    const double arm = k[MP_ARM];

    T[0] = (k[MP_K_PITCH] * qs * el) + (arm * k[MP_STAB] * ((qw * uz) - (qd * arm * w[0])));
    T[1] = (k[MP_K_ROLL] * qs * ai) - prop - (qd * k[MP_AREA] * ka->span2 * w[1]);
    T[2] = (k[MP_K_YAW] * qs * ru) - (arm * k[MP_FIN] * ((qw * uxb) + (qd * arm * w[2])));
}

/* The attitude `R` turned by the spin `w` over `dt`, by the exponential map: `R` times Rodrigues' increment. */
static MPPI_FN void turned(double *R, const double *w, double dt)
{
    const double wnorm = sqrt((w[0] * w[0]) + (w[1] * w[1]) + (w[2] * w[2]));
    const double tt = wnorm * dt;
    const double s1 = sin(tt);
    const double c1 = 1.0 - cos(tt);
    double e[3];
    double kx[9];
    double inc[9];
    double Rn[9];
    for (int i = 0; i < 3; i++) { e[i] = w[i] / fmax(wnorm, MPPI_SP_EPS); }
    kx[0] = 0.0; kx[1] = -e[2]; kx[2] = e[1]; kx[3] = e[2]; kx[4] = 0.0; kx[5] = -e[0];
    kx[6] = -e[1]; kx[7] = e[0]; kx[8] = 0.0;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            inc[(3 * i) + j] = (s1 * kx[(3 * i) + j])
                               + (c1 * ((kx[3 * i] * kx[j]) + (kx[(3 * i) + 1] * kx[3 + j])
                                        + (kx[(3 * i) + 2] * kx[6 + j])));
        }
    }
    for (int i = 0; i < 3; i++) { inc[4 * i] += 1.0; }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            Rn[(3 * i) + j] = (R[3 * i] * inc[j]) + (R[(3 * i) + 1] * inc[3 + j]) + (R[(3 * i) + 2] * inc[6 + j]);
        }
    }
    for (int i = 0; i < 9; i++) { R[i] = Rn[i]; }
}

/* The floor under the plane's `nc` contact points: spring, damper and slip friction into `F` and `T`. */
static MPPI_FN void plane_floor(const double *MPPI_RESTRICT k, const double *MPPI_RESTRICT c, int nc,
                                const double *p, const double *v, const double *R, const double *w,
                                double *F, double *T)
{
    const double slip_reg_sq = k[MP_SLIP_REG_SQ];
    const double k_fl = k[MP_K_FLOOR];
    const double c_fl = k[MP_C_FLOOR];
    const double ww[3] = {(R[0] * w[0]) + (R[1] * w[1]) + (R[2] * w[2]),
                          (R[3] * w[0]) + (R[4] * w[1]) + (R[5] * w[2]),
                          (R[6] * w[0]) + (R[7] * w[1]) + (R[8] * w[2])};
    double tw[3] = {0.0, 0.0, 0.0};

    for (int n = 0; n < nc; n++) {
        const double *b = &c[5 * n];
        const double a[3] = {(R[0] * b[0]) + (R[1] * b[1]) + (R[2] * b[2]),
                             (R[3] * b[0]) + (R[4] * b[1]) + (R[5] * b[2]),
                             (R[6] * b[0]) + (R[7] * b[1]) + (R[8] * b[2])};
        const double pen = fmax(0.0, b[3] - p[1] - a[1]);
        const double vp[3] = {v[0] + (ww[1] * a[2]) - (ww[2] * a[1]), v[1] + (ww[2] * a[0]) - (ww[0] * a[2]),
                              v[2] + (ww[0] * a[1]) - (ww[1] * a[0])};
        const double nf = POS(pen) * fmax(0.0, (k_fl * pen) - (c_fl * vp[1]));
        const double sl = sqrt((vp[0] * vp[0]) + (vp[2] * vp[2]) + slip_reg_sq);
        const double f[3] = {-b[4] * nf * vp[0] / sl, nf, -b[4] * nf * vp[2] / sl};

        for (int i = 0; i < 3; i++) { F[i] += f[i]; }
        tw[0] += (a[1] * f[2]) - (a[2] * f[1]);
        tw[1] += (a[2] * f[0]) - (a[0] * f[2]);
        tw[2] += (a[0] * f[1]) - (a[1] * f[0]);
    }
    for (int i = 0; i < 3; i++) { T[i] += (R[i] * tw[0]) + (R[3 + i] * tw[1]) + (R[6 + i] * tw[2]); }
}

/* One step's cost against reference `rf`, updating `last`. */
static MPPI_FN double plane_step_cost(const double *p, const double *v, const double *R, const double *w,
                                      const double *ut, double *last, const double *rf, const double *k,
                                      const double *c, int nc, int ns, const double *r, int nr,
                                      const double *weight)
{
    double cost = (weight[MW_X] * SQ(p[0] - rf[MR_PLACE])) + (weight[MW_Z] * SQ(p[2] - rf[MR_PLACE + 2]))
                  + (weight[MW_Y] * rf[MR_W_HEIGHT] * SQ(p[1] - rf[MR_PLACE + 1]));
    double low = MPPI_LOW_INIT;

    cost += weight[MW_SPEED] * (SQ(v[0] - rf[MR_SPEED]) + SQ(v[1] - rf[MR_SPEED + 1]) + SQ(v[2] - rf[MR_SPEED + 2]));
    cost += weight[MW_BELLY] * rf[MR_W_BELLY]
            * (1.0 - ((R[2] * rf[MR_BELLY]) + (R[5] * rf[MR_BELLY + 1]) + (R[8] * rf[MR_BELLY + 2])));
    cost += weight[MW_NOSE] * rf[MR_W_NOSE]
            * (1.0 - ((R[1] * rf[MR_NOSE]) + (R[4] * rf[MR_NOSE + 1]) + (R[7] * rf[MR_NOSE + 2])));
    cost += weight[MW_SPIN] * ((w[0] * w[0]) + (w[1] * w[1]) + (w[2] * w[2]));
    for (int j = 1; j < 4; j++) { cost += weight[MW_RESERVE] * SQ(fmax(0.0, fabs(ut[j]) - k[MP_RESERVE_LIM])); }
    for (int n = 0; n < nc; n++) {
        const double *b = &c[5 * n];
        cost += weight[MW_TOUCH]
                * SQ(fmax(0.0, -k[MP_TOUCH] - (p[1] + (R[3] * b[0]) + (R[4] * b[1]) + (R[5] * b[2]) - b[3])));
    }
    for (int n = 0; n < ns; n++) {
        const double *b = &c[5 * n];
        low = fmin(low, p[1] + (R[3] * b[0]) + (R[4] * b[1]) + (R[5] * b[2]) - b[3]);
    }
    cost += weight[MW_SKIM] * rf[MR_W_SKIM] * SQ(low - rf[MR_SKIM]);
    for (int n = 0; n < nr; n++) {
        const double *b = &r[3 * n];
        cost += weight[MW_CRASH] * SQ(fmax(0.0, k[MP_SKIM] - (p[1] + (R[3] * b[0]) + (R[4] * b[1]) + (R[5] * b[2]))));
    }
    for (int j = 0; j < 4; j++) {
        cost += weight[MW_EASE] * SQ(ut[j] - last[j]);
        last[j] = ut[j];
    }
    cost += weight[MW_THRUST] * ut[0] * ut[0];
    return cost;
}

MPPI_FN double mppi_plane_rollout(const double *MPPI_RESTRICT x0, const double *MPPI_RESTRICT u,
                                  const double *MPPI_RESTRICT ref, const double *MPPI_RESTRICT k,
                                  const double *MPPI_RESTRICT c, int nc, int ns,
                                  const double *MPPI_RESTRICT r, int nr,
                                  const double *MPPI_RESTRICT weight, const double *MPPI_RESTRICT u0,
                                  int h, double dt, double w_p,
                                  const double *MPPI_RESTRICT wind)
{
    double p[3];
    double v[3];
    double R[9];
    double w[3];
    double last[4];
    double cost = 0.0;
    for (int i = 0; i < 3; i++) {
        p[i] = x0[i];
        v[i] = x0[3 + i];
        w[i] = x0[15 + i];
    }
    for (int i = 0; i < 9; i++) { R[i] = x0[6 + i]; }
    for (int i = 0; i < 4; i++) { last[i] = u0[i]; }
    const double mass = k[MP_MASS];
    const double wp2 = w_p * w_p;
    const double I[3] = {k[MP_IX], k[MP_IY], k[MP_IZ]};
    const mppi_air_t ka = {wind[0], wind[1], wind[2], mass * k[MP_GRAVITY], wp2,
                           k[MP_J0] * fmax(1.0, k[MP_PITCH] * fabs(w_p) / TAU_D),
                           fmax(w_p * k[MP_PROP_R], k[MP_WAKE_FLOOR]), k[MP_INFLOW_GAIN] * k[MP_CL_ALPHA_A],
                           k[MP_K_THRUST] * wp2, -k[MP_RHO] * k[MP_SIDE],
                           k[MP_CLE_GAIN] * k[MP_CL_ALPHA_A] * k[MP_SHARE], SQ(0.25 * k[MP_SPAN])};
    for (int t = 0; t < h; t++) {
        const double *ut = &u[4 * t];
        const double *rf = &ref[MR_REF * t];
        double F[3];
        double T[3];
        plane_air(&ka, k, v, R, w, ut, F, T);
        plane_floor(k, c, nc, p, v, R, w, F, T);
        const double Iw[3] = {I[0] * w[0], I[1] * w[1], I[2] * w[2]};
        const double cr[3] = {(w[1] * Iw[2]) - (w[2] * Iw[1]), (w[2] * Iw[0]) - (w[0] * Iw[2]),
                              (w[0] * Iw[1]) - (w[1] * Iw[0])};
        for (int i = 0; i < 3; i++) {
            v[i] += dt * F[i] / mass;
            w[i] += dt * (T[i] - cr[i]) / I[i];
            p[i] += dt * v[i];
        }
        turned(R, w, dt);
        cost += plane_step_cost(p, v, R, w, ut, last, rf, k, c, nc, ns, r, nr, weight);
    }
    return fmin(cost, MPPI_COST_CAP);
}

#ifndef __CUDACC_RTC__
void mppi_plane_costs(const double *MPPI_RESTRICT x0, const double *MPPI_RESTRICT u,
                      const double *MPPI_RESTRICT ref, const double *MPPI_RESTRICT k,
                      const double *MPPI_RESTRICT c, int nc, int ns,
                      const double *MPPI_RESTRICT r, int nr, const double *MPPI_RESTRICT weight,
                      const double *MPPI_RESTRICT u0, int n, int h, double dt, double w_p,
                      const double *MPPI_RESTRICT wind, double *MPPI_RESTRICT cost)
{
    /* the skimmed points are the first `ns` of the `nc` contacts: more of them would read past `c`, the batch
       refused as mppi_pool.c's dispatch_job refuses it, its costs as they were - told by the sign bit of
       nc - ns (both counts under 2^31), a step the data takes as arithmetic */
    const unsigned room = (unsigned)nc - (unsigned)ns;
    const unsigned open_u = 1U - (room >> 31U);
    const int      open = (int)open_u;
    for (int i = 0; i < (n * open); i++) {
        cost[i] = mppi_plane_rollout(x0, &u[(size_t)i * (size_t)h * 4U], ref, k, c, nc, ns, r, nr, weight, u0, h,
                                     dt, w_p, wind);
    }
}
#endif
