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

/* A step's air on the plane at velocity `v`, attitude `R` and spin `w` under its controls `ut`: the force `F` and
   the moment `T` its propeller, its wing and side, its airframe and its surfaces in the slipstream give it, its
   weight in `F` - the floor's not yet. */
static MPPI_FN void plane_air(const mppi_air_t *ka, const double *MPPI_RESTRICT k, const double *MPPI_RESTRICT v,
                              const double *MPPI_RESTRICT R, const double *MPPI_RESTRICT w,
                              const double *MPPI_RESTRICT ut, double *MPPI_RESTRICT F, double *MPPI_RESTRICT T)
{
    const double wx = ka->wx;
    const double wy = ka->wy;
    const double wz = ka->wz;
    const double mg = ka->mg;
    const double wp2 = ka->wp2;
    const double j_den = ka->j_den;
    const double wake_den = ka->wake_den;
    const double c_inf = ka->c_inf;
    const double k_thr_wp2 = ka->k_thr_wp2;
    const double span2 = ka->span2;
    const double neg_rho_side = ka->neg_rho_side;
    const double k_cle = ka->k_cle;
    const double inf_fl = k[MP_INFLOW_FLOOR];
    const double stall = k[MP_STALL];
    const double blend = k[MP_BLEND];
    const double cl_a = k[MP_CL_ALPHA];
    const double cd_l = k[MP_CD_LIFT];
    const double rho = k[MP_RHO];
    const double area = k[MP_AREA];
    const double cda = k[MP_CDA];
    const double area_a = k[MP_AREA_A];
    const double cd0 = k[MP_CD0];
    const double cdi = k[MP_CDI];
    const double wq = k[MP_WQ];
    const double a_disc = k[MP_A_DISC];
    const double arm = k[MP_ARM];
    const double p_base = k[MP_PROP_BASE];
    const double p_load = k[MP_PROP_LOAD];
    const double p_surf = k[MP_PROP_SURF];
    const double k_drag = k[MP_K_DRAG];
    const double k_pitch = k[MP_K_PITCH];
    const double k_roll = k[MP_K_ROLL];
    const double stab = k[MP_STAB];
    const double fin = k[MP_FIN];
    const double k_yaw = k[MP_K_YAW];
    const double el = ut[1];
    const double ai = ut[2];
    const double ru = ut[3];
    const double ax = v[0] - wx;
    const double ay = v[1] - wy;
    const double az = v[2] - wz;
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
    /* the propeller, its pitch fixed, through its inflow (aerobat._aero_inflow) */
    const double jj = fmax(0.0, 1.0 - (along / j_den));
    const double share = jj * (1.0 + (c_inf * fmin(inf_fl, vh / wake_den)));
    const double lift = k_thr_wp2 * share;
    /* the wing nose first, to and past its stall (wingborne.Wing.lift) */
    const double uy = fmax(0.0, along);
    const double uz = (ax * bx) + (ay * by) + (az * bz);
    const double v2 = (uy * uy) + (uz * uz);
    const double on = POS(uy) * POS(v2 - MPPI_V2_EPS);
    const double alpha = atan2(uz, (on * uy) + (1.0 - on));
    const double flat = fmin(1.0, fmax(0.0, (fabs(alpha) - stall) / blend));
    const double sa = sin(alpha);
    const double ca = cos(alpha);
    const double cln = cl_a * alpha;
    const double cl = ((1.0 - flat) * cln) + (flat * 2.0 * sa * ca);
    const double cd = ((1.0 - flat) * cd_l * cln * cln) + (flat * 2.0 * sa * sa);
    const double q = on * 0.5 * rho * area * v2;
    const double sp = sqrt(fmax(v2, MPPI_SP_EPS));
    const double dx = ((uy * nx) + (uz * bx)) / sp;
    const double dy = ((uy * ny) + (uz * by)) / sp;
    const double dz = ((uy * nz) + (uz * bz)) / sp;
    const double lx = ((uz * nx) - (uy * bx)) / sp;
    const double ly = ((uz * ny) - (uy * by)) / sp;
    const double lz = ((uz * nz) - (uy * bz)) / sp;
    /* the side, a plate across the span, against the slip */
    const double slip = neg_rho_side * air * uxb;
    /* the airframe's drag (aerobat._aero_cda) */
    const double cle = k_cle * hypot(el, ai);
    const double dn = 0.5 * rho * (cda + (area_a * (cd0 + (cdi * cle * cle)))) * air;
    F[0] = (lift * nx) + (q * cl * lx) - (q * cd * dx) + (slip * sx) - (dn * ax);
    F[1] = (lift * ny) + (q * cl * ly) - (q * cd * dy) + (slip * sy) - (dn * ay) - mg;
    F[2] = (lift * nz) + (q * cl * lz) - (q * cd * dz) + (slip * sz) - (dn * az);
    /* the surfaces in the slipstream (aerobat.slipstream), the prop's torque, the wing's own
       moments (Wing.moments) */
    const double qw = wq * along;
    const double qd = wq * fabs(along);
    const double qs = (0.5 * rho * uy * uy) + (fmax(0.0, lift) / a_disc);
    const double prop = (p_base + (p_load * share) + (p_surf * ((el * el) + (ai * ai)))) * k_drag * wp2;
    T[0] = (k_pitch * qs * el) + (arm * stab * ((qw * uz) - (qd * arm * w[0])));
    T[1] = (k_roll * qs * ai) - prop - (qd * area * span2 * w[1]);
    T[2] = (k_yaw * qs * ru) - (arm * fin * ((qw * uxb) + (qd * arm * w[2])));
}

/* The attitude `R` turned by the spin `w` over `dt`, by the exponential map: `R` times Rodrigues' increment. */
static MPPI_FN void turned(double *R, const double *w, double dt)
{
    const double tt = sqrt((w[0] * w[0]) + (w[1] * w[1]) + (w[2] * w[2])) * dt;
    const double s1 = sin(tt);
    const double c1 = 1.0 - cos(tt);
    double e[3];
    double kx[9];
    double inc[9];
    double Rn[9];
    for (int i = 0; i < 3; i++) { e[i] = w[i] * dt / fmax(tt, MPPI_SP_EPS); }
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
    const double slip_reg_sq = k[MP_SLIP_REG_SQ];
    const double reserve_lim = k[MP_RESERVE_LIM];
    const double k_fl = k[MP_K_FLOOR];
    const double c_fl = k[MP_C_FLOOR];
    const double touch = k[MP_TOUCH];
    const double skim = k[MP_SKIM];
    const double wx_w = weight[MW_X];
    const double wy_w = weight[MW_Y];
    const double wz_w = weight[MW_Z];
    const double wsp_w = weight[MW_SPEED];
    const double wb_w = weight[MW_BELLY];
    const double wn_w = weight[MW_NOSE];
    const double wspin_w = weight[MW_SPIN];
    const double wres_w = weight[MW_RESERVE];
    const double wtouch_w = weight[MW_TOUCH];
    const double wskim_w = weight[MW_SKIM];
    const double wcrash_w = weight[MW_CRASH];
    const double wease_w = weight[MW_EASE];
    const double wthr_w = weight[MW_THRUST];
    for (int t = 0; t < h; t++) {
        const double *ut = &u[4 * t];
        const double *rf = &ref[MR_REF * t];
        double F[3];
        double T[3];
        plane_air(&ka, k, v, R, w, ut, F, T);
        /* the floor under the plane's contact points: a spring and a damper up, friction
           against the slip */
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
        /* semi-implicit Euler, the attitude by the exponential map */
        const double Iw[3] = {I[0] * w[0], I[1] * w[1], I[2] * w[2]};
        const double cr[3] = {(w[1] * Iw[2]) - (w[2] * Iw[1]), (w[2] * Iw[0]) - (w[0] * Iw[2]),
                              (w[0] * Iw[1]) - (w[1] * Iw[0])};
        for (int i = 0; i < 3; i++) {
            v[i] += dt * F[i] / mass;
            w[i] += dt * (T[i] - cr[i]) / I[i];
            p[i] += dt * v[i];
        }
        turned(R, w, dt);
        /* the cost of this step */
        cost += (wx_w * SQ(p[0] - rf[MR_PLACE])) + (wz_w * SQ(p[2] - rf[MR_PLACE + 2]))
                + (wy_w * rf[MR_W_HEIGHT] * SQ(p[1] - rf[MR_PLACE + 1]));
        cost += wsp_w * (SQ(v[0] - rf[MR_SPEED]) + SQ(v[1] - rf[MR_SPEED + 1]) + SQ(v[2] - rf[MR_SPEED + 2]));
        cost += wb_w * rf[MR_W_BELLY]
                * (1.0 - ((R[2] * rf[MR_BELLY]) + (R[5] * rf[MR_BELLY + 1]) + (R[8] * rf[MR_BELLY + 2])));
        cost += wn_w * rf[MR_W_NOSE]
                * (1.0 - ((R[1] * rf[MR_NOSE]) + (R[4] * rf[MR_NOSE + 1]) + (R[7] * rf[MR_NOSE + 2])));
        cost += wspin_w * ((w[0] * w[0]) + (w[1] * w[1]) + (w[2] * w[2]));
        for (int j = 1; j < 4; j++) { cost += wres_w * SQ(fmax(0.0, fabs(ut[j]) - reserve_lim)); }
        for (int n = 0; n < nc; n++) {
            const double *b = &c[5 * n];
            cost += wtouch_w
                    * SQ(fmax(0.0, -touch - (p[1] + (R[3] * b[0]) + (R[4] * b[1]) + (R[5] * b[2]) - b[3])));
        }
        double low = MPPI_LOW_INIT;
        for (int n = 0; n < ns; n++) {
            const double *b = &c[5 * n];
            low = fmin(low, p[1] + (R[3] * b[0]) + (R[4] * b[1]) + (R[5] * b[2]) - b[3]);
        }
        cost += wskim_w * rf[MR_W_SKIM] * SQ(low - rf[MR_SKIM]);
        for (int n = 0; n < nr; n++) {
            const double *b = &r[3 * n];
            cost += wcrash_w * SQ(fmax(0.0, skim - (p[1] + (R[3] * b[0]) + (R[4] * b[1]) + (R[5] * b[2]))));
        }
        for (int j = 0; j < 4; j++) {
            cost += wease_w * SQ(ut[j] - last[j]);
            last[j] = ut[j];
        }
        cost += wthr_w * ut[0] * ut[0];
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
