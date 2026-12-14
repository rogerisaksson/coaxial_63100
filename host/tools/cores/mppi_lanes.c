/** mppi_lanes.c - eight plane rollouts stepped in lockstep SIMD lanes (AVX, AVX2, AVX-512, SVE2, SME2) */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("no-trapping-math", "no-tree-loop-distribute-patterns", "vect-cost-model=dynamic")
#define MPPI_FLATTEN __attribute__((flatten))
#elif defined(__GNUC__)
#define MPPI_FLATTEN __attribute__((flatten))
#else
#define MPPI_FLATTEN
#endif
#if defined(__ARM_FEATURE_SME2)
#define MPPI_STREAMING __arm_locally_streaming
#else
#define MPPI_STREAMING
#endif

#include <math.h>
#include <stddef.h>

#include "board_units.h"
#include "mppi.h"
#include "mppi_host.h"
#include "wbc_libm_arc.h"

#define MPPI_LANES 8
#define SQ(a) ((a) * (a))

/* The lanes' state through a block's steps, a lane a rollout: its place, speed, spin and attitude, its controls held
   last and held now, the force and moment its air and the floor give it, the floor's twist, its spin in the world,
   its lowest skimmed point, its cost and its steps past the far angle. */
typedef struct
{
  _Alignas(64) double px[MPPI_LANES];
  _Alignas(64) double py[MPPI_LANES];
  _Alignas(64) double pz[MPPI_LANES];
  _Alignas(64) double vx[MPPI_LANES];
  _Alignas(64) double vy[MPPI_LANES];
  _Alignas(64) double vz[MPPI_LANES];
  _Alignas(64) double wx_s[MPPI_LANES];
  _Alignas(64) double wy_s[MPPI_LANES];
  _Alignas(64) double wz_s[MPPI_LANES];
  _Alignas(64) double R[9][MPPI_LANES];
  _Alignas(64) double last[4][MPPI_LANES];
  _Alignas(64) double ut0[MPPI_LANES];
  _Alignas(64) double ut1[MPPI_LANES];
  _Alignas(64) double ut2[MPPI_LANES];
  _Alignas(64) double ut3[MPPI_LANES];
  _Alignas(64) double Fx[MPPI_LANES];
  _Alignas(64) double Fy[MPPI_LANES];
  _Alignas(64) double Fz[MPPI_LANES];
  _Alignas(64) double Tx[MPPI_LANES];
  _Alignas(64) double Ty[MPPI_LANES];
  _Alignas(64) double Tz[MPPI_LANES];
  _Alignas(64) double wwx[MPPI_LANES];
  _Alignas(64) double wwy[MPPI_LANES];
  _Alignas(64) double wwz[MPPI_LANES];
  _Alignas(64) double twx[MPPI_LANES];
  _Alignas(64) double twy[MPPI_LANES];
  _Alignas(64) double twz[MPPI_LANES];
  _Alignas(64) double low[MPPI_LANES];
  _Alignas(64) double acc[MPPI_LANES];
  _Alignas(64) double far_acc[MPPI_LANES];
} lanes_t;

/* The plane's constants a block's steps read - its own, those its propeller's speed and the wind make, its cost's
   weights -, made once a block. */
typedef struct
{
  double mass;
  double ix;
  double iy;
  double iz;
  double wp2;
  double wind_x;
  double wind_y;
  double wind_z;
  double mg;
  double j_den;
  double wake_den;
  double c_inf;
  double inf_fl;
  double k_thr_wp2;
  double stall;
  double blend;
  double cl_a;
  double cd_l;
  double rho;
  double area;
  double neg_rho_side;
  double k_cle;
  double slip_reg_sq;
  double reserve_lim;
  double cda;
  double area_a;
  double cd0;
  double cdi;
  double wq;
  double a_disc;
  double arm;
  double span2;
  double p_base;
  double p_load;
  double p_surf;
  double k_drag;
  double k_pitch;
  double k_roll;
  double stab;
  double fin;
  double k_yaw;
  double k_fl;
  double c_fl;
  double touch;
  double skim;
  double wx_w;
  double wy_w;
  double wz_w;
  double wsp_w;
  double wb_w;
  double wn_w;
  double wspin_w;
  double wres_w;
  double wtouch_w;
  double wskim_w;
  double wcrash_w;
  double wease_w;
  double wthr_w;
} plane_t;

/* C11 fmax(c, x) and fmin(x, c) for finite c as single SIMD compares (ucrt's fmin/fmax are calls). */
static inline double mmax_c(double c, double x)
{
  return (x > c) ? x : c;
}

static inline double mmin_c(double x, double c)
{
  return (x < c) ? x : c;
}

static inline double mpos(double x)
{
  return mmin_c(mmax_c(0.0, x * MPPI_POS_SLOPE), 1.0);
}

/* The plane's own constants `k` and those its propeller's speed `w_p` and the wind make, into `pk`. */
static inline void plane_laid(plane_t *pk, const double *restrict k, double w_p, const double *restrict wind)
{
  pk->mass = k[MP_MASS];
  pk->wp2 = w_p * w_p;
  pk->ix = k[MP_IX];
  pk->iy = k[MP_IY];
  pk->iz = k[MP_IZ];
  pk->wind_x = wind[0];
  pk->wind_y = wind[1];
  pk->wind_z = wind[2];
  pk->mg = pk->mass * k[MP_GRAVITY];
  pk->j_den = k[MP_J0] * mmax_c(1.0, k[MP_PITCH] * fabs(w_p) / TAU_D);
  pk->wake_den = mmax_c(k[MP_WAKE_FLOOR], w_p * k[MP_PROP_R]);
  pk->c_inf = k[MP_INFLOW_GAIN] * k[MP_CL_ALPHA_A];
  pk->inf_fl = k[MP_INFLOW_FLOOR];
  pk->k_thr_wp2 = k[MP_K_THRUST] * pk->wp2;
  pk->stall = k[MP_STALL];
  pk->blend = k[MP_BLEND];
  pk->cl_a = k[MP_CL_ALPHA];
  pk->cd_l = k[MP_CD_LIFT];
  pk->rho = k[MP_RHO];
  pk->area = k[MP_AREA];
  pk->neg_rho_side = -pk->rho * k[MP_SIDE];
  pk->k_cle = k[MP_CLE_GAIN] * k[MP_CL_ALPHA_A] * k[MP_SHARE];
  pk->slip_reg_sq = k[MP_SLIP_REG_SQ];
  pk->reserve_lim = k[MP_RESERVE_LIM];
  pk->cda = k[MP_CDA];
  pk->area_a = k[MP_AREA_A];
  pk->cd0 = k[MP_CD0];
  pk->cdi = k[MP_CDI];
  pk->wq = k[MP_WQ];
  pk->a_disc = k[MP_A_DISC];
  pk->arm = k[MP_ARM];
  pk->span2 = SQ(0.25 * k[MP_SPAN]);
  pk->p_base = k[MP_PROP_BASE];
  pk->p_load = k[MP_PROP_LOAD];
  pk->p_surf = k[MP_PROP_SURF];
  pk->k_drag = k[MP_K_DRAG];
  pk->k_pitch = k[MP_K_PITCH];
  pk->k_roll = k[MP_K_ROLL];
  pk->stab = k[MP_STAB];
  pk->fin = k[MP_FIN];
  pk->k_yaw = k[MP_K_YAW];
  pk->k_fl = k[MP_K_FLOOR];
  pk->c_fl = k[MP_C_FLOOR];
  pk->touch = k[MP_TOUCH];
  pk->skim = k[MP_SKIM];
}

/* The cost's weights `weight` into `pk`. */
static inline void weights_laid(plane_t *pk, const double *restrict weight)
{
  pk->wx_w = weight[MW_X];
  pk->wy_w = weight[MW_Y];
  pk->wz_w = weight[MW_Z];
  pk->wsp_w = weight[MW_SPEED];
  pk->wb_w = weight[MW_BELLY];
  pk->wn_w = weight[MW_NOSE];
  pk->wspin_w = weight[MW_SPIN];
  pk->wres_w = weight[MW_RESERVE];
  pk->wtouch_w = weight[MW_TOUCH];
  pk->wskim_w = weight[MW_SKIM];
  pk->wcrash_w = weight[MW_CRASH];
  pk->wease_w = weight[MW_EASE];
  pk->wthr_w = weight[MW_THRUST];
}

/* Every lane at the state `x0`, the controls `u0` held last, no cost yet. */
static inline void lanes_laid(lanes_t *s, const double *restrict x0, const double *restrict u0)
{
  for (int l = 0; l < MPPI_LANES; l++)
  {
    s->px[l] = x0[0];
    s->py[l] = x0[1];
    s->pz[l] = x0[2];
    s->vx[l] = x0[3];
    s->vy[l] = x0[4];
    s->vz[l] = x0[5];
    s->wx_s[l] = x0[15];
    s->wy_s[l] = x0[16];
    s->wz_s[l] = x0[17];
    s->last[0][l] = u0[0];
    s->last[1][l] = u0[1];
    s->last[2][l] = u0[2];
    s->last[3][l] = u0[3];
    s->acc[l] = 0.0;
    s->far_acc[l] = 0.0;
  }
  for (int m = 0; m < 9; m++)
  {
    const double rm = x0[6 + m];

    for (int l = 0; l < MPPI_LANES; l++)
    {
      s->R[m][l] = rm;
    }
  }
}

/* Each lane's propeller, wing, side and drag forces this step into `s->Fx..Fz`, storing `along`, `uz`, `uxb` and
   `share` for `lanes_moments`. */
static inline void lanes_forces(lanes_t *s, const plane_t *pk, double out_along[MPPI_LANES],
                                double out_uz[MPPI_LANES], double out_uxb[MPPI_LANES], double out_share[MPPI_LANES])
{
  for (int l = 0; l < MPPI_LANES; l++)
  {
    const double el = s->ut1[l];
    const double ai = s->ut2[l];
    const double ax = s->vx[l] - pk->wind_x;
    const double ay = s->vy[l] - pk->wind_y;
    const double az = s->vz[l] - pk->wind_z;
    const double sx = s->R[0][l];
    const double sy = s->R[3][l];
    const double sz = s->R[6][l];
    const double nx = s->R[1][l];
    const double ny = s->R[4][l];
    const double nz = s->R[7][l];
    const double bx = s->R[2][l];
    const double by = s->R[5][l];
    const double bz = s->R[8][l];
    const double along = (ax * nx) + (ay * ny) + (az * nz);
    const double vh = wbc_hypot(ax, az);
    const double air = sqrt((ax * ax) + (ay * ay) + (az * az));
    const double uxb = (ax * sx) + (ay * sy) + (az * sz);
    const double jj = mmax_c(0.0, 1.0 - (along / pk->j_den));
    const double share = jj * (1.0 + (pk->c_inf * mmin_c(vh / pk->wake_den, pk->inf_fl)));
    const double lift = pk->k_thr_wp2 * share;
    const double uy = mmax_c(0.0, along);
    const double uz = (ax * bx) + (ay * by) + (az * bz);
    const double v2 = (uy * uy) + (uz * uz);
    const double on = mpos(uy) * mpos(v2 - MPPI_V2_EPS);
    const double alpha = wbc_arctan2(uz, (on * uy) + (1.0 - on));
    const double flat = mmin_c(mmax_c(0.0, (fabs(alpha) - pk->stall) / pk->blend), 1.0);
    double       alo;
    double       aq;
    const double ah = lm_reduce(alpha, &alo, &aq);
    const double sa = lm_sin_at(ah, alo, aq, alpha);
    const double ca = lm_cos_at(ah, alo, aq);
    const double cln = pk->cl_a * alpha;
    const double cl = ((1.0 - flat) * cln) + (flat * 2.0 * sa * ca);
    const double cd = ((1.0 - flat) * pk->cd_l * cln * cln) + (flat * 2.0 * sa * sa);
    const double q_dyn = on * 0.5 * pk->rho * pk->area * v2;
    const double sp = sqrt(mmax_c(MPPI_SP_EPS, v2));
    const double dx = ((uy * nx) + (uz * bx)) / sp;
    const double dy = ((uy * ny) + (uz * by)) / sp;
    const double dz = ((uy * nz) + (uz * bz)) / sp;
    const double lx = ((uz * nx) - (uy * bx)) / sp;
    const double ly = ((uz * ny) - (uy * by)) / sp;
    const double lz = ((uz * nz) - (uy * bz)) / sp;
    const double slip = pk->neg_rho_side * air * uxb;
    const double cle = pk->k_cle * wbc_hypot(el, ai);
    const double dn = 0.5 * pk->rho * (pk->cda + (pk->area_a * (pk->cd0 + (pk->cdi * cle * cle)))) * air;

    s->Fx[l] = (lift * nx) + (q_dyn * cl * lx) - (q_dyn * cd * dx) + (slip * sx) - (dn * ax);
    s->Fy[l] = (lift * ny) + (q_dyn * cl * ly) - (q_dyn * cd * dy) + (slip * sy) - (dn * ay) - pk->mg;
    s->Fz[l] = (lift * nz) + (q_dyn * cl * lz) - (q_dyn * cd * dz) + (slip * sz) - (dn * az);
    out_along[l] = along;
    out_uz[l] = uz;
    out_uxb[l] = uxb;
    out_share[l] = share;
  }
}

/* Each lane's moments, world spin and zeroed floor twist from `lanes_forces`'s intermediates. */
static inline void lanes_moments(lanes_t *s, const plane_t *pk, const double along_v[MPPI_LANES],
                                 const double uz_v[MPPI_LANES], const double uxb_v[MPPI_LANES],
                                 const double share_v[MPPI_LANES])
{
  for (int l = 0; l < MPPI_LANES; l++)
  {
    const double el = s->ut1[l];
    const double ai = s->ut2[l];
    const double ru = s->ut3[l];
    const double along = along_v[l];
    const double uy = mmax_c(0.0, along);
    const double share = share_v[l];
    const double lift = pk->k_thr_wp2 * share;
    const double qw = pk->wq * along;
    const double qd = pk->wq * fabs(along);
    const double qs = (0.5 * pk->rho * uy * uy) + (mmax_c(0.0, lift) / pk->a_disc);
    const double prop = (pk->p_base + (pk->p_load * share) + (pk->p_surf * ((el * el) + (ai * ai)))) * pk->k_drag
                        * pk->wp2;
    const double w0 = s->wx_s[l];
    const double w1 = s->wy_s[l];
    const double w2 = s->wz_s[l];

    s->Tx[l] = (pk->k_pitch * qs * el) + (pk->arm * pk->stab * ((qw * uz_v[l]) - (qd * pk->arm * w0)));
    s->Ty[l] = (pk->k_roll * qs * ai) - prop - (qd * pk->area * pk->span2 * w1);
    s->Tz[l] = (pk->k_yaw * qs * ru) - (pk->arm * pk->fin * ((qw * uxb_v[l]) + (qd * pk->arm * w2)));
    s->wwx[l] = (s->R[0][l] * w0) + (s->R[1][l] * w1) + (s->R[2][l] * w2);
    s->wwy[l] = (s->R[3][l] * w0) + (s->R[4][l] * w1) + (s->R[5][l] * w2);
    s->wwz[l] = (s->R[6][l] * w0) + (s->R[7][l] * w1) + (s->R[8][l] * w2);
    s->twx[l] = 0.0;
    s->twy[l] = 0.0;
    s->twz[l] = 0.0;
  }
}

/* Each lane's air this step: force, moment, world spin and zeroed floor twist. */
static inline void lanes_forced(lanes_t *s, const plane_t *pk)
{
  _Alignas(64) double along[MPPI_LANES];
  _Alignas(64) double uz[MPPI_LANES];
  _Alignas(64) double uxb[MPPI_LANES];
  _Alignas(64) double share[MPPI_LANES];

  lanes_forces(s, pk, along, uz, uxb, share);
  lanes_moments(s, pk, along, uz, uxb, share);
}

/* The floor under each lane's `nc` contact points `c` (five numbers a point): a spring and a damper up, friction
   against the slip, into its force and the floor's twist on it. */
static inline void lanes_touched(lanes_t *s, const plane_t *pk, const double *restrict c, int nc)
{
  for (int ci = 0; ci < nc; ci++)
  {
    const double *b = &c[5 * ci];
    const double  b0 = b[0];
    const double  b1 = b[1];
    const double  b2 = b[2];
    const double  b3 = b[3];
    const double  b4 = b[4];

    for (int l = 0; l < MPPI_LANES; l++)
    {
      const double a0 = (s->R[0][l] * b0) + (s->R[1][l] * b1) + (s->R[2][l] * b2);
      const double a1 = (s->R[3][l] * b0) + (s->R[4][l] * b1) + (s->R[5][l] * b2);
      const double a2 = (s->R[6][l] * b0) + (s->R[7][l] * b1) + (s->R[8][l] * b2);
      const double pen = mmax_c(0.0, b3 - s->py[l] - a1);
      const double vp0 = s->vx[l] + (s->wwy[l] * a2) - (s->wwz[l] * a1);
      const double vp1 = s->vy[l] + (s->wwz[l] * a0) - (s->wwx[l] * a2);
      const double vp2 = s->vz[l] + (s->wwx[l] * a1) - (s->wwy[l] * a0);
      const double nf = mpos(pen) * mmax_c(0.0, (pk->k_fl * pen) - (pk->c_fl * vp1));
      const double sl = sqrt((vp0 * vp0) + (vp2 * vp2) + pk->slip_reg_sq);
      const double f0 = -b4 * nf * vp0 / sl;
      const double f1 = nf;
      const double f2 = -b4 * nf * vp2 / sl;

      s->Fx[l] += f0;
      s->Fy[l] += f1;
      s->Fz[l] += f2;
      s->twx[l] += (a1 * f2) - (a2 * f1);
      s->twy[l] += (a2 * f0) - (a0 * f2);
      s->twz[l] += (a0 * f1) - (a1 * f0);
    }
  }
}

/* Each lane's velocity, spin and place advanced `dt` by semi-implicit Euler. */
static inline void lanes_vel_spin(lanes_t *s, const plane_t *pk, double dt)
{
  for (int l = 0; l < MPPI_LANES; l++)
  {
    const double t0 = s->Tx[l] + ((s->R[0][l] * s->twx[l]) + (s->R[3][l] * s->twy[l]) + (s->R[6][l] * s->twz[l]));
    const double t1 = s->Ty[l] + ((s->R[1][l] * s->twx[l]) + (s->R[4][l] * s->twy[l]) + (s->R[7][l] * s->twz[l]));
    const double t2 = s->Tz[l] + ((s->R[2][l] * s->twx[l]) + (s->R[5][l] * s->twy[l]) + (s->R[8][l] * s->twz[l]));
    const double w0_was = s->wx_s[l];
    const double w1_was = s->wy_s[l];
    const double w2_was = s->wz_s[l];
    const double iw0 = pk->ix * w0_was;
    const double iw1 = pk->iy * w1_was;
    const double iw2 = pk->iz * w2_was;
    const double cr0 = (w1_was * iw2) - (w2_was * iw1);
    const double cr1 = (w2_was * iw0) - (w0_was * iw2);
    const double cr2 = (w0_was * iw1) - (w1_was * iw0);
    const double v0 = s->vx[l] + (dt * s->Fx[l] / pk->mass);
    const double v1 = s->vy[l] + (dt * s->Fy[l] / pk->mass);
    const double v2 = s->vz[l] + (dt * s->Fz[l] / pk->mass);
    const double w0 = w0_was + (dt * (t0 - cr0) / pk->ix);
    const double w1 = w1_was + (dt * (t1 - cr1) / pk->iy);
    const double w2 = w2_was + (dt * (t2 - cr2) / pk->iz);

    s->vx[l] = v0;
    s->vy[l] = v1;
    s->vz[l] = v2;
    s->wx_s[l] = w0;
    s->wy_s[l] = w1;
    s->wz_s[l] = w2;
    s->px[l] += dt * v0;
    s->py[l] += dt * v1;
    s->pz[l] += dt * v2;
  }
}

/* Each lane's attitude updated by the exponential map and steps past the far angle counted. */
static inline void lanes_attitude(lanes_t *s, double dt)
{
  for (int l = 0; l < MPPI_LANES; l++)
  {
    const double r0 = s->R[0][l];
    const double r1 = s->R[1][l];
    const double r2 = s->R[2][l];
    const double r3 = s->R[3][l];
    const double r4 = s->R[4][l];
    const double r5 = s->R[5][l];
    const double r6 = s->R[6][l];
    const double r7 = s->R[7][l];
    const double r8 = s->R[8][l];
    const double w0 = s->wx_s[l];
    const double w1 = s->wy_s[l];
    const double w2 = s->wz_s[l];
    const double tt = sqrt((w0 * w0) + (w1 * w1) + (w2 * w2)) * dt;
    const double tt_ok = lm_sel(tt < LM_FAR, tt, 0.0);
    double       tlo;
    double       tq;
    const double th = lm_reduce(tt_ok, &tlo, &tq);
    const double s1 = lm_sin_at(th, tlo, tq, tt_ok);
    const double c1 = 1.0 - lm_cos_at(th, tlo, tq);
    const double inv_tt = dt / mmax_c(MPPI_SP_EPS, tt);
    const double e0 = w0 * inv_tt;
    const double e1 = w1 * inv_tt;
    const double e2 = w2 * inv_tt;
    const double inc0 = 1.0 + (c1 * ((-e2 * e2) - (e1 * e1)));
    const double inc1 = (-s1 * e2) + (c1 * (e0 * e1));
    const double inc2 = (s1 * e1) + (c1 * (e0 * e2));
    const double inc3 = (s1 * e2) + (c1 * (e1 * e0));
    const double inc4 = 1.0 + (c1 * ((-e2 * e2) - (e0 * e0)));
    const double inc5 = (-s1 * e0) + (c1 * (e1 * e2));
    const double inc6 = (-s1 * e1) + (c1 * (e2 * e0));
    const double inc7 = (s1 * e0) + (c1 * (e2 * e1));
    const double inc8 = 1.0 + (c1 * ((-e1 * e1) - (e0 * e0)));

    s->R[0][l] = (r0 * inc0) + (r1 * inc3) + (r2 * inc6);
    s->R[1][l] = (r0 * inc1) + (r1 * inc4) + (r2 * inc7);
    s->R[2][l] = (r0 * inc2) + (r1 * inc5) + (r2 * inc8);
    s->R[3][l] = (r3 * inc0) + (r4 * inc3) + (r5 * inc6);
    s->R[4][l] = (r3 * inc1) + (r4 * inc4) + (r5 * inc7);
    s->R[5][l] = (r3 * inc2) + (r4 * inc5) + (r5 * inc8);
    s->R[6][l] = (r6 * inc0) + (r7 * inc3) + (r8 * inc6);
    s->R[7][l] = (r6 * inc1) + (r7 * inc4) + (r8 * inc7);
    s->R[8][l] = (r6 * inc2) + (r7 * inc5) + (r8 * inc8);
    s->far_acc[l] += lm_sel(!(tt < LM_FAR), 1.0, 0.0);
  }
}

/* Each lane's step cost against the reference `rf`, its controls held last, its lowest skimmed point reset. */
static inline void lanes_stepped(lanes_t *s, const plane_t *pk, const double *restrict rf, double dt)
{
  const double rp0 = rf[MR_PLACE];
  const double rp1 = rf[MR_PLACE + 1];
  const double rp2 = rf[MR_PLACE + 2];
  const double rwh = rf[MR_W_HEIGHT];
  const double rs0 = rf[MR_SPEED];
  const double rs1 = rf[MR_SPEED + 1];
  const double rs2 = rf[MR_SPEED + 2];
  const double rwb = rf[MR_W_BELLY];
  const double rb0 = rf[MR_BELLY];
  const double rb1 = rf[MR_BELLY + 1];
  const double rb2 = rf[MR_BELLY + 2];
  const double rwn = rf[MR_W_NOSE];
  const double rn0 = rf[MR_NOSE];
  const double rn1 = rf[MR_NOSE + 1];
  const double rn2 = rf[MR_NOSE + 2];

  lanes_vel_spin(s, pk, dt);
  lanes_attitude(s, dt);
  for (int l = 0; l < MPPI_LANES; l++)
  {
    const double u0_t = s->ut0[l];
    const double u1_t = s->ut1[l];
    const double u2_t = s->ut2[l];
    const double u3_t = s->ut3[l];
    double       step_c = s->acc[l];

    step_c += (pk->wx_w * SQ(s->px[l] - rp0)) + (pk->wz_w * SQ(s->pz[l] - rp2))
              + (pk->wy_w * rwh * SQ(s->py[l] - rp1));
    step_c += pk->wsp_w * (SQ(s->vx[l] - rs0) + SQ(s->vy[l] - rs1) + SQ(s->vz[l] - rs2));
    step_c += pk->wb_w * rwb * (1.0 - ((s->R[2][l] * rb0) + (s->R[5][l] * rb1) + (s->R[8][l] * rb2)));
    step_c += pk->wn_w * rwn * (1.0 - ((s->R[1][l] * rn0) + (s->R[4][l] * rn1) + (s->R[7][l] * rn2)));
    step_c += pk->wspin_w * ((s->wx_s[l] * s->wx_s[l]) + (s->wy_s[l] * s->wy_s[l]) + (s->wz_s[l] * s->wz_s[l]));
    step_c += pk->wres_w * (SQ(mmax_c(0.0, fabs(u1_t) - pk->reserve_lim))
                            + SQ(mmax_c(0.0, fabs(u2_t) - pk->reserve_lim))
                            + SQ(mmax_c(0.0, fabs(u3_t) - pk->reserve_lim)));
    step_c += pk->wease_w * (SQ(u0_t - s->last[0][l]) + SQ(u1_t - s->last[1][l])
                             + SQ(u2_t - s->last[2][l]) + SQ(u3_t - s->last[3][l]));
    step_c += pk->wthr_w * u0_t * u0_t;
    s->last[0][l] = u0_t;
    s->last[1][l] = u1_t;
    s->last[2][l] = u2_t;
    s->last[3][l] = u3_t;
    s->acc[l] = step_c;
    s->low[l] = MPPI_LOW_INIT;
  }
}

/* Each lane's step cost of the floor: its `nc` contact points `c` under the touch line, its lowest of the first `ns`
   off the skimmed height the reference `rf` asks, its `nr` crash points `r` under the skim line. */
static inline void lanes_costed(lanes_t *s, const plane_t *pk, const double *restrict rf, const double *restrict c,
                                int nc, int ns, const double *restrict r, int nr)
{
  for (int ci = 0; ci < nc; ci++)
  {
    const double *b = &c[5 * ci];
    const double  b0 = b[0];
    const double  b1 = b[1];
    const double  b2 = b[2];
    const double  b3 = b[3];

    for (int l = 0; l < MPPI_LANES; l++)
    {
      s->acc[l] += pk->wtouch_w
                   * SQ(mmax_c(0.0, -pk->touch - (s->py[l] + (s->R[3][l] * b0) + (s->R[4][l] * b1)
                                                  + (s->R[5][l] * b2) - b3)));
    }
  }
  for (int si = 0; si < ns; si++)
  {
    const double *b = &c[5 * si];
    const double  b0 = b[0];
    const double  b1 = b[1];
    const double  b2 = b[2];
    const double  b3 = b[3];

    for (int l = 0; l < MPPI_LANES; l++)
    {
      const double yh = s->py[l] + (s->R[3][l] * b0) + (s->R[4][l] * b1) + (s->R[5][l] * b2) - b3;

      s->low[l] = lm_sel(yh < s->low[l], yh, s->low[l]);
    }
  }
  const double rws = pk->wskim_w * rf[MR_W_SKIM];
  const double rsk = rf[MR_SKIM];

  for (int l = 0; l < MPPI_LANES; l++)
  {
    s->acc[l] += rws * SQ(s->low[l] - rsk);
  }
  for (int ri = 0; ri < nr; ri++)
  {
    const double *b = &r[3 * ri];
    const double  b0 = b[0];
    const double  b1 = b[1];
    const double  b2 = b[2];

    for (int l = 0; l < MPPI_LANES; l++)
    {
      s->acc[l] += pk->wcrash_w
                   * SQ(mmax_c(0.0, pk->skim - (s->py[l] + (s->R[3][l] * b0) + (s->R[4][l] * b1) + (s->R[5][l] * b2))));
    }
  }
}

MPPI_STREAMING static MPPI_FLATTEN void rollout_block(const double *restrict x0, const double *const *restrict u_lane,
                                                      const double *restrict ref, const double *restrict k,
                                                      const double *restrict c, int nc, int ns,
                                                      const double *restrict r, int nr,
                                                      const double *restrict weight, const double *restrict u0,
                                                      int h, double dt, double w_p,
                                                      const double *restrict wind, double *restrict out,
                                                      double *restrict far_out)
{
  lanes_t s;
  plane_t pk;

  lanes_laid(&s, x0, u0);
  plane_laid(&pk, k, w_p, wind);
  weights_laid(&pk, weight);
  for (int t = 0; t < h; t++)
  {
    const double *rf = &ref[(size_t)MR_REF * (size_t)t];
    const size_t  u_off = (size_t)t * 4U;

    for (int l = 0; l < MPPI_LANES; l++)
    {
      const double *ul = &u_lane[l][u_off];

      s.ut0[l] = ul[0];
      s.ut1[l] = ul[1];
      s.ut2[l] = ul[2];
      s.ut3[l] = ul[3];
    }
    lanes_forced(&s, &pk);
    lanes_touched(&s, &pk, c, nc);
    lanes_stepped(&s, &pk, rf, dt);
    lanes_costed(&s, &pk, rf, c, nc, ns, r, nr);
  }
  for (int l = 0; l < MPPI_LANES; l++)
  {
    out[l] = mmin_c(s.acc[l], MPPI_COST_CAP);
    far_out[l] = s.far_acc[l];
  }
}

void mppi_plane_costs_lanes(const double *restrict x0, const double *restrict u,
                            const double *restrict ref, const double *restrict k,
                            const double *restrict c, int nc, int ns,
                            const double *restrict r, int nr, const double *restrict weight,
                            const double *restrict u0, int n, int h, double dt, double w_p,
                            const double *restrict wind, double *restrict cost)
{
  const size_t stride = (size_t)h * 4U;

  for (int base = 0; base < n; base += MPPI_LANES)
  {
    const int           count = ((n - base) < MPPI_LANES) ? (n - base) : MPPI_LANES;
    const double       *u_lane[MPPI_LANES];
    _Alignas(64) double block_out[MPPI_LANES];
    _Alignas(64) double block_far[MPPI_LANES];

    for (int l = 0; l < MPPI_LANES; l++)
    {
      const int src = (l < count) ? l : 0;
      const int at = base + src;

      u_lane[l] = &u[(size_t)at * stride];
    }
    rollout_block(x0, u_lane, ref, k, c, nc, ns, r, nr, weight, u0, h, dt, w_p, wind, block_out, block_far);
    for (int l = 0; l < count; l++)
    {
      cost[base + l] = (block_far[l] == 0.0)
                           ? block_out[l]
                           : mppi_plane_rollout(x0, u_lane[l], ref, k, c, nc, ns, r, nr, weight, u0, h, dt, w_p, wind);
    }
  }
}
