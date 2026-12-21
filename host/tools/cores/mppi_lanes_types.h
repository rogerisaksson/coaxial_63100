/** mppi_lanes_types.h - SIMD lane state (`lanes_t`), plane constants (`plane_t`), and scalar clamp helpers
 * shared by `mppi_lanes.c`. Host-only. */
#ifndef MPPI_LANES_TYPES_H
#define MPPI_LANES_TYPES_H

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

#endif
