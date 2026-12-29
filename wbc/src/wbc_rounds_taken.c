/** wbc_rounds_taken.c - striding face projection and kinetic metric (wbc_step.h). Portable C11. */
#include "wbc_np.h"
#include "wbc_step.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

typedef struct
{
  double met[13];
  double share[13];
  double level[13];
  double pmet[13];
  double pshare[13];
  double plevel12;
  double dir_r[2][2];
  double pdir_r[2][2];
  double dir_t[2][2];
  double pdir_t[2][2];
  int    have_prev;
} taken_st_t;

static double pymax(double a, double b)
{
  return (b > a) ? b : a;
}

static double pymin(double a, double b)
{
  return (b < a) ? b : a;
}

static double clipped(double x, double lo, double hi)
{
  const double m = (x != x) ? x : ((x > lo) ? x : lo);

  return (m != m) ? m : ((m < hi) ? m : hi);
}

/** machine.stack.rounds.faced: each standing sole's wrench in its round friction cone,
    the faces it was past, each face's share of the sole's push, and each sole's radial
    friction unit direction (nx, nz). */
static void faced(const wbc_step_t *p, const wbc_geo_t *g, const double *u, double *out, double past[12],
                  double share[12], double dirs[2][2])
{
  (void)memcpy(out, u, (size_t)g->nu * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    const double *R = g->frames[k];
    const double  ek = g->edges[k];
    const double  muk = g->mu[k];
    const double  low_m[3] = {-(p->room[1] * (1.0 - (2.0 * pymax(-ek, 0.0)))), -(muk * p->yaw_m), -p->room[0]};
    const double  high_m[3] = {p->room[1] * (1.0 - (2.0 * pymax(ek, 0.0))), muk * p->yaw_m, p->room[0]};
    const double  fx = u[(6 * k) + 3];
    const double  fy_raw = u[(6 * k) + 4];
    const double  fz = u[(6 * k) + 5];
    const double  fy = pymax(fy_raw, 0.0);
    const double  fh = sqrt((fx * fx) + (fz * fz));
    const double  mf = muk * fy;
    const double  over = ((fh > mf) ? 1.0 : 0.0) * ((fh > 1e-12) ? 1.0 : 0.0);
    const double  safe = fh + (1.0 - over);
    const double  nx = over * (fx / safe);
    const double  nz = over * (fz / safe);
    const double  sc = 1.0 + (over * ((mf / safe) - 1.0));
    const double  past_r = (g->stance[k] * (((fh - mf) > 1e-9) ? 1.0 : 0.0)) * over;
    double        was_m[3];
    double        in_m[3];
    double        w[6];

    wbc_matmul(&p->blas, VIEW(R, 1, 3), VIEW(&u[6 * k], 1, 0), was_m, 1, 0, 3, 3, 1);
    for (int j = 0; j < 3; j++)
    {
      const double lfy = low_m[j] * fy;
      const double hfy = high_m[j] * fy;

      in_m[j] = clipped(was_m[j], lfy, hfy);
      past[(6 * k) + j] = g->stance[k] * ((fabs(in_m[j] - was_m[j]) > 1e-9) ? 1.0 : 0.0);
      share[(6 * k) + j] = (was_m[j] < lfy) ? low_m[j] : high_m[j];
    }
    past[(6 * k) + 3] = past_r;
    past[(6 * k) + 4] = g->stance[k] * ((fabs(fy - fy_raw) > 1e-9) ? 1.0 : 0.0);
    past[(6 * k) + 5] = past_r * ((fy <= 1e-12) ? 1.0 : 0.0);
    share[(6 * k) + 3] = muk;
    share[(6 * k) + 4] = 0.0;
    share[(6 * k) + 5] = 0.0;
    dirs[k][0] = nx;
    dirs[k][1] = nz;
    wbc_matmul(&p->blas, VIEW(R, 3, 1), VIEW(in_m, 1, 0), w, 1, 0, 3, 3, 1);
    w[3] = fx * sc;
    w[4] = fy;
    w[5] = fz * sc;
    for (int j = 0; j < 6; j++)
    {
      out[(6 * k) + j] += g->stance[k] * (w[j] - u[(6 * k) + j]);
    }
  }
}

/** Populate `g->kinetic` once per step when `taken` actually hits an active face. */
static void build_kinetic(const wbc_step_t *p, wbc_geo_t *g)
{
  const int nu = g->nu;
  const int n = p->n;

  if (g->kin_ready == 0)
  {
    wbc_matmul(&p->blas, VIEW(g->full, 1, nu), VIEW(p->M, n, 1), g->fm, n, 1, nu, n, n);
    wbc_matmul(&p->blas, VIEW(g->fm, n, 1), VIEW(g->full, nu, 1), g->kinetic, nu, 1, nu, n, nu);
    for (int j = 0; j < nu; j++)
    {
      const double keep = (p->w_keep * ((j < 12) ? g->stance[j / 6] : 0.0)) * g->part[j];
      const double sw = (p->w_swing * g->swung[j]) + g->spare[j];

      g->kinetic[(j * nu) + j] = g->kinetic[(j * nu) + j] + ((sw * sw) + (keep * keep));
    }
    for (int i = 0; i < nu; i++)
    {
      for (int j = 0; j < nu; j++)
      {
        g->kinetic[(i * nu) + j] = (i == j) ? g->kinetic[(i * nu) + j] : (g->kinetic[(i * nu) + j] + 0.0);
      }
    }
    g->kin_ready = 1;
  }
}

/** Initialize static constraint matrices F and N on first active face. */
static void taken_init_fn(const wbc_geo_t *g, double *F, double *N)
{
  const int nu = g->nu;

  (void)memset(F, 0, (size_t)2U * 13U * (size_t)nu * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        F[(((6 * k) + i) * nu) + (6 * k) + j] = g->frames[k][(3 * j) + i];
      }
    }
    F[(((6 * k) + 4) * nu) + (6 * k) + 4] = 1.0;
    for (int i = 0; i < 6; i++)
    {
      N[(((6 * k) + i) * nu) + (6 * k) + 4] = 1.0;
    }
  }
  (void)memcpy(&F[12 * nu], g->up, (size_t)nu * sizeof(double));
}

/** Check height band and whether active face set or directions changed. */
static int taken_changed(const wbc_step_t *p, const wbc_geo_t *g, taken_st_t *s, const double *u, double lo,
                         double hi, int *any_met)
{
  const double ay = wbc_dot(&p->blas, g->up, 1, u, 1, g->nu) - p->g;
  const double past = pymin(pymax(ay, lo), hi) + p->g;
  int          changed = (s->have_prev == 0) ? 1 : 0;

  *any_met = 0;
  s->level[12] += (1.0 - s->met[12]) * (past - s->level[12]);
  s->met[12] = pymax(s->met[12], g->grounded * ((fabs((past - p->g) - ay) > 1e-9) ? 1.0 : 0.0));
  if ((s->met[12] != 0.0) && (s->level[12] != s->plevel12))
  {
    changed = 1;
  }
  for (int i = 0; i < 13; i++)
  {
    if (s->met[i] != 0.0)
    {
      *any_met = 1;
    }
    if ((s->met[i] != s->pmet[i]) || (s->share[i] != s->pshare[i]))
    {
      changed = 1;
    }
  }
  for (int k = 0; k < 2; k++)
  {
    if ((s->dir_r[k][0] != s->pdir_r[k][0]) || (s->dir_r[k][1] != s->pdir_r[k][1])
        || (s->dir_t[k][0] != s->pdir_t[k][0]) || (s->dir_t[k][1] != s->pdir_t[k][1]))
    {
      changed = 1;
    }
  }
  return changed;
}

/** Assemble projected system `A * x = cu` from active faces and kinetic inverse `Gi`. */
static void taken_build_system(const wbc_step_t *p, const wbc_geo_t *g, const taken_st_t *s,
                               const double *restrict u0, const double *Gi, const double *N, double *F, double *C,
                               double *GC, double *CG, double *A, double *cu)
{
  const int nu = g->nu;

  for (int k = 0; k < 2; k++)
  {
    F[(((6 * k) + 3) * nu) + (6 * k) + 3] = s->dir_r[k][0];
    F[(((6 * k) + 3) * nu) + (6 * k) + 5] = s->dir_r[k][1];
    F[(((6 * k) + 5) * nu) + (6 * k) + 3] = s->dir_t[k][0];
    F[(((6 * k) + 5) * nu) + (6 * k) + 5] = s->dir_t[k][1];
  }
  for (int i = 0; i < 13; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      C[(i * nu) + j] = s->met[i] * (F[(i * nu) + j] - (s->share[i] * N[(i * nu) + j]));
    }
  }
  wbc_matmul(&p->blas, VIEW(Gi, nu, 1), VIEW(C, 1, nu), GC, 13, 1, nu, nu, 13);
  wbc_matmul(&p->blas, VIEW(C, nu, 1), VIEW(Gi, nu, 1), CG, nu, 1, 13, nu, nu);
  wbc_matmul(&p->blas, VIEW(CG, nu, 1), VIEW(C, 1, nu), A, 13, 1, 13, nu, 13);
  for (int i = 0; i < 13; i++)
  {
    for (int j = 0; j < 13; j++)
    {
      A[(i * 13) + j] = A[(i * 13) + j] + ((i == j) ? ((1.0 - s->met[i]) + (1e-9 * ((i == 12) ? 1.0 : 0.0))) : 0.0);
    }
  }
  wbc_matmul(&p->blas, VIEW(C, nu, 1), VIEW(u0, 1, 0), cu, 1, 0, 13, nu, 1);
  for (int i = 0; i < 13; i++)
  {
    cu[i] = cu[i] - (s->met[i] * s->level[i]);
  }
}

/** Project `u0` onto active cone and height faces in the kinetic metric. */
static int taken_project(const wbc_step_t *p, wbc_geo_t *g, taken_st_t *s, const double *restrict u0,
                         double *restrict u, double *work, int *gi_ready)
{
  const int        nu = g->nu;
  double *restrict Gi = work;
  double *restrict F = &Gi[nu * nu];
  double *restrict N = &F[13 * nu];
  double *restrict C = &N[13 * nu];
  double *restrict GC = &C[13 * nu];
  double *restrict CG = &GC[13 * nu];
  double *restrict A = &CG[13 * nu];
  double *restrict cu = &A[169 + nu];
  double *restrict x = &cu[13];
  double *restrict t = &x[13];
  double *restrict rest = &t[nu];
  int              bad = 0;

  if (*gi_ready == 0)
  {
    build_kinetic(p, g);
    bad = wbc_inv(&p->blas, VIEW(g->kinetic, nu, 1), nu, Gi, rest);
    if (bad == 0)
    {
      taken_init_fn(g, F, N);
      *gi_ready = 1;
    }
  }
  if (bad == 0)
  {
    taken_build_system(p, g, s, u0, Gi, N, F, C, GC, CG, A, cu);
    bad = wbc_solve(&p->blas, VIEW(A, 13, 1), VIEW(cu, 1, 0), 13, 1, x, rest);
    if (bad == 0)
    {
      wbc_matmul(&p->blas, VIEW(GC, 13, 1), VIEW(x, 1, 0), t, 1, 0, nu, 13, 1);
      for (int j = 0; j < nu; j++)
      {
        u[j] = u0[j] - t[j];
      }
    }
  }
  return bad;
}

/** Update radial/tangent cone face directions for sole `k` after `faced`. */
static void taken_cone_sole(const wbc_geo_t *g, const double *u, const double dirs[2][2], int k,
                            int other_new, int both, double c8, double s8, taken_st_t *s, double out[12],
                            double to[12])
{
  if (out[(6 * k) + 3] > 0.0)
  {
    if (s->met[(6 * k) + 3] == 0.0)
    {
      const double fx = u[(6 * k) + 3];
      const double fy = pymax(u[(6 * k) + 4], 0.0);
      const double fz = u[(6 * k) + 5];
      const double fh = sqrt((fx * fx) + (fz * fz));

      if ((both != 0) && (out[(6 * k) + 5] == 0.0) && ((fh * c8) > (g->mu[k] * fy)))
      {
        const double nx = dirs[k][0];
        const double nz = dirs[k][1];

        s->dir_r[k][0] = (nx * c8) - (nz * s8);
        s->dir_r[k][1] = (nx * s8) + (nz * c8);
        s->dir_t[k][0] = (nx * c8) + (nz * s8);
        s->dir_t[k][1] = ((-nx) * s8) + (nz * c8);
        out[(6 * k) + 5] = 1.0;
        to[(6 * k) + 5] = to[(6 * k) + 3];
      }
      else
      {
        s->dir_r[k][0] = dirs[k][0];
        s->dir_r[k][1] = dirs[k][1];
      }
    }
    else if ((s->met[(6 * k) + 5] == 0.0) && (out[(6 * k) + 5] == 0.0))
    {
      if (other_new != 0)
      {
        s->dir_r[k][0] = dirs[k][0];
        s->dir_r[k][1] = dirs[k][1];
      }
      else
      {
        const double cross = fabs((s->dir_r[k][0] * dirs[k][1]) - (s->dir_r[k][1] * dirs[k][0]));

        if (cross > 1e-4)
        {
          s->dir_t[k][0] = dirs[k][0];
          s->dir_t[k][1] = dirs[k][1];
          out[(6 * k) + 5] = 1.0;
          to[(6 * k) + 5] = to[(6 * k) + 3];
        }
      }
    }
    else
    {
      /* radial direction already set and tangent inactive */
    }
  }
  if ((out[(6 * k) + 5] > 0.0) && (s->met[(6 * k) + 5] == 0.0) && (to[(6 * k) + 5] == 0.0))
  {
    s->dir_t[k][0] = -dirs[k][1];
    s->dir_t[k][1] = dirs[k][0];
  }
}

/** Advance active faces and directions after `faced`. */
static void taken_advance(const wbc_step_t *p, const wbc_geo_t *g, const double *u, const double dirs[2][2],
                          taken_st_t *s, double out[12], double to[12])
{
  const double rh = sqrt(0.5);
  const double c8 = sqrt(0.5 + (0.5 * rh));
  const double s8 = sqrt(0.5 - (0.5 * rh));
  const int    both = ((g->stance[0] > 0.0) && (g->stance[1] > 0.0)
                       && (wbc_dot(&p->blas, g->up, 1, u, 1, g->nu) > (p->g / 3.0))) ? 1 : 0;
  int          other_new = 0;

  for (int i = 0; i < 12; i++)
  {
    if (((i % 6) != 3) && ((i % 6) != 5) && (out[i] > s->met[i]))
    {
      other_new = 1;
    }
  }
  for (int k = 0; k < 2; k++)
  {
    taken_cone_sole(g, u, dirs, k, other_new, both, c8, s8, s, out, to);
  }
  for (int i = 0; i < 12; i++)
  {
    s->share[i] += out[i] * (to[i] - s->share[i]);
    s->met[i] = npmax(s->met[i], out[i]);
  }
}

int wbc_rounds_taken(const wbc_step_t *p, wbc_geo_t *g, const double *restrict u0, double lo, double hi,
                     double *restrict at, double *work)
{
  const int        nu = g->nu;
  double *restrict u = &work[(nu * nu) + (6 * 13 * nu) + 169];
  double           out[12];
  double           to[12];
  double           dirs[2][2];
  taken_st_t       s;
  int              gi_ready = 0;
  int              bad = 0;
  int              done = 0;

  (void)memset(&s, 0, sizeof(s));

  (void)memcpy(u, u0, (size_t)nu * sizeof(double));
  (void)memcpy(at, u0, (size_t)nu * sizeof(double));
  for (int round = 0; (round < p->rounds) && (bad == 0) && (done == 0); round++)
  {
    int any_met = 0;

    if (taken_changed(p, g, &s, u, lo, hi, &any_met) == 0)
    {
      done = 1;
    }
    else
    {
      if (any_met != 0)
      {
        bad = taken_project(p, g, &s, u0, u, work, &gi_ready);
      }
      if (bad == 0)
      {
        (void)memcpy(s.pmet, s.met, sizeof(s.pmet));
        (void)memcpy(s.pshare, s.share, sizeof(s.pshare));
        (void)memcpy(s.pdir_r, s.dir_r, sizeof(s.pdir_r));
        (void)memcpy(s.pdir_t, s.dir_t, sizeof(s.pdir_t));
        s.plevel12 = s.level[12];
        s.have_prev = 1;
        faced(p, g, u, at, out, to, dirs);
        taken_advance(p, g, u, dirs, &s, out, to);
      }
    }
  }
  return bad;
}

void wbc_rounds_faced(const wbc_step_t *p, const wbc_geo_t *g, const double *u, double *out, double past[12],
                      double share[12], double dirs[2][2])
{
  faced(p, g, u, out, past, share, dirs);
}

/** Largest ray step `<= alpha` keeping `f1 + a * df` pressing and inside `muk`'s round cone. */
static double sole_alpha_step(const double f1[3], const double df[3], double muk, double alpha)
{
  double out = alpha;
  double fe[3];
  double fy_e;
  double mf_e;

  if (((f1[1] + (out * df[1])) < 0.0) && (df[1] < -1e-15))
  {
    out = pymin(out, pymax(0.0, (-f1[1]) / df[1]));
  }
  fe[0] = f1[0] + (out * df[0]);
  fe[1] = f1[1] + (out * df[1]);
  fe[2] = f1[2] + (out * df[2]);
  fy_e = pymax(fe[1], 0.0);
  mf_e = muk * fy_e;
  if (((fe[0] * fe[0]) + (fe[2] * fe[2])) > ((mf_e * mf_e) + 1e-12))
  {
    const double df1m = muk * df[1];
    const double f11m = muk * f1[1];
    const double qa = ((df[0] * df[0]) + (df[2] * df[2])) - (df1m * df1m);
    const double qb = 2.0 * (((f1[0] * df[0]) + (f1[2] * df[2])) - (((muk * muk) * f1[1]) * df[1]));
    const double qc = pymax(0.0, ((f1[0] * f1[0]) + (f1[2] * f1[2])) - (f11m * f11m));

    if (fabs(qa) <= 1e-15)
    {
      out = (qb > 1e-15) ? pymin(out, pymax(0.0, qc / qb)) : out;
    }
    else
    {
      const double root = sqrt(pymax(0.0, (qb * qb) + ((4.0 * qa) * qc)));
      const double r = (qa > 0.0) ? (((-qb) + root) / (2.0 * qa)) : (((-qb) - root) / (2.0 * qa));

      out = pymin(out, pymax(0.0, r));
    }
  }
  return pymax(0.0, pymin(1.0, out));
}

/** Largest step in `[0, 1]` from `u1` toward `u2` keeping each standing sole's force in its cone. */
static double cone_alpha_step(const wbc_geo_t *g, const double *u1, const double *u2)
{
  double alpha = 1.0;

  for (int k = 0; k < 2; k++)
  {
    const double df[3] = {u2[(6 * k) + 3] - u1[(6 * k) + 3], u2[(6 * k) + 4] - u1[(6 * k) + 4],
                          u2[(6 * k) + 5] - u1[(6 * k) + 5]};

    alpha = (g->stance[k] > 0.0) ? sole_alpha_step(&u1[(6 * k) + 3], df, g->mu[k], alpha) : alpha;
  }
  return alpha;
}

/** `u` with standing soles' and contacts' forces drawn back to `alpha` from `u1` (`sumf` invariant). */
static void scale_forces_step(const wbc_step_t *p, const wbc_geo_t *g, const double *u1, double alpha, double *u)
{
  if (alpha < 1.0)
  {
    for (int k = 0; k < 2; k++)
    {
      const int on = (g->stance[k] > 0.0) ? 1 : 0;

      for (int j = 0; j < 3; j++)
      {
        const int idx = (6 * k) + 3 + j;

        u[idx] = (on != 0) ? (u1[idx] + (alpha * (u[idx] - u1[idx]))) : u[idx];
      }
    }
    for (int j = 0; j < g->k3; j++)
    {
      const int idx = p->nu0 + j;

      u[idx] = u1[idx] + (alpha * (u[idx] - u1[idx]));
    }
  }
}

/** Clip standing sole `k`'s moment into its room at its push, forces untouched. */
static void clip_sole_moment_step(const wbc_step_t *p, const wbc_geo_t *g, int k, double *u)
{
  if (g->stance[k] > 0.0)
  {
    const double *R = g->frames[k];
    const double  fy = pymax(u[(6 * k) + 4], 0.0);
    const double  ek = g->edges[k];
    const double  muk = g->mu[k];
    const double  c0 = p->room[1] * fy;
    const double  c1 = (muk * p->yaw_m) * fy;
    const double  c2 = p->room[0] * fy;
    const double  lo0 = (-c0) * (1.0 - (2.0 * pymax(-ek, 0.0)));
    const double  hi0 = c0 * (1.0 - (2.0 * pymax(ek, 0.0)));
    double        ml[3];
    double        mc[3];

    wbc_matmul(&p->blas, VIEW(R, 1, 3), VIEW(&u[6 * k], 1, 0), ml, 1, 0, 3, 3, 1);
    mc[0] = pymin(pymax(ml[0], lo0), hi0);
    mc[1] = pymin(pymax(ml[1], -c1), c1);
    mc[2] = pymin(pymax(ml[2], -c2), c2);
    if ((fabs(mc[0] - ml[0]) > 1e-12) || (fabs(mc[1] - ml[1]) > 1e-12) || (fabs(mc[2] - ml[2]) > 1e-12))
    {
      wbc_matmul(&p->blas, VIEW(R, 3, 1), VIEW(mc, 1, 0), &u[6 * k], 1, 0, 3, 3, 1);
    }
  }
}

/** Build CoM-null inverse metric `gi_eq` and `u0_g` matching `rounds.taken_com`. */
static int taken_com_gi_eq(const wbc_step_t *p, int nu, const double *Gi, const double *sc,
                           const double *u0, const double *u1, double *gi_eq, double *u0_g, double *work)
{
  double *w_sc = work;
  double *swt = &w_sc[3 * nu];
  double *proj = &swt[3 * nu];
  double *rest = &proj[nu * nu];
  double  s_sc[9];
  double  su0[3];
  double  lam0[3];
  double  du0[WBC_STEP_U];
  double  wlam[WBC_STEP_U];
  int     bad;

  wbc_matmul(&p->blas, VIEW(Gi, nu, 1), VIEW(sc, 1, nu), w_sc, 3, 1, nu, nu, 3);
  wbc_matmul(&p->blas, VIEW(sc, nu, 1), VIEW(w_sc, 3, 1), s_sc, 3, 1, 3, nu, 3);
  bad = wbc_solve(&p->blas, VIEW(s_sc, 3, 1), VIEW(w_sc, 1, 3), 3, nu, swt, rest);
  if (bad == 0)
  {
    wbc_matmul(&p->blas, VIEW(w_sc, 3, 1), VIEW(swt, nu, 1), proj, nu, 1, nu, 3, nu);
    for (int j = 0; j < (nu * nu); j++)
    {
      gi_eq[j] = Gi[j] - proj[j];
    }
    for (int j = 0; j < nu; j++)
    {
      du0[j] = u0[j] - u1[j];
    }
    wbc_matmul(&p->blas, VIEW(sc, nu, 1), VIEW(du0, 1, 0), su0, 1, 0, 3, nu, 1);
    bad = wbc_solve(&p->blas, VIEW(s_sc, 3, 1), VIEW(su0, 1, 0), 3, 1, lam0, rest);
    if (bad == 0)
    {
      wbc_matmul(&p->blas, VIEW(w_sc, 3, 1), VIEW(lam0, 1, 0), wlam, 1, 0, nu, 3, 1);
      for (int j = 0; j < nu; j++)
      {
        u0_g[j] = u1[j] + (du0[j] - wlam[j]);
      }
    }
  }
  return bad;
}

/** Initialize static 12-sole face and normal matrices `F` and `N` for `wbc_rounds_taken_com`. */
static void taken_com_init_fn(const wbc_geo_t *g, double *F, double *N)
{
  const int nu = g->nu;

  (void)memset(F, 0, (size_t)2U * 12U * (size_t)nu * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        F[(((6 * k) + i) * nu) + (6 * k) + j] = g->frames[k][(3 * j) + i];
      }
    }
    F[(((6 * k) + 4) * nu) + (6 * k) + 4] = 1.0;
    for (int i = 0; i < 6; i++)
    {
      N[(((6 * k) + i) * nu) + (6 * k) + 4] = 1.0;
    }
  }
}

/** Project `u0_g` onto active sole faces in CoM-null inverse metric `gi_eq`. */
static int taken_com_project(const wbc_step_t *p, const wbc_geo_t *g, const taken_st_t *s,
                             const double *restrict u0_g, const double *gi_eq, const double *N, double *F,
                             double *restrict u, double *work)
{
  const int        nu = g->nu;
  double *restrict C = work;
  double *restrict GC = &C[12 * nu];
  double *restrict CG = &GC[12 * nu];
  double *restrict A = &CG[12 * nu];
  double *restrict cu = &A[12 * 12];
  double *restrict x = &cu[12];
  double *restrict t = &x[12];
  double *restrict rest = &t[nu];
  int              bad;

  for (int k = 0; k < 2; k++)
  {
    F[(((6 * k) + 3) * nu) + (6 * k) + 3] = s->dir_r[k][0];
    F[(((6 * k) + 3) * nu) + (6 * k) + 5] = s->dir_r[k][1];
    F[(((6 * k) + 5) * nu) + (6 * k) + 3] = s->dir_t[k][0];
    F[(((6 * k) + 5) * nu) + (6 * k) + 5] = s->dir_t[k][1];
  }
  for (int i = 0; i < 12; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      C[(i * nu) + j] = s->met[i] * (F[(i * nu) + j] - (s->share[i] * N[(i * nu) + j]));
    }
  }
  wbc_matmul(&p->blas, VIEW(gi_eq, nu, 1), VIEW(C, 1, nu), GC, 12, 1, nu, nu, 12);
  wbc_matmul(&p->blas, VIEW(C, nu, 1), VIEW(gi_eq, nu, 1), CG, nu, 1, 12, nu, nu);
  wbc_matmul(&p->blas, VIEW(CG, nu, 1), VIEW(C, 1, nu), A, 12, 1, 12, nu, 12);
  for (int i = 0; i < 12; i++)
  {
    const double dg = (1.0 - s->met[i]) + (WBC_STEP_COM_GIVE * s->met[i]);

    for (int j = 0; j < 12; j++)
    {
      A[(i * 12) + j] = A[(i * 12) + j] + ((i == j) ? dg : 0.0);
    }
  }
  wbc_matmul(&p->blas, VIEW(C, nu, 1), VIEW(u0_g, 1, 0), cu, 1, 0, 12, nu, 1);
  bad = wbc_solve(&p->blas, VIEW(A, 12, 1), VIEW(cu, 1, 0), 12, 1, x, rest);
  if (bad == 0)
  {
    wbc_matmul(&p->blas, VIEW(GC, 12, 1), VIEW(x, 1, 0), t, 1, 0, nu, 12, 1);
    for (int j = 0; j < nu; j++)
    {
      u[j] = u0_g[j] - t[j];
    }
  }
  return bad;
}

/** Advance active sole faces and cone directions for `wbc_rounds_taken_com`. */
static void taken_com_advance(const wbc_step_t *p, const wbc_geo_t *g, const double *u, double ay1,
                              const double dirs[2][2], taken_st_t *s, double out[12], double to[12])
{
  const double rh = sqrt(0.5);
  const double c8 = sqrt(0.5 + (0.5 * rh));
  const double s8 = sqrt(0.5 - (0.5 * rh));
  const int    both = ((g->stance[0] > 0.0) && (g->stance[1] > 0.0) && (ay1 > (p->g / 3.0))) ? 1 : 0;
  const int    idx[8] = {0, 1, 2, 4, 6, 7, 8, 10};
  int          other_new = 0;

  for (int q = 0; q < 8; q++)
  {
    const int j = idx[q];

    other_new = (out[j] > s->met[j]) ? 1 : other_new;
  }
  taken_cone_sole(g, u, dirs, 0, other_new, both, c8, s8, s, out, to);
  taken_cone_sole(g, u, dirs, 1, other_new, both, c8, s8, s, out, to);
  for (int i = 0; i < 12; i++)
  {
    s->share[i] = s->share[i] + (out[i] * (to[i] - s->share[i]));
    s->met[i] = npmax(s->met[i], out[i]);
  }
}

int wbc_rounds_taken_com(const wbc_step_t *p, wbc_geo_t *g, const double *restrict u0, const double *restrict u1,
                         const double *restrict sc, const double ac[3], double *restrict at, double *work)
{
  const int        nu = g->nu;
  double *restrict Gi = work;
  double *restrict gi_eq = &Gi[nu * nu];
  double *restrict u0_g = &gi_eq[nu * nu];
  double *restrict F = &u0_g[nu];
  double *restrict N = &F[12 * nu];
  double *restrict u = &N[12 * nu];
  double *restrict dummy = &u[nu];
  double *restrict pwork = &dummy[nu];
  double           out[12];
  double           to[12];
  double           dirs[2][2];
  taken_st_t       s;
  int              bad;

  (void)memset(&s, 0, sizeof(s));
  build_kinetic(p, g);
  bad = wbc_inv(&p->blas, VIEW(g->kinetic, nu, 1), nu, Gi, pwork);
  if (bad == 0)
  {
    bad = taken_com_gi_eq(p, nu, Gi, sc, u0, u1, gi_eq, u0_g, pwork);
  }
  if (bad == 0)
  {
    taken_com_init_fn(g, F, N);
    for (int round = 0; (round < p->rounds) && (bad == 0); round++)
    {
      bad = taken_com_project(p, g, &s, u0_g, gi_eq, N, F, u, pwork);
      if (bad == 0)
      {
        faced(p, g, u, dummy, out, to, dirs);
        taken_com_advance(p, g, u, ac[1], dirs, &s, out, to);
      }
    }
  }
  if (bad == 0)
  {
    bad = taken_com_project(p, g, &s, u0_g, gi_eq, N, F, at, pwork);
  }
  if (bad == 0)
  {
    const double alpha = cone_alpha_step(g, u1, at);

    scale_forces_step(p, g, u1, alpha, at);
    clip_sole_moment_step(p, g, 0, at);
    clip_sole_moment_step(p, g, 1, at);
  }
  return bad;
}
