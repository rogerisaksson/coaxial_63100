/** wbc_rounds_com.c - the striding face projection that leaves the centre of mass's acceleration as it is asked
    (wbc_rounds.h): machine.stack.rounds.taken_com, its forces drawn back into their cones and its moments into their
    rooms. Portable C11, the host's alone. */
#include "wbc_rounds_taken.h"
#include "wbc_np.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

/** The step along `f1 + a * df`, no longer than `out`, where it meets `muk`'s round cone. */
static double cone_met(const double f1[3], const double df[3], double muk, double out)
{
  const double df1m = muk * df[1];
  const double f11m = muk * f1[1];
  const double qa = ((df[0] * df[0]) + (df[2] * df[2])) - (df1m * df1m);
  const double qb = 2.0 * (((f1[0] * df[0]) + (f1[2] * df[2])) - (((muk * muk) * f1[1]) * df[1]));
  const double qc = pymax(0.0, ((f1[0] * f1[0]) + (f1[2] * f1[2])) - (f11m * f11m));
  double       met;

  if (fabs(qa) <= 1e-15)
  {
    met = (qb > 1e-15) ? pymin(out, pymax(0.0, qc / qb)) : out;
  }
  else
  {
    const double root = sqrt(pymax(0.0, (qb * qb) + ((4.0 * qa) * qc)));

    met = pymin(out, pymax(0.0, (qa > 0.0) ? (((-qb) + root) / (2.0 * qa)) : (((-qb) - root) / (2.0 * qa))));
  }
  return met;
}

/** Largest ray step `<= alpha` keeping `f1 + a * df` pressing and inside `muk`'s round cone. */
static double sole_alpha_step(const double f1[3], const double df[3], double muk, double alpha)
{
  double out = alpha;
  double fe[3];
  double mf_e;

  if (((f1[1] + (out * df[1])) < 0.0) && (df[1] < -1e-15))
  {
    out = pymin(out, pymax(0.0, (-f1[1]) / df[1]));
  }
  fe[0] = f1[0] + (out * df[0]);
  fe[1] = f1[1] + (out * df[1]);
  fe[2] = f1[2] + (out * df[2]);
  mf_e = muk * pymax(fe[1], 0.0);
  if (((fe[0] * fe[0]) + (fe[2] * fe[2])) > ((mf_e * mf_e) + 1e-12))
  {
    out = cone_met(f1, df, muk, out);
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

/** Standing sole `k`'s moment in its own axes, inside its room at its push, into `mc`: whether it was past that. */
static bool sole_moment_past(const wbc_step_t *p, const wbc_geo_t *g, int k, const double *u, double mc[3])
{
  const double fy = pymax(u[(6 * k) + 4], 0.0);
  const double ek = g->edges[k];
  const double c0 = p->room[1] * fy;
  const double c1 = (g->mu[k] * p->yaw_m) * fy;
  const double c2 = p->room[0] * fy;
  const double lo0 = (-c0) * (1.0 - (2.0 * pymax(-ek, 0.0)));
  const double hi0 = c0 * (1.0 - (2.0 * pymax(ek, 0.0)));
  double       ml[3];

  wbc_matmul(&p->blas, VIEW(g->frames[k], 1, 3), VIEW(&u[6 * k], 1, 0), ml, 1, 0, 3, 3, 1);
  mc[0] = pymin(pymax(ml[0], lo0), hi0);
  mc[1] = pymin(pymax(ml[1], -c1), c1);
  mc[2] = pymin(pymax(ml[2], -c2), c2);
  return (fabs(mc[0] - ml[0]) > 1e-12) || (fabs(mc[1] - ml[1]) > 1e-12) || (fabs(mc[2] - ml[2]) > 1e-12);
}

/** Clip standing sole `k`'s moment into its room at its push, forces untouched. */
static void clip_sole_moment_step(const wbc_step_t *p, const wbc_geo_t *g, int k, double *u)
{
  double     mc[3];
  const bool past = (g->stance[k] > 0.0) && sole_moment_past(p, g, k, u, mc);

  if (past)
  {
    wbc_matmul(&p->blas, VIEW(g->frames[k], 3, 1), VIEW(mc, 1, 0), &u[6 * k], 1, 0, 3, 3, 1);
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
  }
  if (bad == 0)
  {
    wbc_matmul(&p->blas, VIEW(w_sc, 3, 1), VIEW(lam0, 1, 0), wlam, 1, 0, nu, 3, 1);
    for (int j = 0; j < nu; j++)
    {
      u0_g[j] = u1[j] + (du0[j] - wlam[j]);
    }
  }
  return bad;
}

/** Initialize static 12-sole face and normal matrices `F` and `N` for `wbc_rounds_taken_com`. */
static void taken_com_init_fn(const wbc_geo_t *g, double *F, double *N)
{
  const int nu = g->nu;

  (void)memset(F, 0, (size_t)2U * (size_t)CONE_FACES * (size_t)nu * sizeof(double));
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
static int taken_com_project(const wbc_step_t *p, const wbc_geo_t *g, const wbc_taken_t *s,
                             const double *restrict u0_g, const double *gi_eq, const double *N, double *F,
                             double *restrict u, double *work)
{
  const int        nu = g->nu;
  double *restrict C = work;
  double *restrict GC = &C[CONE_FACES * nu];
  double *restrict CG = &GC[CONE_FACES * nu];
  double *restrict A = &CG[CONE_FACES * nu];
  double *restrict cu = &A[CONE_FACES * CONE_FACES];
  double *restrict x = &cu[CONE_FACES];
  double *restrict t = &x[CONE_FACES];
  double *restrict rest = &t[nu];
  int              bad;

  for (int k = 0; k < 2; k++)
  {
    F[(((6 * k) + 3) * nu) + (6 * k) + 3] = s->dir_r[k][0];
    F[(((6 * k) + 3) * nu) + (6 * k) + 5] = s->dir_r[k][1];
    F[(((6 * k) + 5) * nu) + (6 * k) + 3] = s->dir_t[k][0];
    F[(((6 * k) + 5) * nu) + (6 * k) + 5] = s->dir_t[k][1];
  }
  for (int i = 0; i < CONE_FACES; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      C[(i * nu) + j] = s->met[i] * (F[(i * nu) + j] - (s->share[i] * N[(i * nu) + j]));
    }
  }
  wbc_matmul(&p->blas, VIEW(gi_eq, nu, 1), VIEW(C, 1, nu), GC, CONE_FACES, 1, nu, nu, CONE_FACES);
  wbc_matmul(&p->blas, VIEW(C, nu, 1), VIEW(gi_eq, nu, 1), CG, nu, 1, CONE_FACES, nu, nu);
  wbc_matmul(&p->blas, VIEW(CG, nu, 1), VIEW(C, 1, nu), A, CONE_FACES, 1, CONE_FACES, nu, CONE_FACES);
  for (int i = 0; i < CONE_FACES; i++)
  {
    const double dg = (1.0 - s->met[i]) + (WBC_STEP_COM_GIVE * s->met[i]);

    for (int j = 0; j < CONE_FACES; j++)
    {
      A[(i * CONE_FACES) + j] = A[(i * CONE_FACES) + j] + ((i == j) ? dg : 0.0);
    }
  }
  wbc_matmul(&p->blas, VIEW(C, nu, 1), VIEW(u0_g, 1, 0), cu, 1, 0, CONE_FACES, nu, 1);
  bad = wbc_solve(&p->blas, VIEW(A, CONE_FACES, 1), VIEW(cu, 1, 0), CONE_FACES, 1, x, rest);
  if (bad == 0)
  {
    wbc_matmul(&p->blas, VIEW(GC, CONE_FACES, 1), VIEW(x, 1, 0), t, 1, 0, nu, CONE_FACES, 1);
    for (int j = 0; j < nu; j++)
    {
      u[j] = u0_g[j] - t[j];
    }
  }
  return bad;
}

int wbc_rounds_taken_com(const wbc_step_t *p, wbc_geo_t *g, const double *restrict u0, const double *restrict u1,
                         const double *restrict sc, const double ac[3], double *restrict at, double *work)
{
  const int        nu = g->nu;
  double *restrict Gi = work;
  double *restrict gi_eq = &Gi[nu * nu];
  double *restrict u0_g = &gi_eq[nu * nu];
  double *restrict F = &u0_g[nu];
  double *restrict N = &F[CONE_FACES * nu];
  double *restrict u = &N[CONE_FACES * nu];
  double *restrict dummy = &u[nu];
  double *restrict pwork = &dummy[nu];
  double           out[CONE_FACES];
  double           to[CONE_FACES];
  double           dirs[2][2];
  wbc_taken_t      s;
  int              bad;

  (void)memset(&s, 0, sizeof(s));
  wbc_rounds_kinetic(p, g);
  bad = wbc_inv(&p->blas, VIEW(g->kinetic, nu, 1), nu, Gi, pwork);
  if (bad == 0)
  {
    bad = taken_com_gi_eq(p, nu, Gi, sc, u0, u1, gi_eq, u0_g, pwork);
  }
  if (bad == 0)
  {
    taken_com_init_fn(g, F, N);
  }
  for (int round = 0; (round < p->rounds) && (bad == 0); round++)
  {
    bad = taken_com_project(p, g, &s, u0_g, gi_eq, N, F, u, pwork);
    if (bad == 0)
    {
      wbc_rounds_faced(p, g, u, dummy, out, to, dirs);
      wbc_rounds_advance(p, g, u, ac[1], dirs, &s, out, to);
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
