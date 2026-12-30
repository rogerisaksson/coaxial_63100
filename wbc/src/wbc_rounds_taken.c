/** wbc_rounds_taken.c - striding face projection and kinetic metric (wbc_step.h). Portable C11. */
#include "wbc_rounds_taken.h"
#include "wbc_np.h"

#include <stdbool.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

static double clipped(double x, double lo, double hi)
{
  const double m = (x != x) ? x : ((x > lo) ? x : lo);

  return (m != m) ? m : ((m < hi) ? m : hi);
}

/** machine.stack.rounds.faced: each standing sole's wrench in its round friction cone,
    the faces it was past, each face's share of the sole's push, and each sole's radial
    friction unit direction (nx, nz). */
void wbc_rounds_faced(const wbc_step_t *p, const wbc_geo_t *g, const double *u, double *out, double past[CONE_FACES],
                      double share[CONE_FACES], double dirs[2][2])
{
  (void)memcpy(out, u, (size_t)g->nu * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    const double *R = g->frames[k];
    const double  ek = g->edges[k];
    const double  muk = g->mu[k];
    const double  low_m[3] = {-(p->room[1] * (1.0 - (2.0 * pymax(-ek, 0.0)))), -(muk * p->yaw_m), -p->room[0]};
    const double  high_m[3] = {p->room[1] * (1.0 - (2.0 * pymax(ek, 0.0))), muk * p->yaw_m, p->room[0]};
    const double  fx = u[CONE_RADIAL(k)];
    const double  fy_raw = u[CONE_PUSH(k)];
    const double  fz = u[CONE_ACROSS(k)];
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
    past[CONE_RADIAL(k)] = past_r;
    past[CONE_PUSH(k)] = g->stance[k] * ((fabs(fy - fy_raw) > 1e-9) ? 1.0 : 0.0);
    past[CONE_ACROSS(k)] = past_r * ((fy <= 1e-12) ? 1.0 : 0.0);
    share[CONE_RADIAL(k)] = muk;
    share[CONE_PUSH(k)] = 0.0;
    share[CONE_ACROSS(k)] = 0.0;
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
void wbc_rounds_kinetic(const wbc_step_t *p, wbc_geo_t *g)
{
  const int nu = g->nu;
  const int n = p->n;

  if (g->kin_ready == 0)
  {
    wbc_matmul(&p->blas, VIEW(g->full, 1, nu), VIEW(p->M, n, 1), g->fm, n, 1, nu, n, n);
    wbc_matmul(&p->blas, VIEW(g->fm, n, 1), VIEW(g->full, nu, 1), g->kinetic, nu, 1, nu, n, nu);
    for (int j = 0; j < nu; j++)
    {
      const double keep = (p->w_keep * ((j < CONE_FACES) ? g->stance[j / CONE_SOLE_FACES] : 0.0)) * g->part[j];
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

  (void)memset(F, 0, (size_t)2U * (size_t)CONE_ALL * (size_t)nu * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        F[(((6 * k) + i) * nu) + (6 * k) + j] = g->frames[k][(3 * j) + i];
      }
    }
    F[(CONE_PUSH(k) * nu) + CONE_PUSH(k)] = 1.0;
    for (int i = 0; i < CONE_SOLE_FACES; i++)
    {
      N[(((6 * k) + i) * nu) + CONE_PUSH(k)] = 1.0;
    }
  }
  (void)memcpy(&F[CONE_BAND * nu], g->up, (size_t)nu * sizeof(double));
}

/** Check height band and whether active face set or directions changed. */
static int taken_changed(const wbc_step_t *p, const wbc_geo_t *g, wbc_taken_t *s, const double *u, double lo,
                         double hi, int *any_met)
{
  const double ay = wbc_dot(&p->blas, g->up, 1, u, 1, g->nu) - p->g;
  const double past = pymin(pymax(ay, lo), hi) + p->g;
  int          changed = (s->have_prev == 0) ? 1 : 0;

  *any_met = 0;
  s->level[CONE_BAND] += (1.0 - s->met[CONE_BAND]) * (past - s->level[CONE_BAND]);
  s->met[CONE_BAND] = pymax(s->met[CONE_BAND], g->grounded * ((fabs((past - p->g) - ay) > 1e-9) ? 1.0 : 0.0));
  if ((s->met[CONE_BAND] != 0.0) && (s->level[CONE_BAND] != s->plevel12))
  {
    changed = 1;
  }
  for (int i = 0; i < CONE_ALL; i++)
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
static void taken_build_system(const wbc_step_t *p, const wbc_geo_t *g, const wbc_taken_t *s,
                               const double *restrict u0, const double *Gi, const double *N, double *F, double *C,
                               double *GC, double *CG, double *A, double *cu)
{
  const int nu = g->nu;

  for (int k = 0; k < 2; k++)
  {
    F[(CONE_RADIAL(k) * nu) + CONE_RADIAL(k)] = s->dir_r[k][0];
    F[(CONE_RADIAL(k) * nu) + CONE_ACROSS(k)] = s->dir_r[k][1];
    F[(CONE_ACROSS(k) * nu) + CONE_RADIAL(k)] = s->dir_t[k][0];
    F[(CONE_ACROSS(k) * nu) + CONE_ACROSS(k)] = s->dir_t[k][1];
  }
  for (int i = 0; i < CONE_ALL; i++)
  {
    for (int j = 0; j < nu; j++)
    {
      C[(i * nu) + j] = s->met[i] * (F[(i * nu) + j] - (s->share[i] * N[(i * nu) + j]));
    }
  }
  wbc_matmul(&p->blas, VIEW(Gi, nu, 1), VIEW(C, 1, nu), GC, CONE_ALL, 1, nu, nu, CONE_ALL);
  wbc_matmul(&p->blas, VIEW(C, nu, 1), VIEW(Gi, nu, 1), CG, nu, 1, CONE_ALL, nu, nu);
  wbc_matmul(&p->blas, VIEW(CG, nu, 1), VIEW(C, 1, nu), A, CONE_ALL, 1, CONE_ALL, nu, CONE_ALL);
  for (int i = 0; i < CONE_ALL; i++)
  {
    for (int j = 0; j < CONE_ALL; j++)
    {
      A[(i * CONE_ALL) + j] = A[(i * CONE_ALL) + j]
                              + ((i == j) ? ((1.0 - s->met[i]) + (1e-9 * ((i == CONE_BAND) ? 1.0 : 0.0))) : 0.0);
    }
  }
  wbc_matmul(&p->blas, VIEW(C, nu, 1), VIEW(u0, 1, 0), cu, 1, 0, CONE_ALL, nu, 1);
  for (int i = 0; i < CONE_ALL; i++)
  {
    cu[i] = cu[i] - (s->met[i] * s->level[i]);
  }
}

/** Project `u0` onto active cone and height faces in the kinetic metric. */
static int taken_project(const wbc_step_t *p, wbc_geo_t *g, wbc_taken_t *s, const double *restrict u0,
                         double *restrict u, double *work, int *gi_ready)
{
  const int        nu = g->nu;
  double *restrict Gi = work;
  double *restrict F = &Gi[nu * nu];
  double *restrict N = &F[CONE_ALL * nu];
  double *restrict C = &N[CONE_ALL * nu];
  double *restrict GC = &C[CONE_ALL * nu];
  double *restrict CG = &GC[CONE_ALL * nu];
  double *restrict A = &CG[CONE_ALL * nu];
  double *restrict cu = &A[(CONE_ALL * CONE_ALL) + nu];
  double *restrict x = &cu[CONE_ALL];
  double *restrict t = &x[CONE_ALL];
  double *restrict rest = &t[nu];
  int              bad = 0;

  if (*gi_ready == 0)
  {
    wbc_rounds_kinetic(p, g);
    bad = wbc_inv(&p->blas, VIEW(g->kinetic, nu, 1), nu, Gi, rest);
  }
  if ((*gi_ready == 0) && (bad == 0))
  {
    taken_init_fn(g, F, N);
    *gi_ready = 1;
  }
  if (bad == 0)
  {
    taken_build_system(p, g, s, u0, Gi, N, F, C, GC, CG, A, cu);
    bad = wbc_solve(&p->blas, VIEW(A, CONE_ALL, 1), VIEW(cu, 1, 0), CONE_ALL, 1, x, rest);
  }
  if (bad == 0)
  {
    wbc_matmul(&p->blas, VIEW(GC, CONE_ALL, 1), VIEW(x, 1, 0), t, 1, 0, nu, CONE_ALL, 1);
    for (int j = 0; j < nu; j++)
    {
      u[j] = u0[j] - t[j];
    }
  }
  return bad;
}

/** Sole `k`'s cone faces moved on after `faced` (wbc_cone_move.h), and the move told. */
static wbc_cone_move_t taken_cone_sole(const wbc_geo_t *g, const double *u, const double dirs[2][2], int k, int other_new,
                                       int both, double c8, double s8, wbc_taken_t *s, double out[CONE_FACES], double to[CONE_FACES])
{
  const int             r = CONE_RADIAL(k);
  const int             t = CONE_ACROSS(k);
  const double          fx = u[r];
  const double          fy = pymax(u[CONE_PUSH(k)], 0.0);
  const double          fz = u[t];
  const double          fh = sqrt((fx * fx) + (fz * fz));
  const wbc_cone_seen_t seen = {
    .radial_past = out[r] > 0.0,
    .radial_met = s->met[r] != 0.0,
    .across_past = out[t] != 0.0,
    .across_met = s->met[t] != 0.0,
    .far = (both != 0) && ((fh * c8) > (g->mu[k] * fy)),
    .other_new = other_new != 0,
    .cross = wbc_cone_cross(s->dir_r[k], dirs[k]),
  };
  const wbc_cone_move_t move = wbc_cone_move(&seen);
  const bool            opens = wbc_cone_opens(move);

  wbc_cone_laid(move, dirs[k], c8, s8, s->dir_r[k], s->dir_t[k]);
  out[t] = opens ? 1.0 : out[t];
  to[t] = opens ? to[r] : to[t];

  /* A face across the radial just met with no share of its own: square to the push. */
  const bool square = (out[t] > 0.0) && (s->met[t] == 0.0) && (to[t] == 0.0);

  s->dir_t[k][0] = square ? -dirs[k][1] : s->dir_t[k][0];
  s->dir_t[k][1] = square ? dirs[k][0] : s->dir_t[k][1];
  return move;
}

void wbc_rounds_advance(const wbc_step_t *p, const wbc_geo_t *g, const double *u, double rise,
                        const double dirs[2][2], wbc_taken_t *s, double out[CONE_FACES], double to[CONE_FACES])
{
  const double rh = sqrt(0.5);
  const double c8 = sqrt(0.5 + (0.5 * rh));
  const double s8 = sqrt(0.5 - (0.5 * rh));
  const int    both = ((g->stance[0] > 0.0) && (g->stance[1] > 0.0) && (rise > (p->g / 3.0))) ? 1 : 0;
  int          other_new = 0;

  for (int i = 0; i < CONE_FACES; i++)
  {
    if (!wbc_cone_friction(i) && (out[i] > s->met[i]))
    {
      other_new = 1;
    }
  }
  for (int k = 0; k < 2; k++)
  {
    (void)taken_cone_sole(g, u, dirs, k, other_new, both, c8, s8, s, out, to);
  }
  for (int i = 0; i < CONE_FACES; i++)
  {
    s->share[i] += out[i] * (to[i] - s->share[i]);
    s->met[i] = npmax(s->met[i], out[i]);
  }
}

int wbc_rounds_taken(const wbc_step_t *p, wbc_geo_t *g, const double *restrict u0, double lo, double hi,
                     double *restrict at, double *work)
{
  const int        nu = g->nu;
  const bool       shared = (g->stance[0] > 0.0) && (g->stance[1] > 0.0);
  double *restrict u = &work[(nu * nu) + (6 * CONE_ALL * nu) + (CONE_ALL * CONE_ALL)];
  double           out[CONE_FACES];
  double           to[CONE_FACES];
  double           dirs[2][2];
  wbc_taken_t      s;
  int              gi_ready = 0;
  int              bad = 0;
  int              done = 0;

  (void)memset(&s, 0, sizeof(s));

  (void)memcpy(u, u0, (size_t)nu * sizeof(double));
  (void)memcpy(at, u0, (size_t)nu * sizeof(double));
  for (int round = 0; (round < p->rounds) && (bad == 0) && (done == 0); round++)
  {
    int any_met = 0;

    /* what the last round moved, projected; then its faces told and moved on */
    done = (taken_changed(p, g, &s, u, lo, hi, &any_met) == 0) ? 1 : 0;
    if ((done == 0) && (any_met != 0))
    {
      bad = taken_project(p, g, &s, u0, u, work, &gi_ready);
    }
    if ((done == 0) && (bad == 0))
    {
      (void)memcpy(s.pmet, s.met, sizeof(s.pmet));
      (void)memcpy(s.pshare, s.share, sizeof(s.pshare));
      (void)memcpy(s.pdir_r, s.dir_r, sizeof(s.pdir_r));
      (void)memcpy(s.pdir_t, s.dir_t, sizeof(s.pdir_t));
      s.plevel12 = s.level[CONE_BAND];
      s.have_prev = 1;
      wbc_rounds_faced(p, g, u, at, out, to, dirs);
      wbc_rounds_advance(p, g, u, shared ? wbc_dot(&p->blas, g->up, 1, u, 1, nu) : 0.0, dirs, &s, out, to);
    }
  }
  return bad;
}
