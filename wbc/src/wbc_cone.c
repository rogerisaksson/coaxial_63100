/** wbc_cone.c - a standing sole's wrench in its cone, for the step without an active set
    (wbc_wrench.c): clipped a part at a time for its rounds (`wbc_cone_bounded`); striding, met
    a face at a time by the robot's inertia (`wbc_cone_taken`: machine.stack.rounds' `faced` and
    `taken`). */
#include "wbc.h"
#include "wbc_solve.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define NU WBC_U

/** A sole's yaw moment's arm, m (`[gait.loop]`, `wbc_model.h`). */
#define YAW_M (wbc_loop[WBC_LOOP_YAW_M])

typedef struct
{
  double met[13];
  double share[13];
  double rhs[13];
  double lam[13];
  double x[NU];
  double dir_r[2][2];
  double dir_t[2][2];
  double level;
  double some;
  int    have[12];
  int    on[13];
  int    n_on;
} cone_taken_t;

static double clip(double x, double lo, double hi)
{
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/** x with each standing sole's wrench inside its bounds - pressing, in its round friction cone,
    its centre of pressure in its room, toward its ball or heel as `edge` has it - into at;
    which parts moved into moved, one along the floor moving its pair (machine.stack.clipped.bounded). */
void wbc_cone_bounded(const wbc_body_t *b, const wbc_wrench_t *w, const wbc_ask_t *ask,
                      const double stance[2], const double x[NU], double at[NU], double moved[NU])
{ /* measured(FN_AOS): a link's frame is one value (R, p): as a structure of arrays its centre's loop took 48.6 ns for 26.4, its points' 62.6 for 66.1 (30 links, gcc -O3) */
  (void)memcpy(at, x, sizeof(double[NU]));
  for (int k = 0; k < 2; k++)
  {
    const double *r = b->t[wbc_sole[k]].r;
    const double *m = &x[6 * k];
    const double *f = &x[(6 * k) + 3];
    const double  fy = (f[1] > 0.0) ? f[1] : 0.0;
    const double  e = ask->edge[k];
    const double  mu = ask->mu[k];
    const double  cap[3] = {w->room[1] * fy, (mu * YAW_M) * fy, w->room[0] * fy};
    const double  lo0 = (-cap[0]) * (1.0 - (2.0 * ((e < 0.0) ? (-e) : 0.0)));
    const double  hi0 = cap[0] * (1.0 - (2.0 * ((e > 0.0) ? e : 0.0)));
    const double  fh = sqrt((f[0] * f[0]) + (f[2] * f[2]));
    const double  mf = mu * fy;
    const double  over = ((fh > mf) && (fh > 1e-12)) ? 1.0 : 0.0;
    const double  sc = 1.0 + (over * ((mf / (fh + (1.0 - over))) - 1.0));
    double        ml[3];
    double        in[6];

    for (int i = 0; i < 3; i++)
    {
      ml[i] = ((r[i] * m[0]) + (r[3 + i] * m[1])) + (r[6 + i] * m[2]);
    }
    ml[0] = clip(ml[0], lo0, hi0);
    ml[1] = clip(ml[1], -cap[1], cap[1]);
    ml[2] = clip(ml[2], -cap[2], cap[2]);
    for (int i = 0; i < 3; i++)
    {
      in[i] = ((r[3 * i] * ml[0]) + (r[(3 * i) + 1] * ml[1])) + (r[(3 * i) + 2] * ml[2]);
    }
    in[3] = f[0] * sc;
    in[4] = fy;
    in[5] = f[2] * sc;
    for (int i = 0; i < 6; i++)
    {
      at[(6 * k) + i] += stance[k] * (in[i] - x[(6 * k) + i]);
    }
  }
  for (int c = 0; c < NU; c++)
  {
    moved[c] = (fabs(at[c] - x[c]) > 1e-9) ? 1.0 : 0.0;
  }
  for (int c = 0; c < 12; c += 3)
  {
    const double pair = (moved[c] > moved[c + 2]) ? moved[c] : moved[c + 2];

    moved[c] = pair;
    moved[c + 2] = pair;
  }
}

/** x with each standing sole's wrench in its round friction cone, as `bounded`, into at;
    the faces it is past into past, each one's share of the sole's push into to, and each sole's
    radial friction unit direction into dirs (machine.stack.rounds.faced). */
static inline void faced(const wbc_body_t *restrict b, const wbc_wrench_t *restrict w, const wbc_ask_t *restrict ask,
                         const double *restrict stance, const double *restrict x, double *restrict at,
                         double *restrict past, double *restrict to, double dirs[2][2])
{ /* measured(FN_AOS): a link's frame is one value (R, p): as a structure of arrays its centre's loop took 48.6 ns for 26.4, its points' 62.6 for 66.1 (30 links, gcc -O3) */
  (void)memcpy(at, x, sizeof(double[NU]));
  for (int k = 0; k < 2; k++)
  {
    const double *r = b->t[wbc_sole[k]].r;
    const double *m = &x[6 * k];
    const double  e = ask->edge[k];
    const double  mu = ask->mu[k];
    const double  high_m[3] = {w->room[1] * (1.0 - (2.0 * ((e > 0.0) ? e : 0.0))), mu * YAW_M, w->room[0]};
    const double  low_m[3] = {(-w->room[1]) * (1.0 - (2.0 * ((e < 0.0) ? (-e) : 0.0))), -(mu * YAW_M), -w->room[0]};
    const double  fx = m[3];
    const double  fy_raw = m[4];
    const double  fz = m[5];
    const double  fy = (fy_raw > 0.0) ? fy_raw : 0.0;
    const double  fh = sqrt((fx * fx) + (fz * fz));
    const double  mf = mu * fy;
    const double  over = ((fh > mf) && (fh > 1e-12)) ? 1.0 : 0.0;
    const double  safe = fh + (1.0 - over);
    const double  nx = over * (fx / safe);
    const double  nz = over * (fz / safe);
    const double  sc = 1.0 + (over * ((mf / safe) - 1.0));
    const double  past_r = (stance[k] * (((fh - mf) > 1e-9) ? 1.0 : 0.0)) * over;
    double        was_m[3];
    double        in_m[3];
    double        in[6];

    for (int i = 0; i < 3; i++)
    {
      was_m[i] = ((r[i] * m[0]) + (r[3 + i] * m[1])) + (r[6 + i] * m[2]);
    }
    for (int i = 0; i < 3; i++)
    {
      const double lo = low_m[i] * fy;
      const double hi = high_m[i] * fy;

      in_m[i] = clip(was_m[i], lo, hi);
      past[(6 * k) + i] = stance[k] * ((fabs(in_m[i] - was_m[i]) > 1e-9) ? 1.0 : 0.0);
      to[(6 * k) + i] = (was_m[i] < lo) ? low_m[i] : high_m[i];
    }
    past[(6 * k) + 3] = past_r;
    past[(6 * k) + 4] = stance[k] * ((fabs(fy - fy_raw) > 1e-9) ? 1.0 : 0.0);
    past[(6 * k) + 5] = past_r * ((fy <= 1e-12) ? 1.0 : 0.0);
    to[(6 * k) + 3] = mu;
    to[(6 * k) + 4] = 0.0;
    to[(6 * k) + 5] = 0.0;
    dirs[k][0] = nx;
    dirs[k][1] = nz;
    for (int i = 0; i < 3; i++)
    {
      in[i] = ((r[3 * i] * in_m[0]) + (r[(3 * i) + 1] * in_m[1])) + (r[(3 * i) + 2] * in_m[2]);
    }
    in[3] = fx * sc;
    in[4] = fy;
    in[5] = fz * sc;
    for (int i = 0; i < 6; i++)
    {
      at[(6 * k) + i] += stance[k] * (in[i] - x[(6 * k) + i]);
    }
  }
}

/** Compute `tmt = T^T M T` over all led DOFs. */
static void kinetic_tmt(const wbc_body_t *b, wbc_wrench_t *w, const double mbt[6][6], double tmt[6][6])
{
  const int nled = 12 + w->npassive;

  (void)memcpy(tmt, mbt, sizeof(double) * 36U);
  for (int k = 0; k < nled; k++)
  {
    const int     i = w->led[k];
    const double *m = b->m[i];
    const double *t = w->t[i];
    double       *mt = w->mt[i];

    for (int c = 0; c < 6; c++)
    {
      mt[c] = m[c];
    }
    for (int j = 0; j < nled; j++)
    {
      const double mn = m[w->led[j]];

      if (mn != 0.0)
      {
        for (int c = 0; c < 6; c++)
        {
          mt[c] += mn * w->t[w->led[j]][c];
        }
      }
    }
    for (int a = 0; a < 6; a++)
    {
      for (int c = 0; c < 6; c++)
      {
        tmt[a][c] += t[a] * mt[c];
      }
    }
  }
}

/** `f` times `x` added to `y`, its places from `from` to `to`. */
static inline void added(double f, const double *restrict x, double *restrict y, int from, int to)
{
  for (int c = from; c < to; c++)
  {
    y[c] += f * x[c];
  }
}

/** Compute `w->me = M E`, `w->tme = T^T M E`, and `w->xk = (T^T M T) P + T^T M E`. */
static void kinetic_me(const wbc_body_t *b, wbc_wrench_t *w, const double tmt[6][6])
{
  const int nled = 12 + w->npassive;

  (void)memset(w->me, 0, sizeof(w->me));
  for (int n = 6; n < WBC_N; n++)
  {
    const int r0 = w->reach[n][0];
    const int r1 = w->reach[n][1];

    if (r0 < r1)
    {
      for (int i = 0; i < WBC_N; i++)
      {
        const double mn = b->m[i][n];

        if (mn != 0.0)
        {
          added(mn, w->e[n], w->me[i], r0, r1);
        }
      }
    }
  }
  (void)memcpy(w->tme, w->me, sizeof(w->tme));
  for (int k = 0; k < nled; k++)
  {
    const double *t = w->t[w->led[k]];
    const double *me = w->me[w->led[k]];

    for (int c = 0; c < NU; c++)
    {
      const double v = me[c];

      if (v != 0.0)
      {
        for (int a = 0; a < 6; a++)
        {
          w->tme[a][c] += t[a] * v;
        }
      }
    }
  }
  for (int a = 0; a < 6; a++)
  {
    for (int c = 0; c < NU; c++)
    {
      double v = w->tme[a][c];

      for (int i = 0; i < 6; i++)
      {
        v += tmt[a][i] * w->p[i][c];
      }
      w->xk[a][c] = v;
    }
  }
}

/** Assemble symmetric lower triangle `w->k` from `tme`, `xk`, `e`, `me`, and `own`. */
static void kinetic_assemble(wbc_wrench_t *w, const double own[NU])
{
  for (int a = 0; a < NU; a++)
  {
    (void)memset(w->k[a], 0, sizeof(w->k[a]));
    w->k[a][a] = own[a] * own[a];
  }
  for (int i = 0; i < 6; i++)
  {
    for (int a = 0; a < NU; a++)
    {
      const double pa = w->p[i][a];
      const double ta = w->tme[i][a];

      for (int c = 0; c <= a; c++)
      {
        w->k[a][c] += (pa * w->xk[i][c]) + (ta * w->p[i][c]);
      }
    }
  }
  for (int n = 6; n < WBC_N; n++)
  {
    for (int a = w->reach[n][0]; a < w->reach[n][1]; a++)
    {
      const double e = w->e[n][a];

      if (e != 0.0)
      {
        for (int c = 0; c <= a; c++)
        {
          w->k[a][c] += e * w->me[n][c];
        }
      }
    }
  }
}

/** The robot's kinetic energy's metric over the unknowns - full^T M full, udot = full x - and each
    unknown's own weight on its diagonal: w->k's lower half. full = T P + E is not formed: M T
    and M E over what T and E reach, then T^T M T, T^T M E and E^T M E. mbt the pelvis's rows
    of M T. */
static void kinetic(const wbc_body_t *b, wbc_wrench_t *w, const double mbt[6][6], const double own[NU])
{
  double tmt[6][6];

  kinetic_tmt(b, w, mbt, tmt);
  kinetic_me(b, w, tmt);
  kinetic_assemble(w, own);
}

/** Build active face constraint row `w->cf[j]` from sole axes and friction directions. */
static void taken_face_cf(const wbc_body_t *b, wbc_wrench_t *w, const double stance[2], const cone_taken_t *s, int j)
{
  const double  mass = wbc_total_mass;
  const int     k = (j % 12) / 6;
  const int     i = j % 6;
  const double *r = b->t[wbc_sole[k]].r;
  double       *cf = w->cf[j];

  (void)memset(cf, 0, sizeof(w->cf[j]));
  if (j < 12)
  {
    if (i < 3)
    {
      for (int a = 0; a < 3; a++)
      {
        cf[(6 * k) + a] = r[(3 * a) + i];
      }
    }
    else if (i == 3)
    {
      cf[(6 * k) + 3] = s->dir_r[k][0];
      cf[(6 * k) + 5] = s->dir_r[k][1];
    }
    else if (i == 4)
    {
      cf[(6 * k) + 4] = 1.0;
    }
    else
    {
      cf[(6 * k) + 3] = s->dir_t[k][0];
      cf[(6 * k) + 5] = s->dir_t[k][1];
    }
    cf[(6 * k) + 4] -= s->share[j];
  }
  else
  {
    cf[4] += stance[0] / mass;
    cf[10] += stance[1] / mass;
  }
}

/** Column `c` of the metric's inverse, solved for where it is not had yet. */
static inline const double *taken_column(wbc_wrench_t *w, cone_taken_t *s, int c)
{
  if (s->have[c] == 0)
  {
    double unit[NU];

    (void)memset(unit, 0, sizeof(unit));
    unit[c] = 1.0;
    wbc_chol_solve(NU, NU, &w->k[0][0], unit, w->gi[c]);
    s->have[c] = 1;
  }
  return w->gi[c];
}

/** Gather active constraint rows, cache metric inverse columns, and assemble `w->s`. */
static void taken_build_rows(const wbc_body_t *b, wbc_wrench_t *w, const double stance[2], const double u0[NU],
                             cone_taken_t *s)
{
  s->n_on = 0;
  for (int j = 0; j < 13; j++)
  {
    if (s->met[j] != 0.0)
    {
      double *cf = w->cf[j];
      double *z = w->z[s->n_on];

      taken_face_cf(b, w, stance, s, j);
      (void)memset(z, 0, sizeof(w->z[0]));
      s->rhs[s->n_on] = (j == 12) ? (-s->level) : 0.0;
      for (int c = 0; c < 12; c++)
      {
        const double f = cf[c];

        if (f != 0.0)
        {
          added(f, taken_column(w, s, c), z, 0, NU);
        }
        s->rhs[s->n_on] += f * u0[c];
      }
      s->on[s->n_on] = j;
      s->n_on++;
    }
  }
  for (int a = 0; a < s->n_on; a++)
  {
    for (int c = 0; c <= a; c++)
    {
      double v = ((a == c) && (s->on[a] == 12)) ? 1e-9 : 0.0;

      for (int n = 0; n < 12; n++)
      {
        v += w->cf[s->on[a]][n] * w->z[c][n];
      }
      w->s[a][c] = v;
    }
  }
}

/** Factor and solve the active-face system into `s->x`; return 0 if Cholesky fails. */
static int taken_solve_step(wbc_wrench_t *w, const double u0[NU], cone_taken_t *s)
{
  int ok = 1;

  if ((s->n_on > 0) && (wbc_cholesky(s->n_on, 13, &w->s[0][0]) == 0))
  {
    ok = 0;
  }
  else
  {
    wbc_chol_solve(s->n_on, 13, &w->s[0][0], s->rhs, s->lam);
    for (int n = 0; n < NU; n++)
    {
      double v = u0[n];

      for (int a = 0; a < s->n_on; a++)
      {
        v -= s->lam[a] * w->z[a][n];
      }
      s->x[n] = v;
    }
  }
  return ok;
}

/** Set initial radial/tangent cone face directions for sole `k` on first radial contact. */
static void taken_cone_fresh(const wbc_ask_t *ask, const double dirs[2][2], int k, int both, double c8, double s8,
                             cone_taken_t *s, double past[12], double to[12])
{
  const double fx = s->x[(6 * k) + 3];
  const double fy = (s->x[(6 * k) + 4] > 0.0) ? s->x[(6 * k) + 4] : 0.0;
  const double fz = s->x[(6 * k) + 5];
  const double fh = sqrt((fx * fx) + (fz * fz));

  if ((both != 0) && (past[(6 * k) + 5] == 0.0) && ((fh * c8) > (ask->mu[k] * fy)))
  {
    const double nx = dirs[k][0];
    const double nz = dirs[k][1];

    s->dir_r[k][0] = (nx * c8) - (nz * s8);
    s->dir_r[k][1] = (nx * s8) + (nz * c8);
    s->dir_t[k][0] = (nx * c8) + (nz * s8);
    s->dir_t[k][1] = ((-nx) * s8) + (nz * c8);
    past[(6 * k) + 5] = 1.0;
    to[(6 * k) + 5] = to[(6 * k) + 3];
  }
  else
  {
    s->dir_r[k][0] = dirs[k][0];
    s->dir_r[k][1] = dirs[k][1];
  }
}

/** Update radial and tangent friction directions for sole `k` after `faced`. */
static void taken_cone_sole(const wbc_ask_t *ask, const double dirs[2][2], int k, int other_new, int both, double c8,
                            double s8, cone_taken_t *s, double past[12], double to[12])
{
  if (past[(6 * k) + 3] > 0.0)
  {
    if (s->met[(6 * k) + 3] == 0.0)
    {
      taken_cone_fresh(ask, dirs, k, both, c8, s8, s, past, to);
    }
    else if ((s->met[(6 * k) + 5] == 0.0) && (past[(6 * k) + 5] == 0.0))
    {
      if (other_new != 0)
      {
        if ((s->dir_r[k][0] != dirs[k][0]) || (s->dir_r[k][1] != dirs[k][1]))
        {
          s->some += 1.0;
        }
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
          past[(6 * k) + 5] = 1.0;
          to[(6 * k) + 5] = to[(6 * k) + 3];
        }
      }
    }
    else
    {
      /* radial direction set and tangent inactive or handled */
    }
  }
  if ((past[(6 * k) + 5] > 0.0) && (s->met[(6 * k) + 5] == 0.0) && (to[(6 * k) + 5] == 0.0))
  {
    s->dir_t[k][0] = -dirs[k][1];
    s->dir_t[k][1] = dirs[k][0];
  }
}

/** Update cone directions, shares, and active face flags after `faced`. */
static inline void taken_advance(const wbc_ask_t *restrict ask, const double *restrict stance,
                                 const double dirs[2][2], cone_taken_t *restrict s, double *restrict past,
                                 double *restrict to)
{
  const double mass = wbc_total_mass;
  const double g = -wbc_gravity[1];
  const double rh = sqrt(0.5);
  const double c8 = sqrt(0.5 + (0.5 * rh));
  const double s8 = sqrt(0.5 - (0.5 * rh));
  const int    both = ((stance[0] > 0.0) && (stance[1] > 0.0)
                       && ((((stance[0] * s->x[4]) + (stance[1] * s->x[10])) / mass) > (g / 3.0))) ? 1 : 0;
  int          other_new = 0;

  s->some = 0.0;
  for (int j = 0; j < 12; j++)
  {
    if (((j % 6) != 3) && ((j % 6) != 5) && (past[j] > s->met[j]))
    {
      other_new = 1;
    }
  }
  for (int k = 0; k < 2; k++)
  {
    taken_cone_sole(ask, dirs, k, other_new, both, c8, s8, s, past, to);
  }
  for (int j = 0; j < 12; j++)
  {
    const double add = (past[j] > s->met[j]) ? (past[j] - s->met[j]) : 0.0;
    const double prev = s->share[j];

    s->share[j] += past[j] * (to[j] - s->share[j]);
    s->met[j] = (past[j] > s->met[j]) ? past[j] : s->met[j];
    s->some += add + fabs(s->share[j] - prev);
  }
}

/** Striding, what the floor cannot give the robot's inertia takes: u0, the rows' answer with the
    floor unbounded, brought to the faces its soles' wrenches are past by the least change
    in the metric w->k holds factored - a face a part of a sole's wrench, about its own axes, less
    its share of the sole's push; the robot's height's band decided before the faces, and giving
    where a cone and it cannot both be met. Into at (machine.stack.wrench._taken). */
static void taken(const wbc_body_t *b, wbc_wrench_t *w, const wbc_ask_t *ask, const double stance[2],
                  double lo, double hi, const double u0[NU], double at[NU])
{
  const double mass = wbc_total_mass;
  const double grounded = (stance[0] > stance[1]) ? stance[0] : stance[1];
  const double g = -wbc_gravity[1];
  cone_taken_t s;
  double       past[12];
  double       to[12];
  double       dirs[2][2];
  int          done = 0;

  (void)memset(&s, 0, sizeof(s));
  (void)memcpy(s.x, u0, sizeof(s.x));
  (void)memcpy(at, u0, sizeof(s.x));
  for (int round = 0; (round < WBC_ROUNDS) && (done == 0); round++)
  {
    const double ay = (((stance[0] * s.x[4]) + (stance[1] * s.x[10])) / mass) - g;
    const double edge = clip(ay, lo, hi) + g;
    const double newly = ((grounded > 0.0) && (fabs((edge - g) - ay) > 1e-9)) ? (1.0 - s.met[12]) : 0.0;

    s.level += (1.0 - s.met[12]) * (edge - s.level);
    s.met[12] += newly;
    if ((round > 0) && (s.some == 0.0) && (newly == 0.0))
    {
      done = 1;
    }
    else
    {
      taken_build_rows(b, w, stance, u0, &s);
      if (taken_solve_step(w, u0, &s) == 0)
      {
        done = 1;
      }
      else
      {
        faced(b, w, ask, stance, s.x, at, past, to, dirs);
        taken_advance(ask, stance, dirs, &s, past, to);
      }
    }
  }
}

int wbc_cone_taken(const wbc_body_t *b, wbc_wrench_t *w, const wbc_ask_t *ask, const double stance[2],
                   double lo, double hi, const double mbt[6][6], const double own[NU],
                   const double u0[NU], double at[NU])
{
  int ok = 1;

  if (w->kin_ready == 0)
  {
    kinetic(b, w, mbt, own);
    if (wbc_cholesky(NU, NU, &w->k[0][0]) == 0)
    {
      w->kin_ready = -1;
      ok = 0;
    }
    else
    {
      (void)memcpy(w->kin_fac, w->k, sizeof(w->kin_fac));
      w->kin_ready = 1;
    }
  }
  else if (w->kin_ready < 0)
  {
    ok = 0;
  }
  else
  {
    (void)memcpy(w->k, w->kin_fac, sizeof(w->k));
  }
  if (ok != 0)
  {
    taken(b, w, ask, stance, lo, hi, u0, at);
  }
  return ok;
}

/** Precompute CoM-null sole metric columns `w->gi[0..11]` and `u0_g` (`wbc_cone_taken_com`). */
static int taken_com_gi(wbc_wrench_t *w, const double stance[2], const double u0[NU], const double u1[NU],
                        double u0_g[NU])
{
  const double sc0 = stance[0] / wbc_total_mass;
  const double sc1 = stance[1] / wbc_total_mass;
  double       s_sc[3][3];
  double       rhs0[3];
  double       lam[3];
  double       du0[NU];
  int          ok;

  for (int c = 0; c < 12; c++)
  {
    (void)memset(w->eq_row, 0, sizeof(w->eq_row));
    w->eq_row[c] = 1.0;
    wbc_chol_solve(NU, NU, &w->k[0][0], w->eq_row, w->gi[c]);
  }
  for (int a = 0; a < 3; a++)
  {
    for (int n = 0; n < NU; n++)
    {
      w->wc[a][n] = (sc0 * w->gi[3 + a][n]) + (sc1 * w->gi[9 + a][n]);
    }
  }
  for (int n = 0; n < NU; n++)
  {
    du0[n] = u0[n] - u1[n];
  }
  for (int a = 0; a < 3; a++)
  {
    for (int b = 0; b < 3; b++)
    {
      s_sc[a][b] = (sc0 * w->wc[b][3 + a]) + (sc1 * w->wc[b][9 + a]);
    }
    rhs0[a] = (sc0 * du0[3 + a]) + (sc1 * du0[9 + a]);
  }
  ok = wbc_cholesky(3, 3, &s_sc[0][0]);
  if (ok != 0)
  {
    wbc_chol_solve(3, 3, &s_sc[0][0], rhs0, lam);
    for (int n = 0; n < NU; n++)
    {
      const double wlam = ((w->wc[0][n] * lam[0]) + (w->wc[1][n] * lam[1])) + (w->wc[2][n] * lam[2]);

      u0_g[n] = u1[n] + (du0[n] - wlam);
    }
    for (int c = 0; c < 12; c++)
    {
      const double rc[3] = {w->wc[0][c], w->wc[1][c], w->wc[2][c]};

      wbc_chol_solve(3, 3, &s_sc[0][0], rc, lam);
      for (int n = 0; n < NU; n++)
      {
        w->gi[c][n] -= ((w->wc[0][n] * lam[0]) + (w->wc[1][n] * lam[1])) + (w->wc[2][n] * lam[2]);
      }
    }
  }
  return ok;
}

/** Gather active sole faces into `w->s` in CoM-null inverse metric `w->gi` (`wbc_cone_taken_com`). */
static void taken_com_rows(const wbc_body_t *b, wbc_wrench_t *w, const double stance[2], const double u0_g[NU],
                           cone_taken_t *s)
{
  s->n_on = 0;
  for (int j = 0; j < 12; j++)
  {
    if (s->met[j] != 0.0)
    {
      double *cf = w->cf[j];
      double *z = w->z[s->n_on];

      taken_face_cf(b, w, stance, s, j);
      (void)memset(z, 0, sizeof(w->z[0]));
      s->rhs[s->n_on] = 0.0;
      for (int c = 0; c < 12; c++)
      {
        const double f = cf[c];

        if (f != 0.0)
        {
          added(f, w->gi[c], z, 0, NU);
        }
        s->rhs[s->n_on] += f * u0_g[c];
      }
      s->on[s->n_on] = j;
      s->n_on++;
    }
  }
  for (int a = 0; a < s->n_on; a++)
  {
    for (int c = 0; c <= a; c++)
    {
      double v = (a == c) ? WBC_COM_GIVE : 0.0;

      for (int n = 0; n < 12; n++)
      {
        v += w->cf[s->on[a]][n] * w->z[c][n];
      }
      w->s[a][c] = v;
    }
  }
}

/** Run striding face projection rounds holding 3D CoM acceleration `ac`. */
static int taken_com_run(const wbc_body_t *b, wbc_wrench_t *w, const wbc_ask_t *ask, const double stance[2],
                         const double ac[3], const double u0[NU], const double u1[NU], double at[NU])
{
  cone_taken_t s;
  double       u0_g[NU];
  double       past[12];
  double       to[12];
  double       dirs[2][2];
  int          ok;

  (void)ac;
  (void)memset(&s, 0, sizeof(s));
  ok = taken_com_gi(w, stance, u0, u1, u0_g);
  for (int round = 0; (round < WBC_ROUNDS) && (ok != 0); round++)
  {
    taken_com_rows(b, w, stance, u0_g, &s);
    ok = taken_solve_step(w, u0_g, &s);
    if (ok != 0)
    {
      faced(b, w, ask, stance, s.x, at, past, to, dirs);
      taken_advance(ask, stance, dirs, &s, past, to);
    }
  }
  if (ok != 0)
  {
    taken_com_rows(b, w, stance, u0_g, &s);
    ok = taken_solve_step(w, u0_g, &s);
  }
  if (ok != 0)
  {
    const double alpha = wbc_cone_alpha(ask, stance, u1, s.x);

    (void)memcpy(at, s.x, sizeof(s.x));
    if (alpha < 1.0)
    {
      for (int k = 0; k < 2; k++)
      {
        const int on = (stance[k] > 0.0) ? 1 : 0;

        for (int i = 0; i < 3; i++)
        {
          const int idx = (6 * k) + 3 + i;

          at[idx] = (on != 0) ? (u1[idx] + (alpha * (at[idx] - u1[idx]))) : at[idx];
        }
      }
    }
    wbc_cone_moments(b, w, ask, stance, at);
  }
  return ok;
}

int wbc_cone_taken_com(const wbc_body_t *b, wbc_wrench_t *w, const wbc_ask_t *ask, const double stance[2],
                       const double ac[3], const double mbt[6][6], const double own[NU],
                       const double u0[NU], const double u1[NU], double at[NU])
{
  int ok = 1;

  if (w->kin_ready == 0)
  {
    kinetic(b, w, mbt, own);
    if (wbc_cholesky(NU, NU, &w->k[0][0]) == 0)
    {
      w->kin_ready = -1;
      ok = 0;
    }
    else
    {
      (void)memcpy(w->kin_fac, w->k, sizeof(w->kin_fac));
      w->kin_ready = 1;
    }
  }
  else if (w->kin_ready < 0)
  {
    ok = 0;
  }
  else
  {
    (void)memcpy(w->k, w->kin_fac, sizeof(w->k));
  }
  if (ok != 0)
  {
    ok = taken_com_run(b, w, ask, stance, ac, u0, u1, at);
  }
  return ok;
}
