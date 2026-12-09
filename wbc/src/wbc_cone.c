/** wbc_cone.c - a standing sole's wrench in its cone, for the step without an active set
    (wbc_wrench.c): clipped a part at a time for its rounds (`wbc_cone_bounded`); striding, met
    a face at a time by the robot's inertia (`wbc_cone_taken`: machine.stack.wrench's `faced` and
    `_taken`). */
#include "wbc.h"
#include "wbc_solve.h"

#include <math.h>
#include <string.h>

#define NU WBC_U

/** A sole's yaw moment's arm, m (`[gait.loop]`, `wbc_model.h`). */
#define YAW_M (wbc_loop[WBC_LOOP_YAW_M])

static double clip(double x, double lo, double hi)
{
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/** x with each standing sole's wrench inside its bounds - pressing, in its round friction cone,
    its centre of pressure in its room, toward its ball or heel as `edge` has it - into at;
    which parts moved into moved. */
void wbc_cone_bounded(const wbc_body_t *b, const wbc_wrench_t *w, const wbc_ask_t *ask,
                      const double stance[2], const double x[NU], double at[NU], double moved[NU])
{
  memcpy(at, x, NU * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    const double *r = b->t[wbc_sole[k]].r, *m = x + 6 * k, *f = x + 6 * k + 3;
    const double  fy = (f[1] > 0.0) ? f[1] : 0.0, e = ask->edge[k], mu = ask->mu[k];
    const double  cap[3] = {w->room[1] * fy, mu * YAW_M * fy, w->room[0] * fy};
    const double  lo0 = -cap[0] * (1.0 - 2.0 * ((e < 0.0) ? -e : 0.0));
    const double  hi0 = cap[0] * (1.0 - 2.0 * ((e > 0.0) ? e : 0.0));
    const double  fh = sqrt(f[0] * f[0] + f[2] * f[2]), mf = mu * fy;
    const double  over = (double)(fh > mf) * (double)(fh > 1e-12);
    const double  sc = 1.0 + over * (mf / (fh + (1.0 - over)) - 1.0);
    double        ml[3], in[6];

    for (int i = 0; i < 3; i++)
    {
      ml[i] = r[i] * m[0] + r[3 + i] * m[1] + r[6 + i] * m[2];
    }
    ml[0] = clip(ml[0], lo0, hi0);
    ml[1] = clip(ml[1], -cap[1], cap[1]);
    ml[2] = clip(ml[2], -cap[2], cap[2]);
    for (int i = 0; i < 3; i++)
    {
      in[i] = r[3 * i] * ml[0] + r[3 * i + 1] * ml[1] + r[3 * i + 2] * ml[2];
    }
    in[3] = f[0] * sc;
    in[4] = fy;
    in[5] = f[2] * sc;
    for (int i = 0; i < 6; i++)
    {
      at[6 * k + i] += stance[k] * (in[i] - x[6 * k + i]);
    }
  }
  for (int c = 0; c < NU; c++)
  {
    moved[c] = (fabs(at[c] - x[c]) > 1e-9) ? 1.0 : 0.0;
  }
}

/** x with each standing sole's wrench in its round friction cone, as `bounded`, into at;
    the faces it is past into past, each one's share of the sole's push into to, and each sole's
    radial friction unit direction into dirs (machine.stack.rounds.faced). */
static void faced(const wbc_body_t *b, const wbc_wrench_t *w, const wbc_ask_t *ask,
                  const double stance[2], const double x[NU], double at[NU], double past[12],
                  double to[12], double dirs[2][2])
{
  memcpy(at, x, NU * sizeof(double));
  for (int k = 0; k < 2; k++)
  {
    const double *r = b->t[wbc_sole[k]].r, *m = x + 6 * k, e = ask->edge[k], mu = ask->mu[k];
    const double  high_m[3] = {w->room[1] * (1.0 - 2.0 * ((e > 0.0) ? e : 0.0)), mu * YAW_M, w->room[0]};
    const double  low_m[3] = {-w->room[1] * (1.0 - 2.0 * ((e < 0.0) ? -e : 0.0)), -mu * YAW_M, -w->room[0]};
    const double  fx = m[3], fy_raw = m[4], fz = m[5];
    const double  fy = (fy_raw > 0.0) ? fy_raw : 0.0;
    const double  fh = sqrt(fx * fx + fz * fz), mf = mu * fy;
    const double  over = (double)(fh > mf) * (double)(fh > 1e-12), safe = fh + (1.0 - over);
    const double  nx = over * (fx / safe), nz = over * (fz / safe), sc = 1.0 + over * (mf / safe - 1.0);
    const double  past_r = stance[k] * (double)(fh - mf > 1e-9) * over;
    double        was_m[3], in_m[3], in[6];

    for (int i = 0; i < 3; i++)
    {
      was_m[i] = r[i] * m[0] + r[3 + i] * m[1] + r[6 + i] * m[2];
    }
    for (int i = 0; i < 3; i++)
    {
      const double lo = low_m[i] * fy, hi = high_m[i] * fy;

      in_m[i] = clip(was_m[i], lo, hi);
      past[6 * k + i] = stance[k] * ((fabs(in_m[i] - was_m[i]) > 1e-9) ? 1.0 : 0.0);
      to[6 * k + i] = (was_m[i] < lo) ? low_m[i] : high_m[i];
    }
    past[6 * k + 3] = past_r;
    past[6 * k + 4] = stance[k] * ((fabs(fy - fy_raw) > 1e-9) ? 1.0 : 0.0);
    past[6 * k + 5] = past_r * (double)(fy <= 1e-12);
    to[6 * k + 3] = mu;
    to[6 * k + 4] = 0.0;
    to[6 * k + 5] = 0.0;
    dirs[k][0] = nx;
    dirs[k][1] = nz;
    for (int i = 0; i < 3; i++)
    {
      in[i] = r[3 * i] * in_m[0] + r[3 * i + 1] * in_m[1] + r[3 * i + 2] * in_m[2];
    }
    in[3] = fx * sc;
    in[4] = fy;
    in[5] = fz * sc;
    for (int i = 0; i < 6; i++)
    {
      at[6 * k + i] += stance[k] * (in[i] - x[6 * k + i]);
    }
  }
}

/** The robot's kinetic energy's metric over the unknowns - full^T M full, udot = full x - and each
    unknown's own weight on its diagonal: w->k's lower half. full = T P + E is not formed: M T
    and M E over what T and E reach, then T^T M T, T^T M E and E^T M E. mbt the pelvis's rows
    of M T. */
static void kinetic(const wbc_body_t *b, wbc_wrench_t *w, const double mbt[6][6], const double own[NU])
{
  const int nled = 12 + w->npassive;
  double    tmt[6][6];

  memcpy(tmt, mbt, sizeof(tmt));
  for (int k = 0; k < nled; k++)
  {
    const int     i = w->led[k];
    const double *m = b->m[i], *t = w->t[i];
    double       *mt = w->mt[i];

    for (int c = 0; c < 6; c++)
    {
      mt[c] = m[c];
    }
    for (int j = 0; j < nled; j++)
    {
      const double mn = m[w->led[j]];

      for (int c = 0; (mn != 0.0) && (c < 6); c++)
      {
        mt[c] += mn * w->t[w->led[j]][c];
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
  /* M E: a dof's row of e reaches few unknowns, a column of M few rows */
  memset(w->me, 0, sizeof(w->me));
  for (int n = 6; n < WBC_N; n++)
  {
    const int r0 = w->reach[n][0], r1 = w->reach[n][1];

    if (r0 >= r1)
    {
      continue;
    }
    for (int i = 0; i < WBC_N; i++)
    {
      const double mn = b->m[i][n];

      if (mn != 0.0)
      {
        for (int c = r0; c < r1; c++)
        {
          w->me[i][c] += mn * w->e[n][c];
        }
      }
    }
  }
  /* T^T M E, the pelvis's rows of M E its own; then (T^T M T) P + T^T M E */
  memcpy(w->tme, w->me, sizeof(w->tme));
  for (int k = 0; k < nled; k++)
  {
    const double *t = w->t[w->led[k]], *me = w->me[w->led[k]];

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
  /* P^T ((T^T M T) P + T^T M E) + (T^T M E)^T P + E^T M E */
  for (int a = 0; a < NU; a++)
  {
    memset(w->k[a], 0, sizeof(w->k[a]));
    w->k[a][a] = own[a] * own[a];
  }
  for (int i = 0; i < 6; i++)
  {
    for (int a = 0; a < NU; a++)
    {
      const double pa = w->p[i][a], ta = w->tme[i][a];

      for (int c = 0; c <= a; c++)
      {
        w->k[a][c] += pa * w->xk[i][c] + ta * w->p[i][c];
      }
    }
  }
  for (int n = 6; n < WBC_N; n++)
  {
    for (int a = w->reach[n][0]; a < w->reach[n][1]; a++)
    {
      const double e = w->e[n][a];

      for (int c = 0; (e != 0.0) && (c <= a); c++)
      {
        w->k[a][c] += e * w->me[n][c];
      }
    }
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
  const double mass = wbc_total_mass, grounded = (stance[0] > stance[1]) ? stance[0] : stance[1];
  const double g = -wbc_gravity[1];
  double       met[13], share[13], rhs[13], lam[13], x[NU], unit[NU], past[12], to[12];
  double       dirs[2][2], dir_r[2][2] = {{0.0}}, dir_t[2][2] = {{0.0}};
  double       level = 0.0, some = 0.0;
  int          have[12], on[13];

  memset(met, 0, sizeof(met));
  memset(share, 0, sizeof(share));
  memset(have, 0, sizeof(have));
  memcpy(x, u0, sizeof(x));
  memcpy(at, u0, sizeof(x));
  for (int round = 0; round < WBC_ROUNDS; round++)
  {
    const double ay = (stance[0] * x[4] + stance[1] * x[10]) / mass - g;
    const double edge = clip(ay, lo, hi) + g;
    const double newly = ((grounded > 0.0) && (fabs(edge - g - ay) > 1e-9)) ? 1.0 - met[12] : 0.0;
    int          n_on = 0;

    level += (1.0 - met[12]) * (edge - level);
    met[12] += newly;
    if ((round > 0) && (some == 0.0) && (newly == 0.0))
    {
      break;                      /* no face met anew: the rounds to come would give the same */
    }
    /* each met face over the soles' unknowns, and the metric's inverse on it: the inverse's
       columns a sole's unknowns have, each solved once */
    for (int j = 0; j < 13; j++)
    {
      const int     k = (j % 12) / 6, i = j % 6;
      const double *r = b->t[wbc_sole[k]].r;
      double       *cf = w->cf[j], *z = w->z[n_on];

      if (met[j] == 0.0)
      {
        continue;
      }
      memset(cf, 0, sizeof(w->cf[j]));
      for (int a = 0; (j < 12) && (i < 3) && (a < 3); a++)
      {
        cf[6 * k + a] = r[3 * a + i];
      }
      if ((j < 12) && (i == 3))
      {
        cf[6 * k + 3] = dir_r[k][0];
        cf[6 * k + 5] = dir_r[k][1];
      }
      else if ((j < 12) && (i == 4))
      {
        cf[6 * k + 4] = 1.0;
      }
      else if ((j < 12) && (i == 5))
      {
        cf[6 * k + 3] = dir_t[k][0];
        cf[6 * k + 5] = dir_t[k][1];
      }
      cf[6 * k + 4] -= (j < 12) ? share[j] : 0.0;
      cf[4] += (j == 12) ? stance[0] / mass : 0.0;
      cf[10] += (j == 12) ? stance[1] / mass : 0.0;
      memset(z, 0, sizeof(w->z[0]));
      rhs[n_on] = (j == 12) ? -level : 0.0;
      for (int c = 0; c < 12; c++)
      {
        const double f = cf[c];

        if ((f != 0.0) && !have[c])
        {
          memset(unit, 0, sizeof(unit));
          unit[c] = 1.0;
          wbc_chol_solve(NU, NU, &w->k[0][0], unit, w->gi[c]);
          have[c] = 1;
        }
        for (int n = 0; (f != 0.0) && (n < NU); n++)
        {
          z[n] += f * w->gi[c][n];
        }
        rhs[n_on] += f * u0[c];
      }
      on[n_on++] = j;
    }
    for (int a = 0; a < n_on; a++)
    {
      for (int c = 0; c <= a; c++)
      {
        double v = ((a == c) && (on[a] == 12)) ? 1e-9 : 0.0;

        for (int n = 0; n < 12; n++)
        {
          v += w->cf[on[a]][n] * w->z[c][n];
        }
        w->s[a][c] = v;
      }
    }
    if ((n_on > 0) && !wbc_cholesky(n_on, 13, &w->s[0][0]))
    {
      break;
    }
    wbc_chol_solve(n_on, 13, &w->s[0][0], rhs, lam);
    for (int n = 0; n < NU; n++)
    {
      double v = u0[n];

      for (int a = 0; a < n_on; a++)
      {
        v -= lam[a] * w->z[a][n];
      }
      x[n] = v;
    }
    faced(b, w, ask, stance, x, at, past, to, dirs);
    some = 0.0;
    const double rh = sqrt(0.5), c8 = sqrt(0.5 + 0.5 * rh), s8 = sqrt(0.5 - 0.5 * rh);
    const int    both = (stance[0] > 0.0) && (stance[1] > 0.0)
                        && ((stance[0] * x[4] + stance[1] * x[10]) / mass > g / 3.0);
    int          other_new = 0;

    for (int j = 0; j < 12; j++)
    {
      if ((j % 6 != 3) && (j % 6 != 5) && (past[j] > met[j]))
      {
        other_new = 1;
      }
    }
    for (int k = 0; k < 2; k++)
    {
      if (past[6 * k + 3] > 0.0)
      {
        if (met[6 * k + 3] == 0.0)
        {
          const double fx = x[6 * k + 3], fy = (x[6 * k + 4] > 0.0) ? x[6 * k + 4] : 0.0, fz = x[6 * k + 5];
          const double fh = sqrt(fx * fx + fz * fz);

          if (both && past[6 * k + 5] == 0.0 && fh * c8 > ask->mu[k] * fy)
          {
            const double nx = dirs[k][0], nz = dirs[k][1];

            dir_r[k][0] = nx * c8 - nz * s8;
            dir_r[k][1] = nx * s8 + nz * c8;
            dir_t[k][0] = nx * c8 + nz * s8;
            dir_t[k][1] = -nx * s8 + nz * c8;
            past[6 * k + 5] = 1.0;
            to[6 * k + 5] = to[6 * k + 3];
          }
          else
          {
            dir_r[k][0] = dirs[k][0];
            dir_r[k][1] = dirs[k][1];
          }
        }
        else if (met[6 * k + 5] == 0.0 && past[6 * k + 5] == 0.0)
        {
          if (other_new)
          {
            if (dir_r[k][0] != dirs[k][0] || dir_r[k][1] != dirs[k][1])
            {
              some += 1.0;
            }
            dir_r[k][0] = dirs[k][0];
            dir_r[k][1] = dirs[k][1];
          }
          else
          {
            const double cross = fabs(dir_r[k][0] * dirs[k][1] - dir_r[k][1] * dirs[k][0]);

            if (cross > 1e-4)
            {
              dir_t[k][0] = dirs[k][0];
              dir_t[k][1] = dirs[k][1];
              past[6 * k + 5] = 1.0;
              to[6 * k + 5] = to[6 * k + 3];
            }
          }
        }
      }
      if (past[6 * k + 5] > 0.0 && met[6 * k + 5] == 0.0 && to[6 * k + 5] == 0.0)
      {
        dir_t[k][0] = -dirs[k][1];
        dir_t[k][1] = dirs[k][0];
      }
    }
    for (int j = 0; j < 12; j++)
    {
      const double add = (past[j] > met[j]) ? (past[j] - met[j]) : 0.0;
      const double prev = share[j];

      share[j] += past[j] * (to[j] - share[j]);
      met[j] = (past[j] > met[j]) ? past[j] : met[j];
      some += add + fabs(share[j] - prev);
    }
  }
}

int wbc_cone_taken(const wbc_body_t *b, wbc_wrench_t *w, const wbc_ask_t *ask, const double stance[2],
                   double lo, double hi, const double mbt[6][6], const double own[NU],
                   const double u0[NU], double at[NU])
{
  if (w->kin_ready == 0)
  {
    kinetic(b, w, mbt, own);
    if (!wbc_cholesky(NU, NU, &w->k[0][0]))
    {
      w->kin_ready = -1;
      return 0;
    }
    memcpy(w->kin_fac, w->k, sizeof(w->kin_fac));
    w->kin_ready = 1;
  }
  else if (w->kin_ready < 0)
  {
    return 0;
  }
  else
  {
    memcpy(w->k, w->kin_fac, sizeof(w->k));
  }
  taken(b, w, ask, stance, lo, hi, u0, at);
  return 1;
}
