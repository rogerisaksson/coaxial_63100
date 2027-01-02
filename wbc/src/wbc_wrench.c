/** wbc_wrench.c - the board's whole-body step without an active set: machine/stack/clipped.py, row for row.

    WBC_U unknowns: six a sole - the wrench it takes of the floor where it stands (m, f; world,
    about its middle), its own acceleration where it does not - and the robot's upper body's drives'
    accelerations. Every acceleration follows from them and the pelvis's six, udot = T base +
    E x + t0: a leg through its sole's damped inverse, the pelvis by the six base rows of the
    robot's dynamics. One weighted least squares on the normal equations finds x, WBC_ROUNDS times,
    each wrench clipped into its sole's bounds and what was clipped pinned for the next. Striding,
    what the floor cannot give is not traded among the rows again: the robot's inertia takes it
    (wbc_cone.c). An ask the drives cannot carry is shrunk as one toward nothing asked - the same
    rows solved again with every acceleration 0 and the robot's weight borne - as far as brings
    every torque within its clamp (wbc_shrunk.c). No iteration but those rounds
    (docs/findings/wrench.md). */
#include "wbc.h"
#include "wbc_solve.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

#define NU    WBC_U
#define UPPER (WBC_DRIVEN - 12)
#define G     WBC_GRAVITY

/** machine/stack/wrench.py's compiled `[gait.loop]` entries (`wbc_model.h`, `wbc_loop`). */
#define W_COM     (wbc_loop[WBC_LOOP_W_COM])
#define W_TURN    (wbc_loop[WBC_LOOP_W_TURN])
#define W_SWING   (wbc_loop[WBC_LOOP_W_SWING])
#define W_KNEE    (wbc_loop[WBC_LOOP_W_KNEE])
#define W_POSTURE (wbc_loop[WBC_LOOP_W_POSTURE])
#define W_STILL (wbc_loop[WBC_LOOP_W_STILL])
#define W_HEIGHT  (wbc_loop[WBC_LOOP_W_HEIGHT])
#define W_MOMENT  (wbc_loop[WBC_LOOP_W_MOMENT])
#define W_FOLD    (wbc_loop[WBC_LOOP_W_FOLD])
#define W_STOP    (wbc_loop[WBC_LOOP_W_STOP])
#define W_PART    (wbc_loop[WBC_LOOP_W_PART])
#define W_AIR     (wbc_loop[WBC_LOOP_W_AIR])
#define W_PIN     (wbc_loop[WBC_LOOP_W_PIN])
#define W_KEEP    (wbc_loop[WBC_LOOP_W_KEEP])

static double clip(double x, double lo, double hi)
{
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/** A row over the unknowns, = c, weighed, onto the normal equations: their lower half, which
    is all a Cholesky reads; = none with nothing asked, onto the second right-hand side. */
static void lay(wbc_wrench_t *restrict w, const double *restrict r, double c, double none, double weight)
{
  const double ww = weight * weight;
  const int    rows = (ww != 0.0) ? NU : 0;

  for (int i = 0; i < rows; i++)
  {
    const double ri = ww * r[i];

    w->g[i] += ri * c;
    w->gn[i] += ri * none;
    if (ri != 0.0)
    {
      for (int j = 0; j <= i; j++)
      {
        w->h[i][j] += ri * r[j];
      }
    }
  }
}

/** A row over the robot's accelerations, r, as a row over the unknowns, and what is left of it:
    udot = T (P x + p0) + E x + t0. */
static double over(const wbc_wrench_t *w, const double r[WBC_N], double row[NU])
{
  double rt[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double rest = 0.0;

  (void)memset(row, 0, sizeof(w->gk));
  for (int n = 0; n < WBC_N; n++)
  {
    const double rn = r[n];

    rest += rn * w->t0[n];
    if (rn != 0.0)
    {
      for (int i = 0; i < 6; i++)
      {
        rt[i] += rn * w->t[n][i];
      }
      for (int c = w->reach[n][0]; c < w->reach[n][1]; c++)
      {
        row[c] += rn * w->e[n][c];
      }
    }
  }
  for (int i = 0; i < 6; i++)
  {
    rest += rt[i] * w->p0[i];
    if (rt[i] != 0.0)
    {
      for (int c = 0; c < NU; c++)
      {
        row[c] += rt[i] * w->p[i][c];
      }
    }
  }
  return rest;
}

/** Pin clipped forces and moments into `w->k`, `w->gk`, and solve for `x`. */
static int solve_pinned(wbc_wrench_t *restrict w, const double *restrict g, const double *restrict part,
                        const double *restrict pinned, const double *restrict at, double *restrict x)
{
  double hard[NU];
  double held = 0.0;
  int    ok;

  (void)memcpy(w->k, w->h, sizeof(w->k));
  (void)memcpy(w->gk, g, sizeof(w->gk));
  /* a clipped force is held by a row, a clipped moment is its value and the rest solved
     round it (machine/stack/clipped.py) */
  for (int c = 0; c < NU; c++)
  {
    const double pw = (W_PIN * pinned[c]) * part[c] * (((c < 12) && ((c % 6) < 3)) ? 0.0 : 1.0);

    hard[c] = pinned[c] * (((c < 12) && ((c % 6) < 3)) ? 1.0 : 0.0);
    held += hard[c];
    w->k[c][c] += pw * pw;
    w->gk[c] += (pw * pw) * at[c];
  }
  if (held > 0.0)
  {
    for (int i = 0; i < NU; i++)
    {
      for (int j = i + 1; j < NU; j++)
      {
        w->k[i][j] = w->k[j][i];
      }
    }
    for (int i = 0; i < NU; i++)
    {
      double moved_to = 0.0;

      for (int j = 0; j < NU; j++)
      {
        moved_to += (w->k[i][j] * hard[j]) * at[j];
      }
      w->gk[i] = ((1.0 - hard[i]) * (w->gk[i] - moved_to)) + (hard[i] * at[i]);
    }
    for (int i = 0; i < NU; i++)
    {
      for (int j = 0; j < NU; j++)
      {
        w->k[i][j] = (((1.0 - hard[i]) * (1.0 - hard[j])) * w->k[i][j]) + ((i == j) ? hard[i] : 0.0);
      }
    }
  }
  ok = wbc_cholesky(NU, NU, &w->k[0][0]);
  if (ok != 0)
  {
    wbc_chol_solve(NU, NU, &w->k[0][0], w->gk, x);
  }
  return ok;
}

/** Advance `x` along K^-1 of the height row so total vertical force hits `edge`. */
static void solve_height(const wbc_wrench_t *restrict w, const double *restrict stance, double mass, double edge,
                         double *restrict x)
{
  double row[NU];
  double way[NU];
  double step;

  /* the robot's height at its band's edge met: x along K^-1 of its row, as far as that takes */
  (void)memset(row, 0, sizeof(row));
  row[4] = stance[0] / mass;
  row[10] = stance[1] / mass;
  wbc_chol_solve(NU, NU, &w->k[0][0], row, way);
  step = (edge - (row[4] * x[4]) - (row[10] * x[10])) / ((row[4] * way[4]) + (row[10] * way[10]));
  for (int c = 0; c < NU; c++)
  {
    x[c] += step * way[c];
  }
}

/** Two standing soles' wrenches in `x` the least, weighed by `part`, that bring the force and the moment they bring:
    the rows tell them 1e-15 of their most apart (machine/stack/clipped.py, `shared`). */
void wbc_wrench_shared(const wbc_wrench_t *w, const double stance[2], const double part[NU], double x[NU])
{
  double       far[3];
  double       turn[3];
  double       gap[3];
  double       apart[3];
  double       moment[3];
  double       arm2 = 0.0;
  const double m2 = part[0] * part[0];
  const double f2 = part[3] * part[3];

  if ((stance[0] * stance[1]) > 0.0)
  {
    for (int i = 0; i < 3; i++)
    {
      far[i] = w->sole_p[0][i] - w->sole_p[1][i];
      gap[i] = x[3 + i] - x[9 + i];
      arm2 += far[i] * far[i];
    }
    for (int i = 0; i < 3; i++)
    {
      const int j = (i + 1) % 3;
      const int k = (i + 2) % 3;

      turn[i] = (x[i] + x[6 + i]) + (0.5 * ((far[j] * gap[k]) - (far[k] * gap[j])));
    }
    for (int i = 0; i < 3; i++)
    {
      const int j = (i + 1) % 3;
      const int k = (i + 2) % 3;

      /* the least of f2 (|f + d|^2 + |f - d|^2) + m2 |turn - far x d|^2 / 2: d lies across far */
      apart[i] = (-m2 / ((4.0 * f2) + (m2 * arm2))) * ((far[j] * turn[k]) - (far[k] * turn[j]));
    }
    for (int i = 0; i < 3; i++)
    {
      const int    j = (i + 1) % 3;
      const int    k = (i + 2) % 3;
      const double force = x[3 + i] + x[9 + i];

      moment[i] = 0.5 * (turn[i] - ((far[j] * apart[k]) - (far[k] * apart[j])));
      x[3 + i] = (0.5 * force) + apart[i];
      x[9 + i] = (0.5 * force) - apart[i];
    }
    for (int i = 0; i < 3; i++)
    {
      x[i] = moment[i];
      x[6 + i] = moment[i];
    }
  }
}

/** Run one clipping/height-band round; update `pinned`, `at`, `band`, `edge`, `bent`, `rounds`, and `*ok`. */
static int solve_round(wbc_body_t *restrict b, wbc_wrench_t *restrict w, const wbc_ask_t *restrict ask,
                       const double *restrict stance, double grounded, double lo, double hi,
                       const double *restrict g, const double *restrict part, double *restrict pinned,
                       double *restrict u0, double *restrict at, double *restrict band, double *restrict edge,
                       int round, int *restrict rounds, double *restrict bent, int *restrict ok)
{
  const double mass = wbc_total_mass;
  double       x[NU];
  double       moved[NU];
  double       clipped = 0.0;

  if (round == 0)
  {
    (void)memcpy(w->k, w->h_fac, sizeof(w->k));
    wbc_chol_solve(NU, NU, &w->k[0][0], g, x);
    wbc_wrench_shared(w, stance, part, x);
    (void)memcpy(u0, x, sizeof(w->gk));  /* the rows' answer, the floor unbounded */
  }
  else
  {
    *ok = solve_pinned(w, g, part, pinned, at, x);
  }
  const bool solved = *ok != 0;

  if (solved && (*band > 0.0))
  {
    solve_height(w, stance, mass, *edge, x);
  }
  if (solved)
  {
    const double ay = (((stance[0] * x[4]) + (stance[1] * x[10])) / mass) - G;
    const double past = clip(ay, lo, hi) + G;

    *edge += (1.0 - (*band)) * (past - (*edge));
    *band = ((grounded > 0.0) && (fabs((past - G) - ay) > 1e-9)) ? 1.0 : (*band);
    wbc_cone_bounded(b, w, ask, stance, x, at, moved);
    for (int c = 0; c < NU; c++)
    {
      pinned[c] = (moved[c] > pinned[c]) ? moved[c] : pinned[c];
      clipped += pinned[c];
    }
  }
  /* an answer past the robot's height's band after the rounds is held to its edge
   * (machine/stack/wrench.py) */
  const double ay = (((stance[0] * at[4]) + (stance[1] * at[10])) / mass) - G;
  const bool   last = (round == ((*rounds) - 1)) && ((*rounds) < (WBC_ROUNDS + WBC_PAST));

  if (solved && last && (ask->strides == 0.0) && (grounded > 0.0) && (fabs(clip(ay, lo, hi) - ay) > 1e-9))
  {
    *band = 1.0;
    *edge = clip(ay, lo, hi) + G;
    *rounds += 1;
  }
  *bent = solved ? (clipped + (*band)) : (*bent);
  /* nothing clipped: the rounds to come would solve the same; striding whole, their answer is not the robot's own */
  return (solved && (((*bent) == 0.0) || (ask->strides >= 1.0))) ? 1 : 0;
}

/** The unknowns for the rows' right-hand side g, the robot's height's band lo to hi: WBC_ROUNDS
    solves, the clipped parts pinned, its height held to its band's edge once past;
    striding, what the floor cannot give the robot's inertia takes. 0 where a solve has no factor. */
static int solved(wbc_body_t *restrict b, wbc_wrench_t *restrict w, const wbc_ask_t *restrict ask,
                  const double *restrict stance, double grounded, double lo, double hi, const double *restrict g,
                  const double *restrict part, const double *restrict own, const double mbt[6][6],
                  double *restrict at)
{
  double pinned[NU];
  double way[NU];
  double u0[NU];
  double band = 0.0;
  double edge = 0.0;
  double bent = 0.0;
  int    rounds = WBC_ROUNDS;
  int    ok = 1;

  (void)memset(pinned, 0, sizeof(pinned));
  (void)memset(at, 0, sizeof(w->gk));
  (void)memset(u0, 0, sizeof(u0));
  for (int round = 0; (ok != 0) && (round < rounds); round++)
  {
    if (solve_round(b, w, ask, stance, grounded, lo, hi, g, part, pinned, u0, at, &band, &edge, round, &rounds, &bent,
                    &ok) != 0)
    {
      break;
    }
  }
  /* striding: what the floor cannot give the robot's inertia takes, as far as it strides */
  const bool strides = (ok != 0) && (ask->strides > 0.0) && (bent > 0.0);

  if (strides)
  {
    ok = wbc_cone_taken(b, w, ask, stance, lo, hi, mbt, own, u0, way);
  }
  const int taken = (strides && (ok != 0)) ? NU : 0;

  for (int c = 0; c < taken; c++)
  {
    at[c] += ask->strides * (way[c] - at[c]);
  }
  return ok;
}

/** Build base dynamics matrix `a`, copy kinetic metric `mbt`, and fill `d` and `w->bm`. */
static void step_base_mats(const wbc_body_t *restrict b, wbc_wrench_t *restrict w, const double *restrict stance,
                           double a[6][6], double mbt[6][6], double d[6])
{
  /* the base's rows of the robot's dynamics: A base = (Gm - M_b E) x - d */
  for (int i = 0; i < 6; i++)
  {
    d[i] = b->h[i];
    for (int n = 0; n < WBC_N; n++)
    {
      d[i] += b->m[i][n] * w->t0[n];
    }
    for (int c = 0; c < 6; c++)
    {
      /* the pelvis's own block, and what its six lead */
      a[i][c] = b->m[i][c] + ((i == c) ? 1e-9 : 0.0);
      for (int n = 0; n < (12 + w->npassive); n++)
      {
        a[i][c] += b->m[i][w->led[n]] * w->t[w->led[n]][c];
      }
    }
    for (int c = 0; c < NU; c++)
    {
      w->bm[i][c] = (c < 12) ? (stance[c / 6] * w->jsole[c / 6][c % 6][i]) : 0.0;
    }
  }
  for (int n = 0; n < WBC_N; n++)
  {
    for (int c = w->reach[n][0]; c < w->reach[n][1]; c++)
    {
      const double e = w->e[n][c];

      if (e != 0.0)
      {
        for (int i = 0; i < 6; i++)
        {
          w->bm[i][c] -= b->m[i][n] * e;
        }
      }
    }
  }
  (void)memcpy(mbt, a, sizeof(double) * 36U);
  for (int i = 0; i < 6; i++)
  {
    mbt[i][i] -= 1e-9;
  }
}

/** Invert base matrix `a` and compute `w->p0` and `w->p` coupling maps. */
static int step_base_inv(wbc_wrench_t *restrict w, double a[6][6], const double d[6])
{
  double ai[6][6];
  int    ok = wbc_invert6(a, ai);

  if (ok != 0)
  {
    for (int i = 0; i < 6; i++)
    {
      w->p0[i] = 0.0;
      for (int r = 0; r < 6; r++)
      {
        w->p0[i] -= ai[i][r] * d[r];
      }
      for (int c = 0; c < NU; c++)
      {
        double v = 0.0;

        for (int r = 0; r < 6; r++)
        {
          v += ai[i][r] * w->bm[r][c];
        }
        w->p[i][c] = v;
      }
    }
  }
  return ok;
}

int wbc_wrench_pinned(wbc_wrench_t *w, const double g[NU], const double part[NU],
                      const double pinned[NU], const double at[NU], double x[NU])
{
  return solve_pinned(w, g, part, pinned, at, x);
}

/** Lay trunk Stage 1 tilt row and save full yaw residual for Stage 2 (`wbc_wrench_trunk`). */
static void lay_trunk_axis(wbc_wrench_t *w, const double row[NU], double err_full, double err_ref,
                           double damp_y, double base_rhs, double none_rhs, double wt1, int axis)
{
  const double kp = wbc_loop[WBC_LOOP_TURN_KP];
  const double s1_base = (axis == 1) ? none_rhs : base_rhs;

  lay(w, row, (kp * err_ref) + s1_base, none_rhs, wt1);
  (void)memcpy(w->r_t1[axis], row, sizeof(w->r_t1[axis]));
  w->c_t1[axis] = (kp * err_full) + base_rhs;
  w->dc_t1[axis] = (kp * (err_full - err_ref)) - damp_y;
}

/** The normal equations begun: the rows of the centre of mass's acceleration, the ask's right-hand side and nothing's. */
static void step_com(wbc_wrench_t *restrict w, const wbc_ask_t *restrict ask, const double *restrict stance, double grounded)
{
  const double mass = wbc_total_mass;
  double       row[NU];

  (void)memset(w->h, 0, sizeof(w->h));
  (void)memset(w->g, 0, sizeof(w->g));
  (void)memset(w->gn, 0, sizeof(w->gn));
  for (int axis = 0; axis < 3; axis++)
  {
    const double borne = (axis == 1) ? G : 0.0;

    (void)memset(row, 0, sizeof(row));
    row[3 + axis] = stance[0] / mass;
    row[9 + axis] = stance[1] / mass;
    lay(w, row, ask->com_acc[axis] + borne, borne, grounded * ((axis == 1) ? W_HEIGHT : W_COM));
  }
}

/** The pelvis's and the trunk's orientation rows into `w`, the trunk's own kept there; the weight of its turn. */
static double step_turns(wbc_body_t *restrict b, wbc_wrench_t *restrict w, const double *restrict u,
                         const wbc_ask_t *restrict ask, double grounded)
{ /* measured(FN_AOS): a link's frame is one value (R, p): as a structure of arrays its centre's loop took 48.6 ns for 26.4, its points' 62.6 for 66.1 (30 links, gcc -O3) */
  const double origin[3] = {0.0, 0.0, 0.0};
  double       row[NU];
  double       wt1 = 0.0;

  for (int t = 0; t < 2; t++)
  {
    const int    link = (t != 0) ? wbc_trunk : 0;
    const double asks = ((ask->turn[t][0] != 0.0) || (ask->turn[t][1] != 0.0) || (ask->turn[t][2] != 0.0)
                         || (ask->turn[t][3] != 0.0)) ? 1.0 : 0.0;
    double       drift[6];
    double       have[4];
    double       tref[4];
    double       err[3];
    double       err_ref[3];

    if ((grounded == 0.0) || (asks == 0.0))
    {
      continue;
    }
    wbc_body_jacobian(b, link, origin, w->jac);
    wbc_body_drift(b, link, origin, drift);
    wbc_quat_of(b->t[link].r, have);
    wbc_turn_error(ask->turn[t], have, err);
    if (t != 0)
    {
      wbc_stage1_turn(have, ask->turn[1], tref);
      wbc_turn_error(tref, have, err_ref);
    }
    for (int i = 0; i < 3; i++)
    {
      const double rest = over(w, w->jac[i], row);
      const double none_rhs = (-drift[i]) - rest;
      double       spin = 0.0;
      double       damp;
      double       base_rhs;

      for (int n = 0; n < WBC_N; n++)
      {
        spin += w->jac[i][n] * u[n];
      }
      damp = wbc_loop[WBC_LOOP_TURN_KD] * spin;
      base_rhs = ((-damp) - drift[i]) - rest;
      if (t == 0)
      {
        lay(w, row, (wbc_loop[WBC_LOOP_TURN_KP] * err[i]) + base_rhs, none_rhs, (W_TURN * grounded) * asks);
      }
      else
      {
        wt1 = (W_TURN * grounded) * asks;
        lay_trunk_axis(w, row, err[i], err_ref[i], (i == 1) ? damp : 0.0, base_rhs, none_rhs, wt1, i);
      }
    }
  }
  return wt1;
}

/** Lay upper posture, swinging sole, stance knee posture, and swinging knee fold rows. */
static void step_knees(const wbc_body_t *restrict b, wbc_wrench_t *restrict w, const double *restrict u,
                       const wbc_ask_t *restrict ask, const double *restrict stance, double grounded,
                       const double *restrict want, const double *restrict a6, const double *restrict asked)
{
  double bends[2][NU];
  double left[2];
  double row[NU];
  double rhs = 0.0;
  double none = 0.0;

  /* an unknown asked alone: its own weight on the diagonal, arms scaled by ask->hold, an arm's first drive held where it is asked */
  const double hold = (ask->hold > 0.0) ? ask->hold : 1.0;

  for (int i = 0; i < UPPER; i++)
  {
    const double wa = W_POSTURE * (1.0 + ((hold - 1.0) * w->armed[i]));
    const double wp = wa + ((W_STILL - wa) * w->stilled[i]);
    const double ww = wp * wp;

    w->h[12 + i][12 + i] += ww;
    w->g[12 + i] += ww * want[w->upper[i]];
  }
  for (int c = 0; c < 12; c++)
  {
    const double ww = (W_SWING * W_SWING) * asked[c / 6];

    w->h[c][c] += ww;
    w->g[c] += ww * a6[c];
  }
  /* each knee's acceleration over the unknowns: the robot's standing knees' posture, damped toward
     `knee_rate` (its told rate, its told acceleration fed through the damper), a swinging knee's fold */
  (void)memset(row, 0, sizeof(row));
  for (int k = 0; k < 2; k++)
  {
    left[k] = wbc_wrench_dof(w, 5 + wbc_knee[k], bends[k]);
    rhs += stance[k] * ((want[w->leg[k][3]] + (wbc_loop[WBC_LOOP_POSTURE_KD] * ask->knee_rate[k])) - left[k]);
    none -= stance[k] * left[k];
    for (int c = 0; c < NU; c++)
    {
      row[c] += stance[k] * bends[k][c];
    }
  }
  lay(w, row, rhs, none, W_KNEE * grounded);
  for (int k = 0; k < 2; k++)
  {
    if (ask->fold[k] != 0)
    {
      const int    knee = 5 + wbc_knee[k];
      const double bend = b->q[knee - 6];

      lay(w, bends[k], ((ask->fold_acc[k] + (wbc_loop[WBC_LOOP_SWING_KP] * (ask->fold_knee[k] - bend)))
                        + (wbc_loop[WBC_LOOP_SWING_KD] * (ask->fold_rate[k] - u[knee]))) - left[k],
          -left[k], W_FOLD);
    }
  }
}

/** Lay joint-stop buffer, centroidal angular momentum, and Tikhonov regularization weights. */
static void step_stops(const wbc_body_t *restrict b, wbc_wrench_t *restrict w, const double *restrict u,
                       const wbc_ask_t *restrict ask, const double *restrict com, const double *restrict stance,
                       double grounded, double *restrict part, double *restrict own,
                       const double *restrict asked)
{
  const double mass = wbc_total_mass;
  double       k3[3];
  double       row[NU];

  /* the master insert's buffers: each joint sprung back, critically damped, from its width
     before its stop, engaged as far again as its approach's speed reaches (wbc_model.h) */
  for (int i = 0; i < WBC_BUFFERS; i++)
  {
    const int    dof = 5 + wbc_buffer_link[i];
    const double side = wbc_buffer_stop[i][1];
    const double depth = (side * (wbc_buffer_stop[i][0] - b->q[dof - 6])) + wbc_buffer[0];
    const double wb = W_STOP * clip((depth + (wbc_buffer[3] * fmax((-side) * u[dof], 0.0))) / wbc_buffer[0], 0.0, 1.0);

    if (wb != 0.0)
    {
      const double left = wbc_wrench_dof(w, dof, row);
      const double stop = ((wbc_buffer[1] * side) * fmax(depth, 0.0)) - (wbc_buffer[2] * u[dof]);

      lay(w, row, stop - left, -left, wb);
    }
  }
  wbc_body_momentum(b, com, k3);
  for (int i = 0; i < 3; i++)
  {
    (void)memset(row, 0, sizeof(row));
    for (int k = 0; k < 2; k++)
    {
      const double r[3] = {w->sole_p[k][0] - com[0], w->sole_p[k][1] - com[1], w->sole_p[k][2] - com[2]};

      /* k-dot = m + r x f */
      row[(6 * k) + i] = stance[k];
      row[((6 * k) + 3) + ((i + 1) % 3)] = (-stance[k]) * r[(i + 2) % 3];
      row[((6 * k) + 3) + ((i + 2) % 3)] = stance[k] * r[(i + 1) % 3];
    }
    lay(w, row, (ask->kdot_given != 0) ? ask->kdot[i] : ((-wbc_loop[WBC_LOOP_MOMENTUM_K]) * k3[i]),
        0.0, W_MOMENT * grounded);
  }
  for (int c = 0; c < NU; c++)
  {
    const double sole = (c < 12) ? stance[c / 6] : 0.0;
    const double air = (c < 12) ? (1.0 - stance[c / 6]) : 0.0;
    double       weight;

    part[c] = (c >= 12) ? 0.0 : (((c % 6) < 3) ? (1.0 / ((mass * G) * w->room[0])) : (1.0 / (mass * G)));
    weight = ((W_PART * sole) * part[c]) + (W_AIR * air);
    own[c] = (W_SWING * ((c < 12) ? asked[c / 6] : 0.0)) + weight;
    own[c] = sqrt((own[c] * own[c]) + (((W_KEEP * W_KEEP) * sole) * (part[c] * part[c])));
    w->h[c][c] += (weight * weight) + 1e-12;
  }
}

/** Map Stage 2 CoM-null increment with `WBC_STANCE_DAMP` on standing legs into `w->u2` and `w->d_ud`. */
static int step_polish_trunk(wbc_body_t *b, wbc_wrench_t *w, const double u[WBC_N], const wbc_ask_t *ask,
                             const double stance[2], const double want[WBC_DRIVEN], double wt1,
                             double a6[12], double asked[2], double a[6][6], double mbt[6][6], double d[6])
{
  const double origin[3] = {0.0, 0.0, 0.0};
  int          ok = 0;

  wbc_wrench_maps_damped(b, w, u, ask, want, WBC_STANCE_DAMP, a6, asked);
  step_base_mats(b, w, stance, a, mbt, d);
  if (step_base_inv(w, a, d) != 0)
  {
    wbc_body_jacobian(b, wbc_trunk, origin, w->jac);
    (void)over(w, w->jac[1], w->eq_row);
    wbc_wrench_trunk_polish(w, w->eq_row, wt1);
    ok = 1;
  }
  return ok;
}

/** The posture's acceleration asked of each driven joint: its spring and its damping. */
static void posture_asked(const wbc_body_t *restrict b, const double *restrict u, const wbc_ask_t *restrict ask,
                          double *restrict want)
{
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int dof = 5 + wbc_driven[j];

    want[j] = (wbc_loop[WBC_LOOP_POSTURE_KP] * (ask->posture[j] - b->q[dof - 6]))
              - (wbc_loop[WBC_LOOP_POSTURE_KD] * u[dof]);
  }
}

void wbc_wrench_step(wbc_body_t *b, wbc_wrench_t *w, const wbc_frame_t *base,
                     const double q[WBC_N - 6], const double u[WBC_N], const wbc_ask_t *ask,
                     wbc_out_t *out)
{
  const double stance[2] = {(ask->stance[0] != 0) ? 1.0 : 0.0, (ask->stance[1] != 0) ? 1.0 : 0.0};
  const double grounded = (stance[0] > stance[1]) ? stance[0] : stance[1];
  const double hband = wbc_loop[WBC_LOOP_HEIGHT_BAND];
  const double lo = ask->com_acc[1] - hband;
  const double hi = ask->com_acc[1] + hband;
  double       want[WBC_DRIVEN];
  double       a6[12];
  double       asked[2];
  double       com[3];
  double       part[NU];
  double       a[6][6];
  double       d[6];
  double       mbt[6][6];
  double       own[NU];

  (void)memset(out, 0, sizeof(*out));
  wbc_body_pose(b, base, q);
  wbc_body_mass(b);
  wbc_body_bias(b, u);
  wbc_body_com(b, com, w->jcom);
  posture_asked(b, u, ask, want);
  wbc_wrench_maps(b, w, u, ask, want, a6, asked);
  step_base_mats(b, w, stance, a, mbt, d);
  const bool based = step_base_inv(w, a, d) != 0;
  double     wt1 = 0.0;

  if (based)
  {
    step_com(w, ask, stance, grounded);
    wt1 = step_turns(b, w, u, ask, grounded);
    step_knees(b, w, u, ask, stance, grounded, want, a6, asked);
    step_stops(b, w, u, ask, com, stance, grounded, part, own, asked);
    (void)memcpy(w->h_fac, w->h, sizeof(w->h_fac));
  }
  const bool factored = based && (wbc_cholesky(NU, NU, &w->h_fac[0][0]) != 0);

  w->kin_ready = factored ? WBC_KIN_NONE : w->kin_ready;
  /* the ask's answer, and nothing's: every acceleration 0, the robot's weight borne, by the same
   * rows */
  const bool answered = factored && (solved(b, w, ask, stance, grounded, lo, hi, w->g, part, own, mbt, w->whole) != 0)
                        && (solved(b, w, ask, stance, grounded, -hband, hband, w->gn, part, own, mbt, w->stood) != 0);
  /* then the trunk's turn about the world's up, in what the centre of mass's acceleration leaves free */
  const bool turned = answered && (wbc_wrench_trunk(b, w, ask, stance, wt1, part, own, mbt, w->whole) != 0)
                      && (step_polish_trunk(b, w, u, ask, stance, want, wt1, a6, asked, a, mbt, d) != 0);

  if (turned)
  {
    wbc_wrench_out_com(b, w, ask, stance, w->whole, w->stood, out);
  }
  else if (answered)
  {
    wbc_wrench_out(b, w, ask, stance, w->whole, w->stood, out);
  }
  else
  {
    /* no answer: `out` stays empty */
  }
}
