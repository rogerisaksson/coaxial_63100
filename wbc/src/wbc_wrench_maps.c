/** wbc_wrench_maps.c - wrench Jacobian maps, passive joint coupling, and initialization. */
#include "wbc.h"
#include "wbc_solve.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

#define NU     WBC_U
#define UPPER  (WBC_DRIVEN - 12)
#define EDGE_M (wbc_loop[WBC_LOOP_EDGE_M])
#define YAW_M  (wbc_loop[WBC_LOOP_YAW_M])
#define DAMP   (wbc_loop[WBC_LOOP_DAMP])

enum
{
  PASSIVE_COLS = 6 + NU + 1
};

/** Populate DOF lists, reach intervals, and sole centre-of-pressure bounds. */
static void init_reach(wbc_wrench_t *w)
{
  /* a leg's dof reaches its sole's six unknowns as it swings (maps), an upper drive its own,
     a passive joint what its row comes to (passive_of) */
  for (int i = 0; i < 12; i++)
  {
    w->led[i] = 5 + wbc_driven[w->leg[i / 6][i % 6]];
  }
  for (int i = 0; i < UPPER; i++)
  {
    w->reach[5 + wbc_driven[w->upper[i]]][0] = 12 + i;
    w->reach[5 + wbc_driven[w->upper[i]]][1] = 13 + i;
  }
  for (int i = 0; i < w->npassive; i++)
  {
    w->led[12 + i] = w->passive[i];
    w->reach[w->passive[i]][1] = NU;
  }
  for (int c = 0; c < 4; c++)
  {
    const double x = fabs(wbc_sole_corner[c][0] - wbc_sole_at[0]);
    const double z = fabs(wbc_sole_corner[c][2] - wbc_sole_at[2]);

    w->room[0] = ((x - EDGE_M) > w->room[0]) ? (x - EDGE_M) : w->room[0];
    w->room[1] = ((z - EDGE_M) > w->room[1]) ? (z - EDGE_M) : w->room[1];
  }
}

/** Which drive turns `link`, -1 where none does. */
static int driven_of(int link)
{
  int drive = -1;

  for (int j = 0; (drive < 0) && (j < WBC_DRIVEN); j++)
  {
    drive = (wbc_driven[j] == link) ? j : -1;
  }
  return drive;
}

void wbc_wrench_init(wbc_wrench_t *w)
{
  int upper = 0;

  (void)memset(w, 0, sizeof(*w));
  for (int k = 0; k < 2; k++)
  {
    int at = 5;

    /* the robot's leg's drives from its sole up to the pelvis, kept hip first */
    for (int link = wbc_sole[k]; (link > 0) && (at >= 0); link = wbc_parent[link])
    {
      const int j = (wbc_kind[link] == WBC_IS_DRIVEN) ? driven_of(link) : -1;

      if (j >= 0)
      {
        w->leg[k][at] = j;
        at--;
      }
    }
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    int in_leg = 0;

    for (int i = 0; i < 12; i++)
    {
      in_leg = ((in_leg != 0) || (w->leg[i / 6][i % 6] == j)) ? 1 : 0;
    }
    if ((in_leg == 0) && (upper < UPPER))
    {
      w->upper[upper] = j;
      upper++;
    }
  }
  for (int i = 0; i < UPPER; i++)
  {
    const int arm = wbc_driven[w->upper[i]];

    w->armed[i] = 0.0;
    for (int h = 0; h < WBC_HELD; h++)
    {
      for (int link = wbc_held[h]; link > wbc_trunk; link = wbc_parent[link])
      {
        w->armed[i] = (link == arm) ? 1.0 : w->armed[i];
      }
    }
    /* an arm's first drive, off the trunk: held where it is asked, none of the arm's own */
    w->stilled[i] = w->armed[i] * ((wbc_parent[arm] == wbc_trunk) ? 1.0 : 0.0);
    w->armed[i] = w->armed[i] - w->stilled[i];
  }
  for (int link = 1; link < WBC_LINKS; link++)
  {
    if (wbc_kind[link] == WBC_FREE)
    {
      w->passive[w->npassive] = 5 + link;
      w->npassive++;
    }
  }
  init_reach(w);
}

/** Assemble passive-joint dynamics matrix `mpp` and right-hand sides `rhs`. */
static void passive_rows(const wbc_body_t *b, const wbc_wrench_t *w, double mpp[WBC_PASSIVE][WBC_PASSIVE],
                         double rhs[WBC_PASSIVE][PASSIVE_COLS])
{
  for (int i = 0; i < w->npassive; i++)
  {
    const double *m = b->m[w->passive[i]];

    /* less what the robot's other accelerations put on its row: only the dofs its row of M reaches
     * */
    (void)memset(rhs[i], 0, sizeof(rhs[i]));
    rhs[i][PASSIVE_COLS - 1] = -b->h[w->passive[i]];
    for (int n = 0; n < WBC_N; n++)
    {
      if (m[n] != 0.0)
      {
        for (int c = 0; c < 6; c++)
        {
          rhs[i][c] -= m[n] * w->t[n][c];
        }
        for (int c = w->reach[n][0]; c < w->reach[n][1]; c++)
        {
          rhs[i][6 + c] -= m[n] * w->e[n][c];
        }
        rhs[i][PASSIVE_COLS - 1] -= m[n] * w->t0[n];
      }
    }
    for (int j = 0; j < w->npassive; j++)
    {
      mpp[i][j] = m[w->passive[j]];
    }
  }
}

/** Invert `mpp` (already Cholesky-factored) and apply passive rows onto `w->t`, `w->e`, `w->t0`. */
static void passive_apply(wbc_wrench_t *w, const double mpp[WBC_PASSIVE][WBC_PASSIVE],
                          const double rhs[WBC_PASSIVE][PASSIVE_COLS])
{
  double inv[WBC_PASSIVE][WBC_PASSIVE];
  double unit[WBC_PASSIVE];
  double x[WBC_PASSIVE];

  for (int j = 0; j < w->npassive; j++)
  {
    (void)memset(unit, 0, sizeof(unit));
    unit[j] = 1.0;
    wbc_chol_solve(w->npassive, WBC_PASSIVE, &mpp[0][0], unit, x);
    for (int i = 0; i < w->npassive; i++)
    {
      inv[i][j] = x[i];
    }
  }
  for (int i = 0; i < w->npassive; i++)
  {
    double *t = w->t[w->passive[i]];
    double *e = w->e[w->passive[i]];
    double  rest = 0.0;

    for (int j = 0; j < w->npassive; j++)
    {
      const double a = inv[i][j];           /* 0 off its own chain's block */

      if (a != 0.0)
      {
        for (int c = 0; c < 6; c++)
        {
          t[c] += a * rhs[j][c];
        }
        for (int c = 0; c < NU; c++)
        {
          e[c] += a * rhs[j][6 + c];
        }
      }
      rest += a * rhs[j][PASSIVE_COLS - 1];
    }
    w->t0[w->passive[i]] = rest;
    /* what its row reaches: its first filled unknown to its last */
    w->reach[w->passive[i]][0] = NU;
    w->reach[w->passive[i]][1] = 0;
    for (int c = NU - 1; c >= 0; c--)
    {
      w->reach[w->passive[i]][0] = (e[c] != 0.0) ? c : w->reach[w->passive[i]][0];
    }
    for (int c = 0; c < NU; c++)
    {
      w->reach[w->passive[i]][1] = (e[c] != 0.0) ? (c + 1) : w->reach[w->passive[i]][1];
    }
  }
}

/** The joints no drive and no stop holds, by their own rows of the robot's dynamics under all the
    rest: their rows of t, e and t0 from the others'. */
static void passive_of(const wbc_body_t *b, wbc_wrench_t *w)
{
  double mpp[WBC_PASSIVE][WBC_PASSIVE];
  double rhs[WBC_PASSIVE][PASSIVE_COLS];

  passive_rows(b, w, mpp, rhs);
  if (wbc_cholesky(w->npassive, WBC_PASSIVE, &mpp[0][0]) != 0)
  {
    passive_apply(w, mpp, rhs);
  }
}

/** Solve damped Jacobian inverse `inv` for leg `k` and populate pelvis coupling `w->t`. */
static int leg_inv(wbc_wrench_t *w, int k, int is_stance, double stance_damp, const int dof[6], double inv[6][6])
{
  const double damp = (is_stance != 0) ? stance_damp : DAMP;
  double       gram[6][6];
  double       col[6];
  double       x[6];
  int          ok;

  /* the leg's damped inverse: (J^T J + damp^2)^-1 J^T, J its six columns */
  for (int i = 0; i < 6; i++)
  {
    for (int j = 0; j < 6; j++)
    {
      gram[i][j] = (i == j) ? (damp * damp) : 0.0;
      for (int r = 0; r < 6; r++)
      {
        gram[i][j] += w->jsole[k][r][dof[i]] * w->jsole[k][r][dof[j]];
      }
    }
  }
  ok = wbc_cholesky(6, 6, &gram[0][0]);
  if (ok != 0)
  {
    for (int r = 0; r < 6; r++)
    {
      for (int i = 0; i < 6; i++)
      {
        col[i] = w->jsole[k][r][dof[i]];
      }
      wbc_chol_solve(6, 6, &gram[0][0], col, x);
      for (int i = 0; i < 6; i++)
      {
        inv[i][r] = x[i];
      }
    }
    for (int i = 0; i < 6; i++)
    {
      for (int c = 0; c < 6; c++)
      {
        double v = 0.0;

        for (int r = 0; r < 6; r++)
        {
          v -= inv[i][r] * w->jsole[k][r][c];
        }
        w->t[dof[i]][c] = v;
      }
    }
  }
  return ok;
}

/** Populate `w->e`, `w->t0`, and swing asks `a6`, `asked` for stance or swing leg `k`. */
static void leg_stance_swing(const wbc_body_t *b, wbc_wrench_t *w, const wbc_ask_t *ask, const double twist[6],
                             const double drift[6], const double inv[6][6], const int dof[6], double a6[12],
                             double asked[2], int k)
{
  double have[4];
  double err[3];

  if (ask->stance[k] != 0)
  {
    for (int i = 0; i < 6; i++)
    {
      double v = 0.0;

      for (int r = 0; r < 6; r++)
      {
        v += inv[i][r] * ((ask->settle[k][r] - drift[r]) - (wbc_loop[WBC_LOOP_CONTACT_K] * twist[r]));
      }
      w->t0[dof[i]] = v;
    }
  }
  else
  {
    wbc_quat_of(b->t[wbc_sole[k]].r, have);
    wbc_turn_error(ask->swing_quat[k], have, err);
    for (int i = 0; i < 3; i++)
    {
      a6[(6 * k) + i] = (wbc_loop[WBC_LOOP_TURN_KP] * err[i]) - (wbc_loop[WBC_LOOP_TURN_KD] * twist[i]);
      a6[(6 * k) + 3 + i] = ask->swing_acc[k][i]
                          + (wbc_loop[WBC_LOOP_SWING_KP] * (ask->swing_at[k][i] - w->sole_p[k][i]))
                          + (wbc_loop[WBC_LOOP_SWING_KD] * (ask->swing_speed[k][i] - twist[3 + i]));
    }
    asked[k] = 1.0;
    for (int i = 0; i < 6; i++)
    {
      double v = 0.0;

      for (int r = 0; r < 6; r++)
      {
        v -= inv[i][r] * drift[r];
        w->e[dof[i]][(6 * k) + r] = inv[i][r];
      }
      w->t0[dof[i]] = v;
    }
  }
}

/** Populate kinematics, Jacobian inverse, and map columns for leg `k`. */
static void leg_map(wbc_body_t *b, wbc_wrench_t *w, const double u[WBC_N], const wbc_ask_t *ask,
                    const double want[WBC_DRIVEN], double stance_damp, double a6[12], double asked[2], int k)
{
  double drift[6];
  double twist[6];
  double inv[6][6];
  int    dof[6];

  asked[k] = 0.0;
  (void)memset(&a6[6 * k], 0, 6U * sizeof(double));
  wbc_body_jacobian(b, wbc_sole[k], wbc_sole_at, w->jsole[k]);
  wbc_body_drift(b, wbc_sole[k], wbc_sole_at, drift);
  wbc_body_point(b, wbc_sole[k], wbc_sole_at, w->sole_p[k]);
  for (int i = 0; i < 6; i++)
  {
    dof[i] = w->led[(6 * k) + i];
    w->reach[dof[i]][0] = 6 * k;
    w->reach[dof[i]][1] = (6 * k) + (((ask->swing[k] != 0) && (ask->stance[k] == 0)) ? 6 : 0);
  }
  /* its twist: the pelvis's six and its leg's move it, none else */
  for (int i = 0; i < 6; i++)
  {
    twist[i] = 0.0;
    for (int c = 0; c < 6; c++)
    {
      twist[i] += (w->jsole[k][i][c] * u[c]) + (w->jsole[k][i][dof[c]] * u[dof[c]]);
    }
  }
  if ((ask->stance[k] == 0) && (ask->swing[k] == 0))
  {
    for (int i = 0; i < 6; i++)
    {
      w->t0[dof[i]] = want[w->leg[k][i]];
    }
  }
  else if (leg_inv(w, k, ask->stance[k], stance_damp, dof, inv) != 0)
  {
    leg_stance_swing(b, w, ask, twist, drift, inv, dof, a6, asked, k);
  }
  else
  {
    /* singular leg Jacobian leaves map rows zero */
  }
}

/** Every acceleration of the pelvis's six and the unknowns with explicit `stance_damp`. */
void wbc_wrench_maps_damped(wbc_body_t *b, wbc_wrench_t *w, const double u[WBC_N], const wbc_ask_t *ask,
                            const double want[WBC_DRIVEN], double stance_damp, double a6[12], double asked[2])
{
  (void)memset(w->t, 0, sizeof(w->t));
  (void)memset(w->e, 0, sizeof(w->e));
  (void)memset(w->t0, 0, sizeof(w->t0));
  for (int i = 0; i < 6; i++)
  {
    w->t[i][i] = 1.0;
  }
  for (int k = 0; k < WBC_HELD; k++)
  {
    w->t0[5 + wbc_held[k]] = (-wbc_loop[WBC_LOOP_HELD_K]) * u[5 + wbc_held[k]];
  }
  for (int i = 0; i < UPPER; i++)
  {
    w->e[5 + wbc_driven[w->upper[i]]][12 + i] = 1.0;
  }
  for (int k = 0; k < 2; k++)
  {
    leg_map(b, w, u, ask, want, stance_damp, a6, asked, k);
  }
  passive_of(b, w);
}

/** Every acceleration of the pelvis's six and the unknowns, udot = T base + E x + t0; each
    swinging sole's asked acceleration into a6, whether asked into asked. */
void wbc_wrench_maps(wbc_body_t *b, wbc_wrench_t *w, const double u[WBC_N], const wbc_ask_t *ask,
                     const double want[WBC_DRIVEN], double a6[12], double asked[2])
{
  wbc_wrench_maps_damped(b, w, u, ask, want, DAMP, a6, asked);
}

static double clip_val(double x, double lo, double hi)
{
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/** The step along `f1 + a * df`, no longer than `out`, where it meets `muk`'s round cone. */
static double cone_met(const double f1[3], const double df[3], double muk, double out)
{
  const double df1m = muk * df[1];
  const double f11m = muk * f1[1];
  const double qa = ((df[0] * df[0]) + (df[2] * df[2])) - (df1m * df1m);
  const double qb = 2.0 * (((f1[0] * df[0]) + (f1[2] * df[2])) - (((muk * muk) * f1[1]) * df[1]));
  const double qc_raw = ((f1[0] * f1[0]) + (f1[2] * f1[2])) - (f11m * f11m);
  const double qc = (qc_raw > 0.0) ? qc_raw : 0.0;
  double       met;

  if (fabs(qa) <= 1e-15)
  {
    met = (qb > 1e-15) ? clip_val(qc / qb, 0.0, out) : out;
  }
  else
  {
    const double disc = (qb * qb) + ((4.0 * qa) * qc);
    const double root = sqrt((disc > 0.0) ? disc : 0.0);

    met = clip_val((qa > 0.0) ? (((-qb) + root) / (2.0 * qa)) : (((-qb) - root) / (2.0 * qa)), 0.0, out);
  }
  return met;
}

/** Largest ray step `<= alpha` keeping `f1 + a * df` pressing and inside `muk`'s round cone. */
static double cone_sole_alpha(const double f1[3], const double df[3], double muk, double alpha)
{
  double out = alpha;
  double fe[3];
  double fy_e;
  double mf_e;

  if (((f1[1] + (out * df[1])) < 0.0) && (df[1] < -1e-15))
  {
    const double a0 = (-f1[1]) / df[1];
    const double c0 = (a0 > 0.0) ? a0 : 0.0;

    out = (c0 < out) ? c0 : out;
  }
  fe[0] = f1[0] + (out * df[0]);
  fe[1] = f1[1] + (out * df[1]);
  fe[2] = f1[2] + (out * df[2]);
  fy_e = (fe[1] > 0.0) ? fe[1] : 0.0;
  mf_e = muk * fy_e;
  if (((fe[0] * fe[0]) + (fe[2] * fe[2])) > ((mf_e * mf_e) + 1e-12))
  {
    out = cone_met(f1, df, muk, out);
  }
  return clip_val(out, 0.0, 1.0);
}

double wbc_cone_alpha(const wbc_ask_t *ask, const double stance[2], const double u1[NU], const double u2[NU])
{
  double alpha = 1.0;

  for (int k = 0; k < 2; k++)
  {
    const double df[3] = {u2[(6 * k) + 3] - u1[(6 * k) + 3], u2[(6 * k) + 4] - u1[(6 * k) + 4],
                          u2[(6 * k) + 5] - u1[(6 * k) + 5]};

    alpha = (stance[k] > 0.0) ? cone_sole_alpha(&u1[(6 * k) + 3], df, ask->mu[k], alpha) : alpha;
  }
  return alpha;
}

void wbc_cone_drawn(const double stance[2], double alpha, const double u1[NU], double at[NU])
{
  const int soles = (alpha < 1.0) ? 2 : 0;

  for (int k = 0; k < soles; k++)
  {
    for (int i = 0; i < 3; i++)
    {
      const int idx = (6 * k) + 3 + i;

      at[idx] = (stance[k] > 0.0) ? (u1[idx] + (alpha * (at[idx] - u1[idx]))) : at[idx];
    }
  }
}

/** Clip one standing sole's moment into its room at its push, forces untouched. */
static void cone_sole_moment(const double r[9], const double room[2], double e, double mu, double on, double uk[6])
{
  const double fy = (uk[4] > 0.0) ? uk[4] : 0.0;
  const double c0 = room[1] * fy;
  const double c1 = (mu * YAW_M) * fy;
  const double c2 = room[0] * fy;
  const double lo0 = (-c0) * (1.0 - (2.0 * ((e < 0.0) ? (-e) : 0.0)));
  const double hi0 = c0 * (1.0 - (2.0 * ((e > 0.0) ? e : 0.0)));
  double       ml[3];
  double       mc[3];
  bool         past;

  for (int i = 0; i < 3; i++)
  {
    ml[i] = ((r[i] * uk[0]) + (r[3 + i] * uk[1])) + (r[6 + i] * uk[2]);
  }
  mc[0] = clip_val(ml[0], lo0, hi0);
  mc[1] = clip_val(ml[1], -c1, c1);
  mc[2] = clip_val(ml[2], -c2, c2);
  past = (fabs(mc[0] - ml[0]) > 1e-12) || (fabs(mc[1] - ml[1]) > 1e-12) || (fabs(mc[2] - ml[2]) > 1e-12);
  const int turned = ((on > 0.0) && past) ? 3 : 0;

  for (int i = 0; i < turned; i++)
  {
    uk[i] = ((r[3 * i] * mc[0]) + (r[(3 * i) + 1] * mc[1])) + (r[(3 * i) + 2] * mc[2]);
  }
}

void wbc_cone_moments(const wbc_body_t *b, const wbc_wrench_t *w, const wbc_ask_t *ask, const double stance[2],
                      double at[NU])
{
  cone_sole_moment(b->t[wbc_sole[0]].r, w->room, ask->edge[0], ask->mu[0], stance[0], &at[0]);
  cone_sole_moment(b->t[wbc_sole[1]].r, w->room, ask->edge[1], ask->mu[1], stance[1], &at[6]);
}

void wbc_stage1_turn(const double turn0[4], const double turn1[4], double out[4])
{
  const double w0 = turn0[0];
  const double y0 = turn0[2];
  const double w1 = turn1[0];
  const double x1 = turn1[1];
  const double y1 = turn1[2];
  const double z1 = turn1[3];
  const double r01 = sqrt(((w0 * w0) + (y0 * y0)) * ((w1 * w1) + (y1 * y1)));
  const int    ok = (r01 > 1e-12) ? 1 : 0;
  const double den = r01 + ((ok != 0) ? 0.0 : 1.0);
  const double dot = (w0 * w1) + (y0 * y1);
  const double sd = (ok != 0) ? (((y0 * w1) - (w0 * y1)) / den) : 0.0;
  const double sgn = (dot < 0.0) ? -1.0 : 1.0;
  const double cd = ((ok != 0) && (sd != 0.0)) ? (dot / den) : ((ok != 0) ? sgn : 1.0);

  out[0] = (cd * w1) - (sd * y1);
  out[1] = (cd * x1) + (sd * z1);
  out[2] = (cd * y1) + (sd * w1);
  out[3] = (cd * z1) - (sd * x1);
}
