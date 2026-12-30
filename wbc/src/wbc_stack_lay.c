/** wbc_stack_lay.c - the loop's bounds and level rows (wbc_solve.h): laid each tick into wbc_stack_t
    from the pose and the ask, matching machine.stack.wbc's levels and constraints. */
#include "wbc_solve.h"

#include <math.h>
#include <string.h>

/** Constraint group ID bases for active-set diagnostics. */
#define GID_HEIGHT  1200
#define GID_CONE    2000
#define GID_ZMP     3000
#define GID_TORQUE  4000
#define GID_STANCE  5000

/** The variable a corner's force component is; the variable a sole's margin's slack is. */
static int fvar(int k, int c, int axis)
{
  return ((WBC_N + (WBC_F * k)) + (3 * c)) + axis;
}

static int svar(int k, int axis, int side)
{
  return (((WBC_N + (2 * WBC_F)) + (4 * k)) + axis) + side;
}

/* ---- rows over the variables ----------------------------------------------------------- */

/** The next of `level`'s rows this tick: `a` over the variables, = rhs, weighted - kept only
    while `level` is the one being laid. */
static void lay(wbc_stack_t *s, int level, const double a[WBC_V], double rhs, double weight)
{
  if (level == s->laying)
  {
    const int i = s->lrows;

    s->lrows++;
    for (int v = 0; v < WBC_V; v++)
    {
      s->la[i][v] = weight * a[v];
    }
    s->lr[i] = weight * rhs;
  }
}

/** A row over the accelerations alone. */
static void lay_udot(wbc_stack_t *s, int level, const double coef[WBC_N], double rhs, double weight)
{
  double a[WBC_V];

  (void)memset(a, 0, sizeof(a));
  (void)memcpy(a, coef, (size_t)WBC_N * sizeof(double));
  lay(s, level, a, rhs, weight);
}

/* ---- the bounds --------------------------------------------------------------------------- */

/** A bound a . v <= h kept this tick, its row scaled to unit norm; its kind, and which. */
static void bound(wbc_stack_t *s, int kind, int id, const double a[WBC_V], double h)
{
  double nrm = 0.0;

  for (int v = 0; v < WBC_V; v++)
  {
    nrm += a[v] * a[v];
  }
  nrm = sqrt(nrm);
  if ((s->ineq < WBC_INEQ) && (nrm >= 1e-12))
  {
    for (int v = 0; v < WBC_V; v++)
    {
      s->ga[s->ineq][v] = a[v] / nrm;
    }
    s->gh[s->ineq] = h / nrm;
    s->gkind[s->ineq] = kind;
    s->gid[s->ineq] = id;
    s->ineq++;
  }
}

static void lay_drive_bounds(wbc_stack_t *s)
{
  double a[WBC_V];

  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    double h = 0.0;

    /* The load, a pair's as shared, over the variables: sum_x pmap[j][x] (tc[x] . v + toff[x]). */
    (void)memset(a, 0, sizeof(a));
    for (int x = 0; x < WBC_DRIVEN; x++)
    {
      if (s->pmap[j][x] != 0.0)
      {
        for (int v = 0; v < WBC_V; v++)
        {
          a[v] += s->pmap[j][x] * s->tc[x][v];
        }
        h -= s->pmap[j][x] * s->toff[x];
      }
    }
    bound(s, 0, (j * 10) + 1, a, s->ceiling[j] + h);
    for (int v = 0; v < WBC_V; v++)
    {
      a[v] = -a[v];
    }
    bound(s, 0, j * 10, a, s->ceiling[j] - h);
  }
}

static void lay_height_bounds(wbc_stack_t *s, const wbc_ask_t *ask)
{
  if (s->nst != 0)
  {
    const double ay = ask->com_acc[1] + WBC_GRAVITY;
    double       a[WBC_V];

    for (int sign = -1; sign <= 1; sign += 2)
    {
      (void)memset(a, 0, sizeof(a));
      for (int k = 0; k < 2; k++)
      {
        for (int c = 0; (s->standing[k] >= 0) && (c < 4); c++)
        {
          a[fvar(k, c, 1)] = ((double)sign * s->fs) / wbc_total_mass;
        }
      }
      bound(s, 1, GID_HEIGHT + ((sign > 0) ? 1 : 0), a, ((double)sign * ay) + wbc_loop[WBC_LOOP_HEIGHT_BAND]);
    }
  }
}

static void lay_sole_bounds(const wbc_body_t *b, wbc_stack_t *s, int k)
{
  const double *r = b->t[wbc_sole[k]].r;
  const double  ax = r[2];
  const double  az = r[8];
  const double  dn = sqrt((ax * ax) + (az * az));
  const double  ok = (dn > 1e-12) ? 1.0 : 0.0;
  const double  safe = dn + (1.0 - ok);
  const double  cz = (ok * (az / safe)) + (1.0 - ok);
  const double  sz = ok * (ax / safe);
  const double  face_dir[4][2] = {{cz, -sz}, {-cz, sz}, {sz, cz}, {-sz, -cz}};
  double        a[WBC_V];

  for (int c = 0; c < 4; c++)
  {
    for (int face = 0; face < 4; face++)
    {
      (void)memset(a, 0, sizeof(a));
      a[fvar(k, c, 0)] = face_dir[face][0];
      a[fvar(k, c, 2)] = face_dir[face][1];
      a[fvar(k, c, 1)] = -wbc_loop[WBC_LOOP_MU];
      bound(s, 2, ((GID_CONE + (k * 100)) + (c * 10)) + face, a, 0.0);
    }
    (void)memset(a, 0, sizeof(a));
    a[fvar(k, c, 1)] = -1.0;
    bound(s, 1, (1000 + (k * 100)) + (c * 10), a, 0.0);
  }
  /* The centre of pressure inside its margin: sum_c -sign (corner_c[axis] - edge) f_c,y <= 0. */
  for (int axis = 0; axis < 3; axis += 2)
  {
    for (int side = 0; side < 2; side++)
    {
      const double edge = (side != 0) ? s->edge_hi[axis / 2] : s->edge_lo[axis / 2];
      const double sign = (side != 0) ? -1.0 : 1.0;

      (void)memset(a, 0, sizeof(a));
      for (int c = 0; c < 4; c++)
      {
        a[fvar(k, c, 1)] = -sign * (wbc_sole_corner[c][axis] - edge);
      }
      a[svar(k, axis, side)] = -1.0;
      bound(s, 3, ((GID_ZMP + (k * 10)) + axis) + side, a, 0.0);
      (void)memset(a, 0, sizeof(a));
      a[svar(k, axis, side)] = -1.0;
      bound(s, 3, ((GID_STANCE + (k * 10)) + axis) + side, a, 0.0);
    }
  }
}

void wbc_stack_lay_bounds(wbc_body_t *b, wbc_stack_t *s, const double u[WBC_N], const wbc_ask_t *ask)
{
  double a[WBC_V];

  s->ineq = 0;
  lay_drive_bounds(s);
  lay_height_bounds(s, ask);
  for (int k = 0; k < 2; k++)
  {
    if (s->standing[k] >= 0)
    {
      lay_sole_bounds(b, s, k);
    }
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int    link = wbc_driven[j];
    const int    d = 5 + link;
    const double lo = wbc_stop[link][0];
    const double hi = wbc_stop[link][1];

    if (lo < hi)
    {
      const double lim_s = wbc_loop[WBC_LOOP_LIMIT_S];
      const double stop_r = wbc_loop[WBC_LOOP_STOP_RAD];
      const double ahead = b->q[d - 6] + (u[d] * lim_s);
      const double most = (2.0 * ((hi - stop_r) - ahead)) / (lim_s * lim_s);
      const double least = (2.0 * ((lo + stop_r) - ahead)) / (lim_s * lim_s);

      (void)memset(a, 0, sizeof(a));
      a[d] = 1.0;
      bound(s, 4, (GID_TORQUE + (j * 10)) + 1, a, most);
      a[d] = -1.0;
      bound(s, 4, GID_TORQUE + (j * 10), a, -least);
    }
  }
}

/* ---- level rows --------------------------------------------------------------------------- */

static void lay_level_0(const wbc_body_t *b, wbc_stack_t *s, const double u[WBC_N])
{
  double a[WBC_V];
  double coef[WBC_N];

  for (int i = 0; i < s->nfree; i++)
  {
    const int d = s->freed[i];

    (void)memset(a, 0, sizeof(a));
    (void)memcpy(a, b->m[d], (size_t)WBC_N * sizeof(double));
    for (int k = 0; k < 2; k++)
    {
      for (int c = 0; (s->standing[k] >= 0) && (c < 4); c++)
      {
        for (int axis = 0; axis < 3; axis++)
        {
          a[fvar(k, c, axis)] = -s->fs * s->jcorner[k][c][axis][d];
        }
      }
    }
    lay(s, WBC_LEVEL_EXACT, a, -b->h[d], 1.0);
  }
  for (int k = 0; k < WBC_HELD; k++)
  {
    const int d = 5 + wbc_held[k];

    (void)memset(coef, 0, sizeof(coef));
    coef[d] = 1.0;
    lay_udot(s, WBC_LEVEL_EXACT, coef, -wbc_loop[WBC_LOOP_HELD_K] * u[d], 1.0);
  }
  for (int k = 0; k < 2; k++)
  {
    if (s->standing[k] >= 0)
    {
      for (int i = 0; i < 6; i++)
      {
        double twist = 0.0;

        for (int n = 0; n < WBC_N; n++)
        {
          twist += s->jsole[k][i][n] * u[n];
        }
        lay_udot(s, WBC_LEVEL_EXACT, s->jsole[k][i], -s->dsole[k][i] - (wbc_loop[WBC_LOOP_CONTACT_K] * twist), 1.0);
      }
    }
  }
}

static void lay_level_1(wbc_stack_t *s, const wbc_ask_t *ask)
{
  double a[WBC_V];

  if (s->nst != 0)
  {
    for (int axis = 0; axis < 3; axis += 2)
    {
      (void)memset(a, 0, sizeof(a));
      for (int k = 0; k < 2; k++)
      {
        for (int c = 0; (s->standing[k] >= 0) && (c < 4); c++)
        {
          a[fvar(k, c, axis)] = s->fs / wbc_total_mass;
        }
      }
      lay(s, WBC_LEVEL_COM, a, ask->com_acc[axis], 1.0);
    }
  }
  for (int i = 0; i < WBC_S; i++)
  {
    /* A standing sole's margins only: laid for a sole in the air too, their weight set the level's scale. */
    if (s->standing[i / 4] >= 0)
    {
      (void)memset(a, 0, sizeof(a));
      a[(WBC_N + (2 * WBC_F)) + i] = 1.0;
      lay(s, WBC_LEVEL_TURNS, a, 0.0, sqrt(wbc_loop[WBC_LOOP_SLACK]));
    }
  }
}

static void lay_turns(wbc_body_t *b, wbc_stack_t *s, const double u[WBC_N], const wbc_ask_t *ask)
{ /* measured(FN_AOS): a link's frame is one value (R, p): as a structure of arrays its centre's loop took 48.6 ns for 26.4, its points' 62.6 for 66.1 (30 links, gcc -O3) */
  const double origin[3] = {0.0, 0.0, 0.0};

  for (int t = 0; t < 2; t++)
  {
    const int link = (t != 0) ? wbc_trunk : 0;

    /* A turn of all zeros is unasked: with no sole standing there is nothing to turn the robot against. */
    if ((ask->turn[t][0] != 0.0) || (ask->turn[t][1] != 0.0) || (ask->turn[t][2] != 0.0)
        || (ask->turn[t][3] != 0.0))
    {
      double drift[6];
      double wdot[3];
      double have[4];
      double err[3];

      wbc_body_jacobian(b, link, origin, s->jac);
      wbc_body_drift(b, link, origin, drift);
      wbc_quat_of(b->t[link].r, have);
      wbc_turn_error(ask->turn[t], have, err);
      for (int i = 0; i < 3; i++)
      {
        double w = 0.0;

        for (int n = 0; n < WBC_N; n++)
        {
          w += s->jac[i][n] * u[n];
        }
        wdot[i] = (wbc_loop[WBC_LOOP_TURN_KP] * err[i]) - (wbc_loop[WBC_LOOP_TURN_KD] * w);
      }
      for (int i = 0; i < 3; i++)
      {
        lay_udot(s, WBC_LEVEL_TURNS, s->jac[i], wdot[i] - drift[i], wbc_loop[WBC_LOOP_TURN_W]);
      }
    }
  }
}

static void lay_swings(wbc_body_t *b, wbc_stack_t *s, const double u[WBC_N], const wbc_ask_t *ask)
{ /* measured(FN_AOS): a link's frame is one value (R, p): as a structure of arrays its centre's loop took 48.6 ns for 26.4, its points' 62.6 for 66.1 (30 links, gcc -O3) */
  double coef[WBC_N];

  for (int k = 0; k < 2; k++)
  {
    if (ask->swing[k] != 0)
    {
      double drift[6];
      double twist[6];
      double a6[6];
      double have[4];
      double err[3];

      wbc_body_jacobian(b, wbc_sole[k], wbc_sole_at, s->jac);
      wbc_body_drift(b, wbc_sole[k], wbc_sole_at, drift);
      for (int i = 0; i < 6; i++)
      {
        twist[i] = 0.0;
        for (int n = 0; n < WBC_N; n++)
        {
          twist[i] += s->jac[i][n] * u[n];
        }
      }
      wbc_quat_of(b->t[wbc_sole[k]].r, have);
      wbc_turn_error(ask->swing_quat[k], have, err);
      for (int i = 0; i < 3; i++)
      {
        a6[i] = (wbc_loop[WBC_LOOP_TURN_KP] * err[i]) - (wbc_loop[WBC_LOOP_TURN_KD] * twist[i]);
        a6[3 + i] = (ask->swing_acc[k][i] + (wbc_loop[WBC_LOOP_SWING_KP] * (ask->swing_at[k][i] - s->sole_p[k][i])))
                    + (wbc_loop[WBC_LOOP_SWING_KD] * (ask->swing_speed[k][i] - twist[3 + i]));
      }
      for (int i = 0; i < 6; i++)
      {
        lay_udot(s, WBC_LEVEL_TURNS, s->jac[i], a6[i] - drift[i], 1.0);
      }
    }
    if (ask->fold[k] != 0)
    {
      const int d = 5 + wbc_knee[k];

      (void)memset(coef, 0, sizeof(coef));
      coef[d] = 1.0;
      lay_udot(s, WBC_LEVEL_TURNS, coef,
               (ask->fold_acc[k] + (wbc_loop[WBC_LOOP_SWING_KP] * (ask->fold_knee[k] - b->q[d - 6])))
               + (wbc_loop[WBC_LOOP_SWING_KD] * (ask->fold_rate[k] - u[d])), wbc_loop[WBC_LOOP_FOLD_W]);
    }
  }
}

static void lay_level_4_stance(wbc_body_t *b, wbc_stack_t *s, const wbc_ask_t *ask)
{
  double a[WBC_V];
  double k3[3];
  double kdot[3];

  (void)memset(a, 0, sizeof(a));
  for (int k = 0; k < 2; k++)
  {
    for (int c = 0; (s->standing[k] >= 0) && (c < 4); c++)
    {
      a[fvar(k, c, 1)] = s->fs / wbc_total_mass;
    }
  }
  lay(s, WBC_LEVEL_FORM, a, ask->com_acc[1] + WBC_GRAVITY, wbc_loop[WBC_LOOP_HEIGHT_W]);
  wbc_body_momentum(b, s->com, k3);
  for (int i = 0; i < 3; i++)
  {
    kdot[i] = (ask->kdot_given != 0) ? ask->kdot[i] : (-wbc_loop[WBC_LOOP_MOMENTUM_K] * k3[i]);
  }
  /* k-dot = the sum over the corners of (corner - com) x its force. */
  for (int i = 0; i < 3; i++)
  {
    (void)memset(a, 0, sizeof(a));
    for (int k = 0; k < 2; k++)
    {
      for (int c = 0; (s->standing[k] >= 0) && (c < 4); c++)
      {
        const double d[3] = {s->pcorner[k][c][0] - s->com[0], s->pcorner[k][c][1] - s->com[1],
                             s->pcorner[k][c][2] - s->com[2]};

        a[fvar(k, c, (i + 1) % 3)] = -s->fs * d[(i + 2) % 3];
        a[fvar(k, c, (i + 2) % 3)] = s->fs * d[(i + 1) % 3];
      }
    }
    lay(s, WBC_LEVEL_FORM, a, kdot[i], wbc_loop[WBC_LOOP_MOMENTUM_W]);
  }
}

static void lay_level_4(wbc_body_t *b, wbc_stack_t *s, const double u[WBC_N], const wbc_ask_t *ask)
{
  double a[WBC_V];
  double coef[WBC_N];

  if (s->nst != 0)
  {
    lay_level_4_stance(b, s, ask);
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int d = 5 + wbc_driven[j];

    (void)memset(coef, 0, sizeof(coef));
    coef[d] = 1.0;
    lay_udot(s, WBC_LEVEL_FORM, coef, (wbc_loop[WBC_LOOP_POSTURE_KP] * (ask->posture[j] - b->q[d - 6]))
             - (wbc_loop[WBC_LOOP_POSTURE_KD] * u[d]), wbc_loop[WBC_LOOP_POSTURE_W]);
  }
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    lay(s, WBC_LEVEL_FORM, s->tc[j], -s->toff[j],
        wbc_loop[WBC_LOOP_TORQUE_W] / (wbc_loop[WBC_LOOP_CLAMP_SHARE] * wbc_clamp[wbc_driven[j]]));
  }
  for (int k = 0; k < 2; k++)
  {
    for (int c = 0; (s->standing[k] >= 0) && (c < 4); c++)
    {
      for (int axis = 0; axis < 3; axis++)
      {
        (void)memset(a, 0, sizeof(a));
        a[fvar(k, c, axis)] = 1.0;
        lay(s, WBC_LEVEL_FORM, a, 0.0, wbc_loop[WBC_LOOP_FORCE_W]);
      }
    }
  }
}

void wbc_stack_lay_level(wbc_body_t *b, wbc_stack_t *s, const double u[WBC_N],
                         const wbc_ask_t *ask, int level)
{
  s->laying = level;
  s->lrows = 0;
  /* Level 0, exact: the dynamics' rows no drive holds; the held joints at rest; the standing soles still. */
  lay_level_0(b, s, u);
  /* Level 1: the centre of mass along the floor, by Newton on the corners' forces. */
  lay_level_1(s, ask);
  /* Level 2: the pelvis's and the trunk's turns, a swinging sole and its knee's fold beside. */
  if (level == WBC_LEVEL_TURNS)
  {
    lay_turns(b, s, u, ask);
    lay_swings(b, s, u, ask);
  }
  /* Level 4, the robot's form: its height, the angular momentum, the posture, the torques, the forces. */
  if (level == WBC_LEVEL_FORM)
  {
    lay_level_4(b, s, u, ask);
  }
}
