/** wbc_stack.c - the loop: the asks of R^k into the drives' torques, by priority, within bounds.

    The variables every acceleration and each standing sole's four corner forces, as the python
    stack has them: in this space a task's row has zeros where a joint cannot move it, and the
    joints that cannot help a swing stay the posture's. Exact first: the dynamics' rows for the
    dofs no drive holds, the held joints at rest, the standing soles still. Then by priority,
    least squares in the null space of the levels above and under every bound - each drive's
    load (its torque from the dynamics' row) within its clamp as derated (its peak under war
    emergency power where it ran near its clamp), the robot's vertical acceleration within its band,
    each corner pressing inside its friction pyramid, each sole's centre of pressure inside its
    margin, a joint short of its stop - by an active set (wbc_solve.c), bounds and levels laid in
    wbc_stack_lay.c. A pair's rods share loads as machine.stack.wbc._currents has it.
    machine.stack.wbc's levels and bounds, deterministic (docs/findings/wbc.md). */
#include "wbc.h"
#include "wbc_solve.h"

#include <math.h>
#include <string.h>

/** Squared-norm zero guard for level residual scaling. */
#define NORM2_EPS 1e-24

/** Active-bound threshold reported as at the inequality edge. */
#define ACTIVE_BOUND 1e-3

/** Inequality group id threshold for internal stance slack bounds. */
#define GID_STANCE 5000

/** The variable a corner's force component is. */
static int fvar(int k, int c, int axis)
{
  return ((WBC_N + (WBC_F * k)) + (3 * c)) + axis;
}

void wbc_stack_init(wbc_stack_t *s)
{
  double unit[WBC_X];
  double load[WBC_DRIVEN];

  (void)memset(s, 0, sizeof(*s));
  for (int x = 0; x < WBC_X; x++)
  {
    (void)memset(unit, 0, sizeof(unit));
    unit[x] = 1.0;
    wbc_loads(unit, load);
    for (int j = 0; j < WBC_DRIVEN; j++)
    {
      s->pmap[j][x] = load[j];
    }
  }
  /* The dofs no drive and no stop holds: the pelvis's six, and the links of kind free. */
  for (int d = 0; d < 6; d++)
  {
    s->freed[s->nfree] = d;
    s->nfree++;
  }
  for (int link = 1; link < WBC_LINKS; link++)
  {
    if (wbc_kind[link] == WBC_FREE)
    {
      s->freed[s->nfree] = 5 + link;
      s->nfree++;
    }
  }
  /* The margin's edges in the foot's frame, as the corners are given. */
  s->edge_lo[0] = 1e9;
  s->edge_lo[1] = 1e9;
  s->edge_hi[0] = -1e9;
  s->edge_hi[1] = -1e9;
  for (int c = 0; c < 4; c++)
  {
    const double x = wbc_sole_corner[c][0];
    const double z = wbc_sole_corner[c][2];

    s->edge_lo[0] = (x < s->edge_lo[0]) ? x : s->edge_lo[0];
    s->edge_hi[0] = (x > s->edge_hi[0]) ? x : s->edge_hi[0];
    s->edge_lo[1] = (z < s->edge_lo[1]) ? z : s->edge_lo[1];
    s->edge_hi[1] = (z > s->edge_hi[1]) ? z : s->edge_hi[1];
  }
  for (int k = 0; k < 2; k++)
  {
    s->edge_lo[k] += wbc_loop[WBC_LOOP_MARGIN_M];
    s->edge_hi[k] -= wbc_loop[WBC_LOOP_MARGIN_M];
  }
}

/* ---- the tick ----------------------------------------------------------------------------- */

/** Drive `x`'s torque (dof `d`) over the corners' forces of the standing sole `k`: less the corner's Jacobian. */
static inline void corner_torques(wbc_stack_t *s, int x, int d, int k)
{
  for (int c = 0; c < 4; c++)
  {
    for (int axis = 0; axis < 3; axis++)
    {
      s->tc[x][fvar(k, c, axis)] = -s->fs * s->jcorner[k][c][axis][d];
    }
  }
}

/** Sole `k` at the pose: its middle's place; where it stands (`stands`), its Jacobian and drift there and its corners'
    places and linear Jacobians, its number `nst` among those standing, else -1. The next's number. */
static int sole_laid(wbc_body_t *b, wbc_stack_t *s, int k, int stands, int nst)
{
  s->standing[k] = (stands != 0) ? nst : -1;
  wbc_body_point(b, wbc_sole[k], wbc_sole_at, s->sole_p[k]);
  if (stands != 0)
  {
    wbc_body_jacobian(b, wbc_sole[k], wbc_sole_at, s->jsole[k]);
    wbc_body_drift(b, wbc_sole[k], wbc_sole_at, s->dsole[k]);
    for (int c = 0; c < 4; c++)
    {
      wbc_body_point(b, wbc_sole[k], wbc_sole_corner[c], s->pcorner[k][c]);
      wbc_body_jacobian(b, wbc_sole[k], wbc_sole_corner[c], s->jac);
      (void)memcpy(s->jcorner[k][c], s->jac[3], sizeof(s->jcorner[k][c]));
    }
  }
  return nst + ((stands != 0) ? 1 : 0);
}

/** Drive `x`'s torque over the variables: tau_x = M[d] . udot + h[d] - sum_c Jc_c[d] . f_c, d the drive's dof. */
static void drive_row(const wbc_body_t *b, wbc_stack_t *s, int x)
{
  const int d = 5 + wbc_driven[x];

  (void)memset(s->tc[x], 0, sizeof(s->tc[x]));
  (void)memcpy(s->tc[x], b->m[d], (size_t)WBC_N * sizeof(double));
  s->toff[x] = b->h[d];
  for (int k = 0; k < 2; k++)
  {
    if (s->standing[k] >= 0)
    {
      corner_torques(s, x, d, k);
    }
  }
}

/** The contacts at the pose: each standing sole's Jacobian and drift at its middle, each
    corner's place and linear Jacobian; each drive's torque over the variables, from its row
    of the dynamics; M factored for each drive's inertia alone. 0 where M is not positive. */
static int prepare(wbc_body_t *b, wbc_stack_t *s, const wbc_ask_t *ask)
{
  int ok;

  s->fs = wbc_total_mass * WBC_GRAVITY;
  (void)memcpy(s->chol, b->m, sizeof(s->chol));
  ok = (wbc_cholesky(WBC_N, WBC_N, &s->chol[0][0]) != 0) ? 1 : 0;
  if (ok != 0)
  {
    int nst = 0;

    for (int k = 0; k < 2; k++)
    {
      nst = sole_laid(b, s, k, ask->stance[k], nst);
    }
    s->nst = nst;
    for (int x = 0; x < WBC_DRIVEN; x++)
    {
      drive_row(b, s, x);
    }
  }
  return ok;
}

/** What a level is laid from, for a solve's `relay`. */
typedef struct
{
  wbc_body_t      *b;
  wbc_stack_t     *s;
  const double    *u;
  const wbc_ask_t *ask;
} lay_ctx_t;

static void relay(void *ctx, int level)
{
  /* misra-deviation(11.5): the stack's relay context, handed back through wbc_solve's void pointer */
  lay_ctx_t *c = (lay_ctx_t *)ctx;

  wbc_stack_lay_level(c->b, c->s, c->u, c->ask, level);
}

/** The levels' contributions summed into s->total; the drives' torques and loads they give. */
static void total_of(wbc_stack_t *s)
{
  for (int v = 0; v < WBC_V; v++)
  {
    s->total[v] = 0.0;
    for (int k = 0; k < WBC_LEVELS; k++)
    {
      s->total[v] += s->tau[k][v];
    }
  }
  (void)memset(s->torque, 0, sizeof(s->torque));
  for (int x = 0; x < WBC_DRIVEN; x++)
  {
    double t = s->toff[x];

    for (int v = 0; v < WBC_V; v++)
    {
      t += s->tc[x][v] * s->total[v];
    }
    s->torque[x] = t;
  }
  wbc_loads(s->torque, s->load_now);
}

static double drive_ceiling(int j, double nominal, double load, int wep)
{
  const double peak = ((wep != 0) && (nominal > 1e-9) && (load > wbc_loop[WBC_LOOP_NEAR]))
                      ? wbc_peak[wbc_driven[j]] : nominal;

  return (peak < nominal) ? nominal : peak;
}

static void stack_ceilings(wbc_stack_t *s, const wbc_ask_t *ask)
{
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    s->nominal[j] = wbc_clamp[wbc_driven[j]] * ask->derate[j];
    s->ceiling[j] = drive_ceiling(j, s->nominal[j], s->load[j], ask->wep);
  }
}

static void stack_bounds_active(wbc_stack_t *s, wbc_out_t *out)
{
  /* A bound within ACTIVE_BOUND of its edge is reported at it; GID_STANCE is internal slack. */
  int active = 0;

  out->residual = 0.0;
  (void)memset(out->guarded, 0, sizeof(out->guarded));
  for (int i = 0; i < WBC_EXTRA; i++)
  {
    out->ids[i] = -1;
  }
  for (int i = 0; i < s->ineq; i++)
  {
    double v = -s->gh[i];

    for (int m = 0; m < WBC_V; m++)
    {
      v += s->ga[i][m] * s->total[m];
    }
    out->residual = (v > out->residual) ? v : out->residual;
    if (!((v > -ACTIVE_BOUND) && (s->gid[i] < GID_STANCE)))
    {
      continue; /* off its edge, or slack of the stack's own */
    }
    out->guarded[s->gkind[i]]++;
    if (active < WBC_EXTRA)
    {
      out->ids[active] = s->gid[i];
    }
    active++;
  }
  out->held = active;
  out->passes = s->iterations;
  out->stuck = s->stuck;
}

static void stack_level_alpha(wbc_stack_t *s, wbc_out_t *out)
{
  for (int level = 0; level < 3; level++)
  {
    double worst = 0.0;

    s->relay(s->ctx, level);
    for (int i = 0; i < s->lrows; i++)
    {
      double got = 0.0;
      double nrm = 0.0;

      for (int v = 0; v < WBC_V; v++)
      {
        got += s->la[i][v] * s->total[v];
        nrm += s->la[i][v] * s->la[i][v];
      }
      got = fabs(got - s->lr[i]) / ((nrm > NORM2_EPS) ? sqrt(nrm) : 1.0);
      worst = (got > worst) ? got : worst;
    }
    out->alpha[level] = worst;
  }
}

static void stack_clamp_load(wbc_stack_t *s, const double before[WBC_DRIVEN], wbc_out_t *out)
{
  double load[WBC_DRIVEN];
  double e[WBC_N];
  double col[WBC_N];
  int    map[WBC_LINKS];

  (void)memcpy(load, s->load_now, sizeof(load));
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    if (load[j] > s->ceiling[j])
    {
      load[j] = s->ceiling[j];
    }
    if (load[j] < -s->ceiling[j])
    {
      load[j] = -s->ceiling[j];
    }
  }
  wbc_unload(load, s->torque);
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int d = 5 + wbc_driven[j];

    (void)memset(e, 0, sizeof(e));
    e[d] = 1.0;
    wbc_chol_solve(WBC_N, WBC_N, &s->chol[0][0], e, col);
    out->tau[j] = s->torque[j];
    out->over[j] = (fabs(before[j]) > (s->nominal[j] * (1.0 + 1e-6))) ? 1 : 0;
    out->load[j] = (s->nominal[j] > 1e-9) ? (fabs(load[j]) / s->nominal[j]) : 0.0;
    s->load[j] = out->load[j];
    out->jeff[j] = (col[d] > 1e-9) ? (1.0 / col[d]) : 0.0;
  }
  wbc_drive_of_link(map);
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    const int k = wbc_rods_other(map, j);

    if (k >= 0)
    {
      out->over[j] = ((out->over[j] != 0) || (out->over[k] != 0)) ? 1 : 0;
    }
  }
}

static void stack_wrenches(const wbc_stack_t *s, wbc_out_t *out)
{
  (void)memcpy(out->udot, s->total, sizeof(out->udot));
  for (int k = 0; k < 2; k++)
  {
    out->bears[k] = 0.0;
    (void)memset(out->wrench[k], 0, sizeof(out->wrench[k]));
    (void)memset(out->force[k], 0, sizeof(out->force[k]));
    if (s->standing[k] >= 0)
    {
      for (int c = 0; c < 4; c++)
      {
        const double f[3] = {s->fs * s->total[fvar(k, c, 0)], s->fs * s->total[fvar(k, c, 1)],
                             s->fs * s->total[fvar(k, c, 2)]};
        const double r[3] = {s->pcorner[k][c][0] - s->sole_p[k][0], s->pcorner[k][c][1] - s->sole_p[k][1],
                             s->pcorner[k][c][2] - s->sole_p[k][2]};

        (void)memcpy(&out->force[k][3 * c], f, (size_t)3 * sizeof(double));
        out->wrench[k][0] += (r[1] * f[2]) - (r[2] * f[1]);
        out->wrench[k][1] += (r[2] * f[0]) - (r[0] * f[2]);
        out->wrench[k][2] += (r[0] * f[1]) - (r[1] * f[0]);
        for (int i = 0; i < 3; i++)
        {
          out->wrench[k][3 + i] += f[i];
        }
      }
      out->bears[k] = out->wrench[k][4];
    }
  }
}

void wbc_stack_step(wbc_body_t *b, wbc_stack_t *s, const wbc_frame_t *base,
                    const double q[WBC_N - 6], const double u[WBC_N], const wbc_ask_t *ask,
                    wbc_out_t *out)
{
  wbc_body_pose(b, base, q);
  wbc_body_mass(b);
  wbc_body_bias(b, u);
  wbc_body_com(b, s->com, s->jcom);
  if (prepare(b, s, ask) == 0)
  {
    (void)memset(out, 0, sizeof(*out));
  }
  else
  {
    double    before[WBC_DRIVEN];
    lay_ctx_t ctx = {b, s, u, ask};

    stack_ceilings(s, ask);
    s->relay = relay;
    s->ctx = &ctx;
    wbc_stack_lay_bounds(b, s, u, ask);
    s->iterations = 0;
    s->stuck = 0;
    (void)memset(s->zb, 0, sizeof(s->zb));
    for (int v = 0; v < WBC_V; v++)
    {
      s->zb[v][v] = 1.0;
    }
    s->zm = WBC_V;
    for (int level = 0; level < WBC_LEVELS; level++)
    {
      wbc_level_solve(s, level, (level == (WBC_LEVELS - 1)) ? 1 : 0);
    }
    total_of(s);
    (void)memcpy(before, s->load_now, sizeof(before));
    stack_bounds_active(s, out);
    stack_level_alpha(s, out);
    s->ctx = NULL;
    out->clipped[0] = 1.0;
    out->clipped[1] = 1.0;
    stack_clamp_load(s, before, out);
    stack_wrenches(s, out);
  }
}
