/** wbc_gmo.c - the robot's generalized momentum observer (wbc_gmo.h). */
#include "wbc_gmo.h"
#include "wbc_gmo_factor.h"
#include "wbc_solve.h"
#include "wbc_libm_arc.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define NF WBC_GMO_F
#define NH (WBC_N - 6)
/* The observer's struct on its 64-byte lines and its indices as laid: held in wbc_gmo_laid.c. */

/** What a box with a spring in series passes on, wound `d` rad at `rel` rad/s (machine.body.gearbox's step): the
    wind-up past the play, its damping and the mesh's friction, within its cap; none across the play. */
static double passed(const wbc_gmo_t *o, int i, double d, double rel)
{
  const double past = copysign(fmax(fabs(d) - o->box_gap[i], 0.0), d);
  const double wind = (o->box_k[i] * past) + (o->box_c[i] * rel) + (o->box_mesh[i] * wbc_tanh(rel / o->mesh_rate));

  return fmin(fmax(lm_sel(past != 0.0, wind, 0.0), -o->box_shock[i]), o->box_shock[i]);
}

void wbc_gmo_felt(wbc_gmo_t *restrict o, const double quat[4], const double accel[3], const double *restrict tau,
                  const double *restrict qm, const double *restrict q, double dt)
{
  static const double gravity[3] = {0.0, -WBC_GRAVITY, 0.0};
  const double        w = quat[0];
  const double        x = quat[1];
  const double        y = quat[2];
  const double        z = quat[3];
  const double        r[9] = {1.0 - (2.0 * ((y * y) + (z * z))), 2.0 * ((x * y) - (w * z)), 2.0 * ((x * z) + (w * y)),
                              2.0 * ((x * y) + (w * z)), 1.0 - (2.0 * ((x * x) + (z * z))), 2.0 * ((y * z) - (w * x)),
                              2.0 * ((x * z) - (w * y)), 2.0 * ((y * z) + (w * x)), 1.0 - (2.0 * ((x * x) + (y * y)))};
  double              a[3];

  wbc_gmo_turned(r, accel, a);
  for (int i = 0; i < 3; i++)
  {
    o->acc[i] += dt * (a[i] + gravity[i]);
  }
  for (int i = 0; i < WBC_DRIVEN; i++)
  {
    o->tau[i] += dt * tau[o->driven_joint[i]];
  }
  /* a link turned through a spring in series: what its box passes on in its drive's place - the rotor's own
   * momentum stays in the box (the drive 37 N m, the spring nothing across its play at a walk's lift) */
  for (int i = 0; i < WBC_DRIVEN; i++)
  {
    const int    j = o->driven_joint[i];
    const double d = qm[j] - q[j];

    if (o->box_k[i] > 0.0)
    {
      const double rel = (o->wound_on * (d - o->wound[i])) / dt;

      o->tau[i] += dt * (passed(o, i, d, rel) - tau[j]);
    }
    o->wound[i] = d;
  }
  o->wound_on = 1.0;
  o->span += dt;
}

/** u' over the pass: the hinges' and the turn's by difference, the pelvis's linear in its own frame
    of the world's mean acceleration, less the frame's turning (w x v). */
static void accelerations(const wbc_gmo_t *o, const wbc_frame_t *base, const double u[WBC_N], double span, double dt,
                          double out[WBC_N])
{
  double mean[3];
  double own[3];

  for (int i = 0; i < WBC_N; i++)
  {
    out[i] = (u[i] - o->u[i]) / dt;
  }
  for (int i = 0; i < 3; i++)
  {
    mean[i] = o->acc[i] / span;
  }
  for (int i = 0; i < 3; i++)
  {
    own[i] = (base->r[i] * mean[0]) + (base->r[3 + i] * mean[1]) + (base->r[6 + i] * mean[2]);
  }
  out[3] = own[0] - ((u[1] * u[5]) - (u[2] * u[4]));
  out[4] = own[1] - ((u[2] * u[3]) - (u[0] * u[5]));
  out[5] = own[2] - ((u[0] * u[4]) - (u[1] * u[3]));
}

/** The push of the `m` that joins the set this round (`pushes`), -1 none: of those out of it (`set`) whose
    gradient, lessened by the pushing ones (`on`), passes rounding, the steepest felt, else the steepest gated. */
static int joining(wbc_gmo_t *restrict o, int m, const int *set, const int *gate, const double *g, const double *f,
                   int *on, double most)
{
  int free_ = -1;
  int held = -1;
  int pushing = 0;

  for (int y = 0; y < m; y++)
  {
    on[pushing] = y;
    pushing += (f[y] != 0.0) ? 1 : 0;
  }
  wbc_gmo_lessened(o, m, pushing, on, g, f);
  const double tol = (DBL_EPSILON * (double)NF) * most;
  double       free_w = 0.0;
  double       held_w = 0.0;

  for (int x = 0; x < m; x++)
  {
    const double wx = o->w[x];
    const int    fits = ((set[x] == 0) && (wx > tol)) ? 1 : 0;
    const int    freed = ((fits != 0) && (gate[x] == 0) && ((free_ < 0) || (wx > free_w))) ? 1 : 0;
    const int    kept = ((fits != 0) && (gate[x] != 0) && ((held < 0) || (wx > held_w))) ? 1 : 0;

    free_ = (freed != 0) ? x : free_;
    free_w = (freed != 0) ? wx : free_w;
    held = (kept != 0) ? x : held;
    held_w = (kept != 0) ? wx : held_w;
  }
  return (free_ >= 0) ? free_ : held;
}

/** Collect weighed rows, build working gate flags, zero primal/dual arrays, and gather `o->ag`. */
static int pushes_rows(wbc_gmo_t *restrict o, const double *restrict weight, int same_h, int m, int *restrict rows,
                       int *restrict gate, double *restrict g, double *restrict f, int *restrict set)
{
  int gated[NF];
  int weighed = 0;

  /* A row weighed 0, or a push f 0, adds exactly +-0 to a sum that starts at +0: left out, the same bits. */
  for (int i = 0; i < WBC_N; i++)
  {
    rows[weighed] = i;
    weighed += (weight[i] != 0.0) ? 1 : 0;
  }
  (void)memset(gated, 0, sizeof(gated));
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    for (int e = 0; e < o->edges[p]; e++)
    {
      gated[o->col[p] + e] = ((o->gated[p] != 0) || (o->speed[p] > o->still)) ? 1 : 0;
    }
  }
  for (int x = 0; x < m; x++)
  {
    gate[x] = gated[o->live[x]];
    g[x] = 0.0;
    f[x] = 0.0;
    set[x] = 0;
  }
  for (int x = m; x < WBC_GMO_LD; x++)
  {
    g[x] = 0.0;
  }
  if (same_h == 0)
  {
    for (int k = 0; k < weighed; k++)
    {
      const double *restrict ar = o->a[rows[k]];
      double *restrict       agk = o->ag[k];

      for (int x = 0; x < m; x++)
      {
        agk[x] = ar[o->live[x]];
      }
    }
  }
  return weighed;
}

/** Form working gradient `g`, normal matrix `o->h` (when `!same_h`), and maximum gradient scale. */
static double pushes_grad(wbc_gmo_t *restrict o, const double *restrict weight, const double *restrict shift,
                          int same_h, int m, int weighed, const int *restrict rows, double *restrict top_io,
                          double *restrict g)
{
  double wrow[WBC_N];
  double top = 0.0;
  double most = 0.0;

  for (int k = 0; k < weighed; k++)
  {
    const int              i = rows[k];
    const double           wk = weight[i];
    const double           dr = o->r[i] - shift[i];
    const double *restrict agk = o->ag[k];

    wrow[k] = wk;
    for (int x = 0; x < m; x++)
    {
      g[x] += (wk * agk[x]) * dr;
    }
  }
  if (same_h == 0)
  {
    top = wbc_gmo_gram(o, m, weighed, wrow);
    *top_io = top;
  }
  else
  {
    top = *top_io;
  }
  for (int x = 0; x < m; x++)
  {
    g[x] += (o->eps * top) * o->expected[o->live[x]];
    most = fmax(most, fabs(g[x]));
  }
  return most;
}

/** Run inner Lawson-Hanson nonnegative step loop after joining one push into `at`. */
static int pushes_inner(wbc_gmo_t *restrict o, const double *restrict g, int *restrict at, int *restrict set,
                        double *restrict f, double *restrict sub, double *restrict forward, double *restrict z,
                        int n_in, int *restrict solved_io)
{
  int n = n_in;
  int solved = *solved_io;

  for (int inner = 0; inner < NF; inner++)
  {
    int    out = -1;
    double step = 1.0;

    for (int x = 0; x < n; x++)
    {
      sub[x] = g[at[x]];
    }
    wbc_gmo_solve(n, o, sub, solved, forward, z);
    solved = n;
    for (int x = 0; x < n; x++)
    {
      const double was = f[at[x]];
      const double ratio = (z[x] <= 0.0) ? (was / (was - z[x])) : 1.0;

      out = (ratio < step) ? x : out;
      step = (ratio < step) ? ratio : step;
    }
    for (int x = 0; x < n; x++)
    {
      f[at[x]] += step * (z[x] - f[at[x]]);
    }
    if (out < 0)
    {
      break;
    }
    for (int x = n - 1; x >= 0; x--)
    {
      const int drop = ((x == out) || (f[at[x]] <= 0.0)) ? 1 : 0;

      f[at[x]] = (drop != 0) ? 0.0 : f[at[x]];
      set[at[x]] = (drop == 0) ? 1 : 0;
      solved = ((drop != 0) && (x < solved)) ? x : solved;
      n = (drop != 0) ? wbc_gmo_left(o, at, n, x) : n;
    }
  }
  *solved_io = solved;
  return n;
}

/** The least squares of A f = r over the rows `weight` keeps, each shifted by `shift`, every unknown of
    the robot's working set (`scoped`) pushing, in its order (Lawson-Hanson on the normal equations over
    it alone, the tie-break toward `expected` on their diagonal: what the rows cannot tell, the robot's
    soles' last pass and gravity elsewhere do): a push joins the set where it lowers the residual past
    rounding, one not felt (`gated`) or moving past `still` only where none else would, the set solved, a
    push it would pull stepped back to none and out; its factor kept as pushes join and leave
    (wbc_gmo_factor.c). */
_Static_assert((WBC_GMO_F + WBC_GMO_LANES - 1) <= WBC_GMO_LD, "a row's last block read within its padding");

static void pushes(wbc_gmo_t *restrict o, const double *restrict weight, const double *restrict shift, int same_h,
                   double *top_io)
{
  _Alignas(64) double g[WBC_GMO_LD];
  _Alignas(64) double z[NF];
  _Alignas(64) double sub[NF];
  _Alignas(64) double f[NF];
  _Alignas(64) double forward[NF];
  int                 set[NF];
  int                 at[NF];
  int                 gate[NF];
  int                 on[NF];
  int                 rows[WBC_N];
  const int           m = o->lives;
  const int           weighed = pushes_rows(o, weight, same_h, m, rows, gate, g, f, set);
  const double        most = pushes_grad(o, weight, shift, same_h, m, weighed, rows, top_io, g);
  int                 n = 0;
  int                 solved = 0;

  (void)memset(z, 0, sizeof(z));
  (void)memset(sub, 0, sizeof(sub));
  (void)memset(forward, 0, sizeof(forward));
  (void)memset(at, 0, sizeof(at));
  (void)memset(on, 0, sizeof(on));
  for (int round = 0; round < (3 * NF); round++)
  {
    const int best = joining(o, m, set, gate, g, f, on, most);

    if (best < 0)
    {
      break;
    }
    set[best] = 1;
    n = wbc_gmo_joined(o, at, n, best, o->eps * (*top_io));
    n = pushes_inner(o, g, at, set, f, sub, forward, z, n, &solved);
  }
  (void)memset(o->f, 0, sizeof(o->f));
  for (int x = 0; x < m; x++)
  {
    o->f[o->live[x]] = f[x];
  }
}

/** Perform one friction-band active-set round and report how many hinge rows crossed band boundaries. */
static int split_round(wbc_gmo_t *restrict o, const double band[NH], double weight[WBC_N], double shift[WBC_N],
                       int prev_on[NH], int have_h, double *top_io)
{
  int crossed = 0;
  int same_h = have_h;
  int on[NF];
  int pushing = 0;

  (void)memset(on, 0, sizeof(on));
  for (int h = 0; h < NH; h++)
  {
    const int on_h = (o->past[h] != 0) ? 1 : 0;

    if ((have_h != 0) && (on_h != prev_on[h]))
    {
      same_h = 0;
    }
    prev_on[h] = on_h;
    weight[6 + h] = (double)on_h;
    shift[6 + h] = (double)o->past[h] * band[h];
  }
  pushes(o, weight, shift, same_h, top_io);
  for (int x = 0; x < o->lives; x++)
  {
    const int c = o->live[x];

    on[pushing] = c;
    pushing += (o->f[c] != 0.0) ? 1 : 0;
  }
  for (int h = 0; h < NH; h++)
  {
    const double *restrict ah = o->a[6 + h];
    double                 e = o->r[6 + h];

    for (int x = 0; x < pushing; x++)
    {
      const int c = on[x];

      e -= ah[c] * o->f[c];
    }
    const int past = ((e > band[h]) ? 1 : 0) - ((e < -band[h]) ? 1 : 0);

    crossed += (past != o->past[h]) ? 1 : 0;
    o->past[h] = past;
  }
  return crossed;
}

/** The pushes with each hinge's row in its friction's band - its loss less what its speed spends
    (`slip`) - read as friction: a row within its band left out, one past it held to the band's
    edge; WBC_GMO_ROUNDS rounds from the last pass's, till none crosses. */
static void split(wbc_gmo_t *restrict o, const double th_h[NH])
{
  double weight[WBC_N];
  double shift[WBC_N];
  double band[NH];
  double top = 0.0;
  int    prev_on[NH];
  int    have_h = 0;

  for (int i = 0; i < 6; i++)
  {
    weight[i] = 1.0;
    shift[i] = 0.0;
  }
  for (int h = 0; h < NH; h++)
  {
    band[h] = o->loss[6 + h] * (1.0 - fabs(th_h[h]));
  }
  for (int round = 0; round < WBC_GMO_ROUNDS; round++)
  {
    const int crossed = split_round(o, band, weight, shift, prev_on, have_h, &top);

    have_h = 1;
    o->rounds = round + 1;
    if (crossed == 0)
    {
      break;
    }
  }
}

void wbc_gmo_step(wbc_gmo_t *restrict o, const wbc_frame_t *base, const double q[NH], const double u[WBC_N], double dt)
{
  const double span = (o->span > dt) ? o->span : dt;
  const double k = o->primed * (1.0 - wbc_exp(-o->alpha * dt));
  double       ud[WBC_N];
  double       tau[WBC_N];
  double       th[WBC_N];
  double       dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3];

  wbc_body_pose(&o->body, base, q);
  wbc_body_mass(&o->body);
  wbc_body_bias(&o->body, u);
  accelerations(o, base, u, span, dt, ud);
  for (int i = 0; i < WBC_N; i++)
  {
    th[i] = (o->loss[i] != 0.0) ? wbc_tanh(u[i] / o->slip) : 0.0;
    tau[i] = -o->loss[i] * th[i];
  }
  for (int i = 0; i < WBC_DRIVEN; i++)
  {
    tau[o->driven_at[i]] += o->tau[i] / span;
  }
  for (int i = 0; i < WBC_N; i++)
  {
    double e = (o->body.h[i] - tau[i]) - (o->rotor[i] * ud[i]);

    for (int j = 0; j < WBC_N; j++)
    {
      e += o->body.m[i][j] * ud[j];
    }
    o->r[i] += k * (e - o->r[i]);
  }
  (void)memset(o->tau, 0, sizeof(o->tau));
  (void)memset(o->acc, 0, sizeof(o->acc));
  (void)memcpy(o->u, u, sizeof(o->u));
  o->span = 0.0;
  o->primed = 1.0;
  wbc_gmo_columns(o, q, dirs);
  split(o, &th[6]);
  wbc_gmo_shared(o, dirs);
}
