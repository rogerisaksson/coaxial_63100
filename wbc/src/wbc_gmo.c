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

/* The robot's observer's hot block first and on whole 64-byte lines, each of its rows too
 * (wbc_gmo.h). */
_Static_assert(offsetof(wbc_gmo_t, a) == 0U, "the split's matrices first");
_Static_assert(((size_t)WBC_GMO_LD * sizeof(double)) % 64U == 0U, "a row of them whole 64-byte lines");
_Static_assert((offsetof(wbc_gmo_t, h) % 64U == 0U) && (offsetof(wbc_gmo_t, k) % 64U == 0U), "h and k on lines");
_Static_assert((offsetof(wbc_gmo_t, ag) % 64U == 0U) && (offsetof(wbc_gmo_t, w) % 64U == 0U), "ag and w on lines");
_Static_assert(_Alignof(wbc_gmo_t) == 64U, "the struct on a line");
#define NH (WBC_N - 6)

static const double gravity[3] = {0.0, -WBC_GRAVITY, 0.0};

static void turned(const double r[9], const double v[3], double out[3])
{
  for (int i = 0; i < 3; i++)
  {
    out[i] = r[3 * i] * v[0] + r[3 * i + 1] * v[1] + r[3 * i + 2] * v[2];
  }
}

static double dot(const double a[3], const double b[3])
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void cross3(const double a[3], const double b[3], double out[3])
{
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

static double clip01(double x)
{
  return (x < 0.0) ? 0.0 : ((x > 1.0) ? 1.0 : x);
}

/** What a box with a spring in series passes on, wound `d` rad at `rel` rad/s (machine.body.gearbox's step): the
    wind-up past the play, its damping and the mesh's friction, within its cap; none across the play. */
static double passed(const wbc_gmo_t *o, int i, double d, double rel)
{
  const double past = copysign(fmax(fabs(d) - o->box_gap[i], 0.0), d);
  const double wind = o->box_k[i] * past + o->box_c[i] * rel + o->box_mesh[i] * wbc_tanh(rel / o->mesh_rate);

  return fmin(fmax(lm_sel(past != 0.0, wind, 0.0), -o->box_shock[i]), o->box_shock[i]);
}

void wbc_gmo_felt(wbc_gmo_t *restrict o, const double quat[4], const double accel[3], const double *restrict tau,
                  const double *restrict qm, const double *restrict q, double dt)
{
  const double w = quat[0], x = quat[1], y = quat[2], z = quat[3];
  const double r[9] = {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y),
                       2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
                       2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)};
  double       a[3];

  turned(r, accel, a);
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
      const double rel = o->wound_on * (d - o->wound[i]) / dt;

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
  double mean[3], own[3];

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
    own[i] = base->r[i] * mean[0] + base->r[3 + i] * mean[1] + base->r[6 + i] * mean[2];
  }
  out[3] = own[0] - (u[1] * u[5] - u[2] * u[4]);
  out[4] = own[1] - (u[2] * u[3] - u[0] * u[5]);
  out[5] = own[2] - (u[0] * u[4] - u[1] * u[3]);
}

/** Point p's e-th push in the world: its segment's turn of it, or as laid where `world` says so. */
static void along(const wbc_gmo_t *o, int p, int e, double n[3])
{
  turned(o->body.t[o->link[p]].r, o->edge[p][e], n);
  for (int i = 0; i < 3; i++)
  {
    n[i] += o->world[p] * (o->edge[p][e][i] - n[i]);
  }
}

/** Column c of J' for a push along the world direction n at a point with Jacobian j. */
static void pushed(wbc_gmo_t *restrict o, int c, double j[6][WBC_N], const double n[3], double sign)
{
  const double n0 = n[0], n1 = n[1], n2 = n[2];

  for (int i = 0; i < WBC_N; i++)
  {
    o->a[i][c] += sign * (j[3][i] * n0 + j[4][i] * n1 + j[5][i] * n2);
  }
}

/** The closest points of the segments p1-q1 and p2-q2 (a point a segment of none), into c1, c2. */
static void closest(const double p1[3], const double q1[3], const double p2[3], const double q2[3], double c1[3],
                    double c2[3])
{
  double d1[3], d2[3], r[3], s = 0.0, t = 0.0;

  for (int i = 0; i < 3; i++)
  {
    d1[i] = q1[i] - p1[i];
    d2[i] = q2[i] - p2[i];
    r[i] = p1[i] - p2[i];
  }
  const double a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r), c = dot(d1, r), b = dot(d1, d2);
  const double denom = a * e - b * b;

  if (a > 0.0 && e > 0.0)
  {
    s = (denom > 0.0) ? clip01((b * f - c * e) / denom) : 0.0;
    t = (b * s + f) / e;
    s = (t < 0.0) ? clip01(-c / a) : ((t > 1.0) ? clip01((b - c) / a) : s);
    t = clip01(t);
  }
  else if (a > 0.0)
  {
    s = clip01(-c / a);
  }
  else if (e > 0.0)
  {
    t = clip01(f / e);
  }
  for (int i = 0; i < 3; i++)
  {
    c1[i] = p1[i] + s * d1[i];
    c2[i] = p2[i] + t * d2[i];
  }
}

/** A point of the world in `link`'s frame. */
static void own(const wbc_body_t *b, int link, const double x[3], double out[3])
{
  const double *r = b->t[link].r, *p = b->t[link].p;
  const double  d[3] = {x[0] - p[0], x[1] - p[1], x[2] - p[2]};

  for (int i = 0; i < 3; i++)
  {
    out[i] = r[i] * d[0] + r[3 + i] * d[1] + r[6 + i] * d[2];
  }
}

/** The robot's pairs staged (`list`, `listed`) in their order: those whose capsules' spheres - about
    each axis's middle, half its length and its radius - come within the robot's envelope, every one
    where `whole` says so; its capsules' ends `ends` kept as staged. A sphere holds its capsule:
    a pair left out is an envelope apart. */
static void stage(wbc_gmo_t *o, double ends[][2][3])
{
  double    mid[WBC_GMO_CAPSULES][3] = {{0.0}}, reach[WBC_GMO_CAPSULES] = {0.0};
  const int ncap = (o->capsules < 0)
                     ? 0
                     : ((o->capsules < WBC_GMO_CAPSULES) ? o->capsules : WBC_GMO_CAPSULES);

  for (int c = 0; c < ncap; c++)
  {
    double d[3];

    for (int i = 0; i < 3; i++)
    {
      mid[c][i] = 0.5 * (ends[c][0][i] + ends[c][1][i]);
      d[i] = ends[c][1][i] - ends[c][0][i];
    }
    reach[c] = 0.5 * sqrt(dot(d, d)) + o->capsule_r[c];
  }
  o->listed = 0;
  for (int k = 0; (k < o->pairs) && (k < WBC_GMO_PAIRS); k++)
  {
    const int c1 = o->pair[k][0], c2 = o->pair[k][1];

    if ((c1 < 0) || (c1 >= ncap) || (c2 < 0) || (c2 >= ncap))
    {
      continue;
    }
    const double d[3] = {mid[c2][0] - mid[c1][0], mid[c2][1] - mid[c1][1], mid[c2][2] - mid[c1][2]};

    o->list[o->listed] = k;
    o->listed += o->whole | (sqrt(dot(d, d)) - reach[c1] - reach[c2] < o->horizon);
  }
  if (ncap > 0)
  {
    memcpy(o->staged, ends, (size_t)ncap * sizeof ends[0]);
  }
  o->stagings++;
}

/** The robot's capsules touching, the deepest WBC_GMO_TOUCH: each one's column, pushed apart along the
    line between their axes' closest points at the middle of their overlap. Searched among the pairs
    staged (`stage`), restaged once any capsule's end has moved a quarter of the robot's envelope: a pair
    left out stays half of it apart, so the touches are every pair's. */
static void touches(wbc_gmo_t *restrict o)
{
  _Alignas(64) double j[6][WBC_N], ends[WBC_GMO_CAPSULES][2][3] = {{{0.0}}};
  double              lo[WBC_GMO_CAPSULES][3], hi[WBC_GMO_CAPSULES][3];
  double              best_s1[WBC_GMO_TOUCH][3], best_s2[WBC_GMO_TOUCH][3];
  double              depth[WBC_GMO_TOUCH], moved = 0.0;

  for (int c = 0; (c < o->capsules) && (c < WBC_GMO_CAPSULES); c++)
  {
    wbc_body_point(&o->body, o->capsule_link[c], o->capsule_a[c], ends[c][0]);
    wbc_body_point(&o->body, o->capsule_link[c], o->capsule_b[c], ends[c][1]);
    for (int i = 0; i < 3; i++)
    {
      const double e0 = ends[c][0][i], e1 = ends[c][1][i];

      lo[c][i] = (e0 < e1) ? e0 : e1;
      hi[c][i] = (e0 > e1) ? e0 : e1;
    }
    for (int e = 0; e < 2; e++)
    {
      const double d[3] = {ends[c][e][0] - o->staged[c][e][0], ends[c][e][1] - o->staged[c][e][1],
                           ends[c][e][2] - o->staged[c][e][2]};

      moved = fmax(moved, dot(d, d));
    }
  }
  if (o->whole || o->stagings == 0 || moved >= 0.0625 * o->horizon * o->horizon)
  {
    stage(o, ends);
  }
  for (int t = 0; t < WBC_GMO_TOUCH; t++)
  {
    o->touched[t] = -1;
    depth[t] = 0.0;
  }
  {
    int worst = 0;

    for (int x = 0; x < o->listed; x++)
    {
      const int    k = o->list[x], c1 = o->pair[k][0], c2 = o->pair[k][1];
      const double r_sum = o->capsule_r[c1] + o->capsule_r[c2];
      const double need = r_sum + depth[worst];
      const double lim = r_sum + 1e-9;
      double       s1[3], s2[3], d[3];

      if (need <= 0.0)
      {
        continue;
      }
      if ((lo[c1][0] - hi[c2][0] > lim) || (lo[c2][0] - hi[c1][0] > lim)
          || (lo[c1][1] - hi[c2][1] > lim) || (lo[c2][1] - hi[c1][1] > lim)
          || (lo[c1][2] - hi[c2][2] > lim) || (lo[c2][2] - hi[c1][2] > lim))
      {
        continue;
      }
      closest(ends[c1][0], ends[c1][1], ends[c2][0], ends[c2][1], s1, s2);
      for (int i = 0; i < 3; i++)
      {
        d[i] = s2[i] - s1[i];
      }
      const double d2 = dot(d, d);

      if (d2 <= 0.0 || d2 >= (need * need) * (1.0 + 1e-12))
      {
        continue;
      }
      const double gap = sqrt(d2) - r_sum;

      if (gap < depth[worst])
      {
        depth[worst] = gap;
        o->touched[worst] = k;
        for (int i = 0; i < 3; i++)
        {
          best_s1[worst][i] = s1[i];
          best_s2[worst][i] = s2[i];
        }
        worst = 0;
        for (int t = 1; t < WBC_GMO_TOUCH; t++)
        {
          worst = (depth[t] > depth[worst]) ? t : worst;
        }
      }
    }
  }
  for (int t = 0; t < WBC_GMO_TOUCH; t++)
  {
    const int c = o->pushes + NH + t, k = o->touched[t];

    if (k < 0)
    {
      continue;
    }
    const int     c1 = o->pair[k][0], c2 = o->pair[k][1];
    const double *s1 = best_s1[t], *s2 = best_s2[t];
    double        n[3], x[3], local[3];

    for (int i = 0; i < 3; i++)
    {
      n[i] = s2[i] - s1[i];
    }
    const double len = sqrt(dot(n, n));

    for (int i = 0; i < 3; i++)
    {
      n[i] /= len;
      x[i] = s1[i] + n[i] * (o->capsule_r[c1] + 0.5 * depth[t]);
    }
    own(&o->body, o->capsule_link[c2], x, local);
    wbc_body_jacobian(&o->body, o->capsule_link[c2], local, j);
    pushed(o, c, j, n, 1.0);
    own(&o->body, o->capsule_link[c1], x, local);
    wbc_body_jacobian(&o->body, o->capsule_link[c1], local, j);
    pushed(o, c, j, n, -1.0);
  }
}

/** Each point's push as gravity would have it, N (`prior`): the robot's weight over the points as
    far as each presses up (`upright` of its pushes' mean's cosine with the vertical), lies low
    (less its height over the robot's lowest point in `reach`s) and stands still (less its speed in
    `still`s), a softmax; even over a point's edges into `expected` - the robot's soles' points
    there their last pass's pushes. */
static void expect(wbc_gmo_t *o, const double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{
  double logit[WBC_GMO_POINTS], lowest = o->at[0][1], top = -INFINITY, sum = 0.0;

  for (int p = 1; p < WBC_GMO_POINTS; p++)
  {
    lowest = fmin(lowest, o->at[p][1]);
  }
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    double mean[3] = {0.0, 0.0, 0.0};

    for (int e = 0; e < o->edges[p]; e++)
    {
      const double *n = dirs[p][e];

      for (int i = 0; i < 3; i++)
      {
        mean[i] += n[i];
      }
    }
    logit[p] = o->upright * fmax(mean[1] / sqrt(dot(mean, mean)), 0.0) - (o->at[p][1] - lowest) / o->reach
               - o->speed[p] / o->still;
    top = fmax(top, logit[p]);
  }
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    o->prior[p] = wbc_exp(logit[p] - top);
    sum += o->prior[p];
  }
  memset(o->expected, 0, sizeof o->expected);
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    o->prior[p] *= o->weight / sum;
    for (int e = 0; e < o->edges[p]; e++)
    {
      const int a = o->col[p] + e;

      o->expected[a] = o->soled[p] ? o->f[a] : o->prior[p] / o->edges[p];
    }
  }
}

/** The robot's working set this pass (`live`, `lives`), the unknowns that can push in their order:
    every point's, a hinge's on its stop, a touch found; all of them where `whole` says so. A column of
    zeros never joins the split nor moves a sum: the rest left out, the same bits. */
static void scoped(wbc_gmo_t *o)
{
  int n = 0;

  for (int c = 0; c < NF; c++)
  {
    const int h = c - o->pushes, t = h - NH;
    const int stop = (h >= 0) && (h < NH) && (o->a[6 + h][c] != 0.0);
    const int touch = (t >= 0) && (t < WBC_GMO_TOUCH) && (o->touched[t] >= 0);

    o->live[n] = c;
    n += o->whole | (c < o->pushes) | stop | touch;
  }
  o->lives = n;
}

/** Each unknown's column of J': a point's edges along their directions; a hinge on its stop pushed
    off it; the robot's capsules touching. */
static void columns(wbc_gmo_t *restrict o, const double *restrict q, double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{
  const wbc_body_t *restrict b = &o->body;
  const double *restrict     r0 = b->t[0].r;
  double                     cols[WBC_N][3];
  int                        idx[WBC_N], anc[WBC_LINKS];

  memset(o->a, 0, sizeof o->a);
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    double    v[3] = {0.0, 0.0, 0.0}, d[3];
    const int link = o->link[p];
    int       depth = 0, nc = 6;

    wbc_body_point(b, link, o->local[p], o->at[p]);
    for (int k = 0; k < 3; k++)
    {
      d[k] = o->at[p][k] - b->t[0].p[k];
    }
    for (int c = 0; c < 3; c++)
    {
      const double e[3] = {r0[c], r0[3 + c], r0[6 + c]};

      cross3(e, d, cols[c]);
      idx[c] = c;
      cols[3 + c][0] = e[0];
      cols[3 + c][1] = e[1];
      cols[3 + c][2] = e[2];
      idx[3 + c] = 3 + c;
    }
    for (int k = link; k > 0; k = wbc_parent[k])
    {
      anc[depth++] = k;
    }
    for (int t = depth - 1; t >= 0; t--)
    {
      const int k = anc[t];

      for (int n = 0; n < 3; n++)
      {
        d[n] = o->at[p][n] - b->anchor[k][n];
      }
      cross3(b->axis[k], d, cols[nc]);
      idx[nc] = 5 + k;
      nc++;
    }
    for (int e = 0; e < o->edges[p]; e++)
    {
      const int c = o->col[p] + e;

      along(o, p, e, dirs[p][e]);
      const double n0 = dirs[p][e][0], n1 = dirs[p][e][1], n2 = dirs[p][e][2];

      for (int t = 0; t < nc; t++)
      {
        o->a[idx[t]][c] += cols[t][0] * n0 + cols[t][1] * n1 + cols[t][2] * n2;
      }
    }
    for (int t = 0; t < nc; t++)
    {
      const double ui = o->u[idx[t]];

      v[0] += cols[t][0] * ui;
      v[1] += cols[t][1] * ui;
      v[2] += cols[t][2] * ui;
    }
    double w[3] = {v[0] - o->slide[0], v[1] - o->slide[1], v[2] - o->slide[2]};

    o->speed[p] = fmin(sqrt(dot(v, v)), sqrt(dot(w, w)));
  }
  expect(o, dirs);
  for (int h = 0; h < NH; h++)
  {
    o->a[6 + h][o->pushes + h] = o->stopped[h] * ((q[h] <= o->stop_lo[h]) - (q[h] >= o->stop_hi[h]));
  }
  touches(o);
  scoped(o);
}

/** The least squares of A f = r over the rows `weight` keeps, each shifted by `shift`, every unknown of
    the robot's working set (`scoped`) pushing, in its order (Lawson-Hanson on the normal equations over
    it alone, the tie-break toward `expected` on their diagonal: what the rows cannot tell, the robot's
    soles' last pass and gravity elsewhere do): a push joins the set where it lowers the residual past
    rounding, one not felt (`gated`) or moving past `still` only where none else would, the set solved, a
    push it would pull stepped back to none and out; its factor kept as pushes join and leave
    (wbc_gmo_factor.c). */
_Static_assert(WBC_GMO_F + WBC_GMO_LANES - 1 <= WBC_GMO_LD, "a row's last block read within its padding");

static void pushes(wbc_gmo_t *restrict o, const double *restrict weight, const double *restrict shift, int same_h,
                   double *top_io)
{
  _Alignas(64) double g[WBC_GMO_LD] = {0}, z[NF] = {0}, sub[NF] = {0}, f[NF] = {0}, forward[NF] = {0};
  int                 set[NF] = {0}, at[NF] = {0}, gate[NF] = {0}, gated[NF] = {0}, on[NF] = {0};
  const int     m = o->lives;
  int           rows[WBC_N], weighed = 0;
  double        top = 0.0, most = 0.0, wrow[WBC_N];

  /* A row weighed 0, or a push f 0, adds exactly +-0 to a sum that starts at +0: left out, the same bits. */
  for (int i = 0; i < WBC_N; i++)
  {
    rows[weighed] = i;
    weighed += weight[i] != 0.0;
  }
  memset(gated, 0, sizeof gated);
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    for (int e = 0; e < o->edges[p]; e++)
    {
      gated[o->col[p] + e] = o->gated[p] || (o->speed[p] > o->still);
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
  if (!same_h)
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
  for (int k = 0; k < weighed; k++)
  {
    const int              i = rows[k];
    const double           wk = weight[i], dr = o->r[i] - shift[i];
    const double *restrict agk = o->ag[k];

    wrow[k] = wk;
    for (int x = 0; x < m; x++)
    {
      g[x] += (wk * agk[x]) * dr;
    }
  }
  if (!same_h)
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
    g[x] += o->eps * top * o->expected[o->live[x]];
    most = fmax(most, fabs(g[x]));
  }
  int n = 0, solved = 0;

  for (int round = 0; round < 3 * NF; round++)
  {
    int free_ = -1, held = -1, pushing = 0;

    for (int y = 0; y < m; y++)
    {
      on[pushing] = y;
      pushing += f[y] != 0.0;
    }
    wbc_gmo_lessened(o, m, pushing, on, g, f);
    const double tol = DBL_EPSILON * NF * most;
    double       free_w = 0.0, held_w = 0.0;

    for (int x = 0; x < m; x++)
    {
      const double wx = o->w[x];
      const int    fits = !set[x] && wx > tol;
      const int    freed = fits && !gate[x] && (free_ < 0 || wx > free_w);
      const int    kept = fits && gate[x] && (held < 0 || wx > held_w);

      free_ = freed ? x : free_;
      free_w = freed ? wx : free_w;
      held = kept ? x : held;
      held_w = kept ? wx : held_w;
    }
    const int best = (free_ >= 0) ? free_ : held;

    if (best < 0)
    {
      break;
    }
    set[best] = 1;
    n = wbc_gmo_joined(o, at, n, best, o->eps * top);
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
        const double was = f[at[x]], ratio = (z[x] <= 0.0) ? was / (was - z[x]) : 1.0;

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
        const int drop = (x == out) || (f[at[x]] <= 0.0);

        f[at[x]] = drop ? 0.0 : f[at[x]];
        set[at[x]] = !drop;
        solved = (drop && x < solved) ? x : solved;
        n = drop ? wbc_gmo_left(o, at, n, x) : n;
      }
    }
  }
  memset(o->f, 0, sizeof o->f);
  for (int x = 0; x < m; x++)
  {
    o->f[o->live[x]] = f[x];
  }
}

/** The pushes with each hinge's row in its friction's band - its loss less what its speed spends
    (`slip`) - read as friction: a row within its band left out, one past it held to the band's
    edge; WBC_GMO_ROUNDS rounds from the last pass's, till none crosses. */
static void split(wbc_gmo_t *restrict o, const double th_h[NH])
{
  double weight[WBC_N], shift[WBC_N], band[NH], top = 0.0;
  int    prev_on[NH], have_h = 0;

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
    int crossed = 0, same_h = have_h;

    for (int h = 0; h < NH; h++)
    {
      const int on_h = o->past[h] != 0;

      if (have_h && (on_h != prev_on[h]))
      {
        same_h = 0;
      }
      prev_on[h] = on_h;
      weight[6 + h] = (double)on_h;
      shift[6 + h] = o->past[h] * band[h];
    }
    pushes(o, weight, shift, same_h, &top);
    have_h = 1;
    int on[NF] = {0}, pushing = 0;

    for (int x = 0; x < o->lives; x++)
    {
      const int c = o->live[x];

      on[pushing] = c;
      pushing += (o->f[c] != 0.0);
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
      const int past = (e > band[h]) - (e < -band[h]);

      crossed += past != o->past[h];
      o->past[h] = past;
    }
    o->rounds = round + 1;
    if (!crossed)
    {
      break;
    }
  }
}

/** Each manifold's normal force: a point's edges summed in the world, along each of its manifolds'
    normals, pushing. */
static void shared(wbc_gmo_t *restrict o, const double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{
  memset(o->force, 0, sizeof o->force);
  for (int s = 0; s < WBC_GMO_SHARES; s++)
  {
    const int p = o->share_point[s], c = o->col[p];
    double    world[3] = {0.0, 0.0, 0.0}, axis[3];

    for (int e = 0; e < o->edges[p]; e++)
    {
      const double *n = dirs[p][e];

      for (int i = 0; i < 3; i++)
      {
        world[i] += o->f[c + e] * n[i];
      }
    }
    turned(o->body.t[o->share_link[s]].r, o->share_axis[s], axis);
    o->force[o->share_manifold[s]] += fmax(dot(world, axis), 0.0);
  }
}

void wbc_gmo_step(wbc_gmo_t *restrict o, const wbc_frame_t *base, const double q[NH], const double u[WBC_N], double dt)
{
  const double span = o->span > dt ? o->span : dt;
  const double k = o->primed * (1.0 - wbc_exp(-o->alpha * dt));
  double       ud[WBC_N], tau[WBC_N], th[WBC_N], dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3];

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
    double e = (o->body.h[i] - tau[i]) - o->rotor[i] * ud[i];

    for (int j = 0; j < WBC_N; j++)
    {
      e += o->body.m[i][j] * ud[j];
    }
    o->r[i] += k * (e - o->r[i]);
  }
  memset(o->tau, 0, sizeof o->tau);
  memset(o->acc, 0, sizeof o->acc);
  memcpy(o->u, u, sizeof o->u);
  o->span = 0.0;
  o->primed = 1.0;
  columns(o, q, dirs);
  split(o, th + 6);
  shared(o, dirs);
}
