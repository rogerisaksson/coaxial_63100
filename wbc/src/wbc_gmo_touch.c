/** wbc_gmo_touch.c - observer capsule touches, columns, scope, and manifold normal shares. */
#include "wbc_gmo_factor.h"
#include "wbc_libm_arc.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define NF WBC_GMO_F
#define NH (WBC_N - 6)

/** Point p's e-th push in the world: its segment's turn of it, or as laid where `world` says so. */
static void along(const wbc_gmo_t *o, int p, int e, double n[3])
{
  wbc_gmo_turned(o->body.t[o->link[p]].r, o->edge[p][e], n);
  for (int i = 0; i < 3; i++)
  {
    n[i] += (double)o->world[p] * (o->edge[p][e][i] - n[i]);
  }
}

/** Column c of J' for a push along the world direction n at a point with Jacobian j. */
static void pushed(wbc_gmo_t *restrict o, int c, double j[6][WBC_N], const double n[3], double sign)
{
  const double n0 = n[0];
  const double n1 = n[1];
  const double n2 = n[2];

  for (int i = 0; i < WBC_N; i++)
  {
    o->a[i][c] += sign * ((j[3][i] * n0) + (j[4][i] * n1) + (j[5][i] * n2));
  }
}

/** The closest points of the segments p1-q1 and p2-q2 (a point a segment of none), into c1, c2. */
static void closest(const double p1[3], const double q1[3], const double p2[3], const double q2[3], double c1[3],
                    double c2[3])
{
  double d1[3];
  double d2[3];
  double r[3];
  double s = 0.0;
  double t = 0.0;

  for (int i = 0; i < 3; i++)
  {
    d1[i] = q1[i] - p1[i];
    d2[i] = q2[i] - p2[i];
    r[i] = p1[i] - p2[i];
  }
  const double a = wbc_gmo_dot(d1, d1);
  const double e = wbc_gmo_dot(d2, d2);
  const double f = wbc_gmo_dot(d2, r);
  const double c = wbc_gmo_dot(d1, r);
  const double b = wbc_gmo_dot(d1, d2);
  const double denom = (a * e) - (b * b);

  if ((a > 0.0) && (e > 0.0))
  {
    s = (denom > 0.0) ? wbc_gmo_clip01(((b * f) - (c * e)) / denom) : 0.0;
    t = ((b * s) + f) / e;
    s = (t < 0.0) ? wbc_gmo_clip01(-c / a) : ((t > 1.0) ? wbc_gmo_clip01((b - c) / a) : s);
    t = wbc_gmo_clip01(t);
  }
  else if (a > 0.0)
  {
    s = wbc_gmo_clip01(-c / a);
  }
  else if (e > 0.0)
  {
    t = wbc_gmo_clip01(f / e);
  }
  else
  {
    s = 0.0;
  }
  for (int i = 0; i < 3; i++)
  {
    c1[i] = p1[i] + (s * d1[i]);
    c2[i] = p2[i] + (t * d2[i]);
  }
}

/** A point of the world in `link`'s frame. */
static void own(const wbc_body_t *b, int link, const double x[3], double out[3])
{
  const double *r = b->t[link].r;
  const double *p = b->t[link].p;
  const double  d[3] = {x[0] - p[0], x[1] - p[1], x[2] - p[2]};

  for (int i = 0; i < 3; i++)
  {
    out[i] = (r[i] * d[0]) + (r[3 + i] * d[1]) + (r[6 + i] * d[2]);
  }
}

/** The robot's pairs staged (`list`, `listed`) in their order: those whose capsules' spheres - about
    each axis's middle, half its length and its radius - come within the robot's envelope, every one
    where `whole` says so; its capsules' ends `ends` kept as staged. A sphere holds its capsule:
    a pair left out is an envelope apart. */
static void stage(wbc_gmo_t *o, double ends[][2][3])
{
  double    mid[WBC_GMO_CAPSULES][3];
  double    reach[WBC_GMO_CAPSULES];
  const int ncap = (o->capsules < 0)
                     ? 0
                     : ((o->capsules < WBC_GMO_CAPSULES) ? o->capsules : WBC_GMO_CAPSULES);

  (void)memset(mid, 0, sizeof(mid));
  (void)memset(reach, 0, sizeof(reach));
  for (int c = 0; c < ncap; c++)
  {
    double d[3];

    for (int i = 0; i < 3; i++)
    {
      mid[c][i] = 0.5 * (ends[c][0][i] + ends[c][1][i]);
      d[i] = ends[c][1][i] - ends[c][0][i];
    }
    reach[c] = (0.5 * sqrt(wbc_gmo_dot(d, d))) + o->capsule_r[c];
  }
  o->listed = 0;
  for (int k = 0; (k < o->pairs) && (k < WBC_GMO_PAIRS); k++)
  {
    const int c1 = o->pair[k][0];
    const int c2 = o->pair[k][1];

    if ((c1 < 0) || (c1 >= ncap) || (c2 < 0) || (c2 >= ncap))
    {
      continue;
    }
    const double d[3] = {mid[c2][0] - mid[c1][0], mid[c2][1] - mid[c1][1], mid[c2][2] - mid[c1][2]};
    const int    in_env = ((sqrt(wbc_gmo_dot(d, d)) - reach[c1] - reach[c2]) < o->horizon) ? 1 : 0;

    o->list[o->listed] = k;
    o->listed += ((o->whole != 0) || (in_env != 0)) ? 1 : 0;
  }
  if (ncap > 0)
  {
    (void)memcpy(o->staged, ends, (size_t)ncap * sizeof(ends[0]));
  }
  o->stagings++;
}

/** Update capsule endpoints, bounding boxes, and staged pairs if any endpoint shifted a quarter horizon. */
static void capsule_bounds(wbc_gmo_t *restrict o, double ends[WBC_GMO_CAPSULES][2][3],
                           double lo[WBC_GMO_CAPSULES][3], double hi[WBC_GMO_CAPSULES][3])
{
  double moved = 0.0;

  for (int c = 0; (c < o->capsules) && (c < WBC_GMO_CAPSULES); c++)
  {
    wbc_body_point(&o->body, o->capsule_link[c], o->capsule_a[c], ends[c][0]);
    wbc_body_point(&o->body, o->capsule_link[c], o->capsule_b[c], ends[c][1]);
    for (int i = 0; i < 3; i++)
    {
      const double e0 = ends[c][0][i];
      const double e1 = ends[c][1][i];

      lo[c][i] = (e0 < e1) ? e0 : e1;
      hi[c][i] = (e0 > e1) ? e0 : e1;
    }
    for (int e = 0; e < 2; e++)
    {
      const double d[3] = {ends[c][e][0] - o->staged[c][e][0], ends[c][e][1] - o->staged[c][e][1],
                           ends[c][e][2] - o->staged[c][e][2]};

      moved = fmax(moved, wbc_gmo_dot(d, d));
    }
  }
  if ((o->whole != 0) || (o->stagings == 0) || (moved >= ((0.0625 * o->horizon) * o->horizon)))
  {
    stage(o, ends);
  }
}

/** Find up to `WBC_GMO_TOUCH` deepest overlapping staged capsule pairs. */
static void touch_pairs(wbc_gmo_t *restrict o, const double ends[WBC_GMO_CAPSULES][2][3],
                        const double lo[WBC_GMO_CAPSULES][3], const double hi[WBC_GMO_CAPSULES][3],
                        double best_s1[WBC_GMO_TOUCH][3], double best_s2[WBC_GMO_TOUCH][3],
                        double depth[WBC_GMO_TOUCH])
{
  int worst = 0;

  for (int x = 0; x < o->listed; x++)
  {
    const int    k = o->list[x];
    const int    c1 = o->pair[k][0];
    const int    c2 = o->pair[k][1];
    const double r_sum = o->capsule_r[c1] + o->capsule_r[c2];
    const double need = r_sum + depth[worst];
    const double lim = r_sum + 1e-9;
    double       s1[3];
    double       s2[3];
    double       d[3];

    if (need <= 0.0)
    {
      continue;
    }
    if (((lo[c1][0] - hi[c2][0]) > lim) || ((lo[c2][0] - hi[c1][0]) > lim)
        || ((lo[c1][1] - hi[c2][1]) > lim) || ((lo[c2][1] - hi[c1][1]) > lim)
        || ((lo[c1][2] - hi[c2][2]) > lim) || ((lo[c2][2] - hi[c1][2]) > lim))
    {
      continue;
    }
    closest(ends[c1][0], ends[c1][1], ends[c2][0], ends[c2][1], s1, s2);
    for (int i = 0; i < 3; i++)
    {
      d[i] = s2[i] - s1[i];
    }
    const double d2 = wbc_gmo_dot(d, d);

    if ((d2 <= 0.0) || (d2 >= ((need * need) * (1.0 + 1e-12))))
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

/** Add separating J' columns for each recorded capsule overlap. */
static void touch_apply(wbc_gmo_t *restrict o, const double best_s1[WBC_GMO_TOUCH][3],
                        const double best_s2[WBC_GMO_TOUCH][3], const double depth[WBC_GMO_TOUCH])
{
  _Alignas(64) double j[6][WBC_N];

  for (int t = 0; t < WBC_GMO_TOUCH; t++)
  {
    const int c = o->pushes + NH + t;
    const int k = o->touched[t];

    if (k < 0)
    {
      continue;
    }
    const int     c1 = o->pair[k][0];
    const int     c2 = o->pair[k][1];
    const double *s1 = best_s1[t];
    const double *s2 = best_s2[t];
    double        n[3];
    double        x[3];
    double        local[3];

    for (int i = 0; i < 3; i++)
    {
      n[i] = s2[i] - s1[i];
    }
    const double len = sqrt(wbc_gmo_dot(n, n));

    for (int i = 0; i < 3; i++)
    {
      n[i] /= len;
      x[i] = s1[i] + (n[i] * (o->capsule_r[c1] + (0.5 * depth[t])));
    }
    own(&o->body, o->capsule_link[c2], x, local);
    wbc_body_jacobian(&o->body, o->capsule_link[c2], local, j);
    pushed(o, c, j, n, 1.0);
    own(&o->body, o->capsule_link[c1], x, local);
    wbc_body_jacobian(&o->body, o->capsule_link[c1], local, j);
    pushed(o, c, j, n, -1.0);
  }
}

/** The robot's capsules touching, the deepest WBC_GMO_TOUCH: each one's column, pushed apart along the
    line between their axes' closest points at the middle of their overlap. Searched among the pairs
    staged (`stage`), restaged once any capsule's end has moved a quarter of the robot's envelope: a pair
    left out stays half of it apart, so the touches are every pair's. */
static void touches(wbc_gmo_t *restrict o)
{
  double ends[WBC_GMO_CAPSULES][2][3];
  double lo[WBC_GMO_CAPSULES][3];
  double hi[WBC_GMO_CAPSULES][3];
  double best_s1[WBC_GMO_TOUCH][3];
  double best_s2[WBC_GMO_TOUCH][3];
  double depth[WBC_GMO_TOUCH];

  (void)memset(ends, 0, sizeof(ends));
  capsule_bounds(o, ends, lo, hi);
  for (int t = 0; t < WBC_GMO_TOUCH; t++)
  {
    o->touched[t] = -1;
    depth[t] = 0.0;
  }
  touch_pairs(o, ends, lo, hi, best_s1, best_s2, depth);
  touch_apply(o, best_s1, best_s2, depth);
}

/** Each point's push as gravity would have it, N (`prior`): the robot's weight over the points as
    far as each presses up (`upright` of its pushes' mean's cosine with the vertical), lies low
    (less its height over the robot's lowest point in `reach`s) and stands still (less its speed in
    `still`s), a softmax; even over a point's edges into `expected` - the robot's soles' points
    there their last pass's pushes. */
static void expect(wbc_gmo_t *o, const double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{
  double logit[WBC_GMO_POINTS];
  double lowest = o->at[0][1];
  double top = -INFINITY;
  double sum = 0.0;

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
    logit[p] = (o->upright * fmax(mean[1] / sqrt(wbc_gmo_dot(mean, mean)), 0.0))
               - ((o->at[p][1] - lowest) / o->reach) - (o->speed[p] / o->still);
    top = fmax(top, logit[p]);
  }
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    o->prior[p] = wbc_exp(logit[p] - top);
    sum += o->prior[p];
  }
  (void)memset(o->expected, 0, sizeof(o->expected));
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    o->prior[p] *= o->weight / sum;
    for (int e = 0; e < o->edges[p]; e++)
    {
      const int a = o->col[p] + e;

      o->expected[a] = (o->soled[p] != 0) ? o->f[a] : (o->prior[p] / (double)o->edges[p]);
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
    const int h = c - o->pushes;
    const int t = h - NH;
    const int stop = ((h >= 0) && (h < NH) && (o->a[6 + h][c] != 0.0)) ? 1 : 0;
    const int touch = ((t >= 0) && (t < WBC_GMO_TOUCH) && (o->touched[t] >= 0)) ? 1 : 0;
    const int keep = ((o->whole != 0) || (c < o->pushes) || (stop != 0) || (touch != 0)) ? 1 : 0;

    o->live[n] = c;
    n += keep;
  }
  o->lives = n;
}

/** Build spatial point Jacobian columns `cols` and row indices `idx` for point `p` on `link`. */
static int point_jac(wbc_gmo_t *restrict o, int p, int link, double cols[WBC_N][3], int idx[WBC_N])
{ /* measured(FN_AOS): a link's frame is one value (R, p): as a structure of arrays its centre's loop took 48.6 ns for 26.4, its points' 62.6 for 66.1 (30 links, gcc -O3) */
  const wbc_body_t *restrict b = &o->body;
  const double *restrict     r0 = b->t[0].r;
  double                     d[3];
  int                        anc[WBC_LINKS];
  int                        depth = 0;
  int                        nc = 6;

  wbc_body_point(b, link, o->local[p], o->at[p]);
  for (int k = 0; k < 3; k++)
  {
    d[k] = o->at[p][k] - b->t[0].p[k];
  }
  for (int c = 0; c < 3; c++)
  {
    const double e[3] = {r0[c], r0[3 + c], r0[6 + c]};

    wbc_gmo_cross3(e, d, cols[c]);
    idx[c] = c;
    cols[3 + c][0] = e[0];
    cols[3 + c][1] = e[1];
    cols[3 + c][2] = e[2];
    idx[3 + c] = 3 + c;
  }
  for (int k = link; k > 0; k = wbc_parent[k])
  {
    anc[depth] = k;
    depth++;
  }
  for (int t = depth - 1; t >= 0; t--)
  {
    const int k = anc[t];

    for (int n = 0; n < 3; n++)
    {
      d[n] = o->at[p][n] - b->anchor[k][n];
    }
    wbc_gmo_cross3(b->axis[k], d, cols[nc]);
    idx[nc] = 5 + k;
    nc++;
  }
  return nc;
}

/** Accumulate edge push columns of `J'` and world point speed for point `p`. */
static void point_edges(wbc_gmo_t *restrict o, int p, const double cols[WBC_N][3], const int idx[WBC_N], int nc,
                        double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{
  double v[3] = {0.0, 0.0, 0.0};

  for (int e = 0; e < o->edges[p]; e++)
  {
    const int c = o->col[p] + e;

    along(o, p, e, dirs[p][e]);
    const double n0 = dirs[p][e][0];
    const double n1 = dirs[p][e][1];
    const double n2 = dirs[p][e][2];

    for (int t = 0; t < nc; t++)
    {
      o->a[idx[t]][c] += (cols[t][0] * n0) + (cols[t][1] * n1) + (cols[t][2] * n2);
    }
  }
  for (int t = 0; t < nc; t++)
  {
    const double ui = o->u[idx[t]];

    v[0] += cols[t][0] * ui;
    v[1] += cols[t][1] * ui;
    v[2] += cols[t][2] * ui;
  }
  const double w[3] = {v[0] - o->slide[0], v[1] - o->slide[1], v[2] - o->slide[2]};

  o->speed[p] = fmin(sqrt(wbc_gmo_dot(v, v)), sqrt(wbc_gmo_dot(w, w)));
}

/** Each unknown's column of J': a point's edges along their directions; a hinge on its stop pushed
    off it; the robot's capsules touching. */
static void columns(wbc_gmo_t *restrict o, const double *restrict q, double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{
  double cols[WBC_N][3];
  int    idx[WBC_N];

  (void)memset(o->a, 0, sizeof(o->a));
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    const int nc = point_jac(o, p, o->link[p], cols, idx);

    point_edges(o, p, cols, idx, nc, dirs);
  }
  expect(o, dirs);
  for (int h = 0; h < NH; h++)
  {
    const int sign = ((q[h] <= o->stop_lo[h]) ? 1 : 0) - ((q[h] >= o->stop_hi[h]) ? 1 : 0);

    o->a[6 + h][o->pushes + h] = (double)o->stopped[h] * (double)sign;
  }
  touches(o);
  scoped(o);
}

void wbc_gmo_columns(wbc_gmo_t *restrict o, const double *restrict q,
                     double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{
  columns(o, q, dirs);
}

/** Each manifold's normal force: a point's edges summed in the world, along each of its manifolds'
    normals, pushing. */
static void shared(wbc_gmo_t *restrict o, const double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{ /* measured(FN_AOS): a link's frame is one value (R, p): as a structure of arrays its centre's loop took 48.6 ns for 26.4, its points' 62.6 for 66.1 (30 links, gcc -O3) */
  (void)memset(o->force, 0, sizeof(o->force));
  for (int s = 0; s < WBC_GMO_SHARES; s++)
  {
    const int p = o->share_point[s];
    const int c = o->col[p];
    double    world[3] = {0.0, 0.0, 0.0};
    double    axis[3];

    for (int e = 0; e < o->edges[p]; e++)
    {
      const double *n = dirs[p][e];

      for (int i = 0; i < 3; i++)
      {
        world[i] += o->f[c + e] * n[i];
      }
    }
    wbc_gmo_turned(o->body.t[o->share_link[s]].r, o->share_axis[s], axis);
    o->force[o->share_manifold[s]] += fmax(wbc_gmo_dot(world, axis), 0.0);
  }
}

void wbc_gmo_shared(wbc_gmo_t *restrict o, const double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3])
{
  shared(o, dirs);
}
