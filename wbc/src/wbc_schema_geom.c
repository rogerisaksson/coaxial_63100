/** wbc_schema_geom.c - 3-slab foliation masks, exact piecewise-analytic tapered-capsule-to-OBB
    clearance, midpoint OBB broadphase, and tapered capsule-capsule distance (wbc_schema.h). Portable C11. */
#include "wbc_schema.h"
#include "wbc_np.h"

#include <math.h>

/** Zero-denominator guard for breakpoint intersections along a capsule axis. */
#define SCHEMA_TINY 1e-15
/** Squared exterior-distance threshold separating outside OBB distance from inside signed face gap (m^2). */
#define SCHEMA_W2_EPS 1e-30
/** Quadratic leading-term floor for interior stationary point solving along a capsule axis (m^2). */
#define SCHEMA_A_EPS 1e-24
/** Relative floor on `A - dr^2` before applying tapered-capsule stationary-point offset. */
#define SCHEMA_TAPER_EPS 1e-12
/** Exact count of piecewise-analytic breakpoints along a capsule segment: 2 ends + 9 faces + 12 diagonals. */
#define SCHEMA_BP_N 23

/** Local-frame segment and box parameters for `wbc_schema_cap_box`. */
typedef struct
{
  double a[3];
  double d[3];
  double h[3];
  double r0;
  double dr;
} box_seg_t;

/** Best clearance, axis parameter, and local outward normal found along a capsule axis. */
typedef struct
{
  double d;
  double s;
  double n[3];
} box_hit_t;

uint8_t wbc_schema_slab_mask(double y_lo, double y_hi, const double s_lo[WBC_SCHEMA_SLABS],
                             const double s_hi[WBC_SCHEMA_SLABS])
{
  uint8_t mask = 0U;

  for (int s = 0; s < WBC_SCHEMA_SLABS; s++)
  {
    const int     lo_ok = (y_hi >= s_lo[s]) ? 1 : 0;
    const int     hi_ok = (y_lo <= s_hi[s]) ? 1 : 0;
    const uint8_t hit = ((lo_ok * hi_ok) != 0) ? (uint8_t)(1U << (unsigned int)s) : 0U;

    mask = (uint8_t)(mask | hit);
  }
  return mask;
}

void wbc_schema_rot3(const double R[9], const double v[3], int bt, double out[3])
{
  for (int i = 0; i < 3; i++)
  {
    const int k0 = (bt != 0) ? i : (3 * i);
    const int k1 = (bt != 0) ? (3 + i) : ((3 * i) + 1);
    const int k2 = (bt != 0) ? (6 + i) : ((3 * i) + 2);

    out[i] = ((R[k0] * v[0]) + (R[k1] * v[1])) + (R[k2] * v[2]);
  }
}

/** Evaluate tapered-capsule clearance to local AABB `[-h, h]` at segment parameter `sv`. */
static void eval_box_s(const box_seg_t *seg, double sv, box_hit_t *hit)
{
  double q[3];
  double w[3];
  double gaps[3];
  double w2 = 0.0;

  for (int j = 0; j < 3; j++)
  {
    q[j] = seg->a[j] + (sv * seg->d[j]);
    w[j] = q[j] - npclip(q[j], -seg->h[j], seg->h[j]);
    w2 += w[j] * w[j];
    gaps[j] = seg->h[j] - fabs(q[j]);
  }
  const int    out_box = (w2 > SCHEMA_W2_EPS) ? 1 : 0;
  const int    j01 = (gaps[1] < gaps[0]) ? 1 : 0;
  const int    jm = (gaps[2] < gaps[j01]) ? 2 : j01;
  const double dist = (out_box != 0) ? sqrt(w2) : (-gaps[jm]);
  const double clr = dist - (seg->r0 + (sv * seg->dr));
  const double inv_d = (out_box != 0) ? (1.0 / dist) : 0.0;
  const double better = (clr < hit->d) ? 1.0 : 0.0;
  const double keep = 1.0 - better;

  hit->d = (better * clr) + (keep * hit->d);
  hit->s = (better * sv) + (keep * hit->s);
  for (int j = 0; j < 3; j++)
  {
    const double sgn = (q[j] >= 0.0) ? 1.0 : -1.0;
    const double n_in = (j == jm) ? sgn : 0.0;
    const double nj = (out_box != 0) ? (w[j] * inv_d) : n_in;

    hit->n[j] = (better * nj) + (keep * hit->n[j]);
  }
}

/** Collect 23 clamped breakpoints in [0, 1] and sort them branch-free. */
static void collect_breakpoints(const box_seg_t *seg, double pts[SCHEMA_BP_N])
{
  int idx = 2;

  pts[0] = 0.0;
  pts[1] = 1.0;
  for (int j = 0; j < 3; j++)
  {
    const double inv = (fabs(seg->d[j]) > SCHEMA_TINY) ? (1.0 / seg->d[j]) : 0.0;

    pts[idx] = npclip((-seg->h[j] - seg->a[j]) * inv, 0.0, 1.0);
    pts[idx + 1] = npclip((seg->h[j] - seg->a[j]) * inv, 0.0, 1.0);
    pts[idx + 2] = npclip((0.0 - seg->a[j]) * inv, 0.0, 1.0);
    idx += 3;
  }
  for (int j = 0; j < 3; j++)
  {
    for (int k = j + 1; k < 3; k++)
    {
      for (int s = 0; s < 4; s++)
      {
        const double sj = (((unsigned int)s & 1U) != 0U) ? 1.0 : -1.0;
        const double sk = (((unsigned int)s & 2U) != 0U) ? 1.0 : -1.0;
        const double den = (sj * seg->d[j]) - (sk * seg->d[k]);
        const double inv = (fabs(den) > SCHEMA_TINY) ? (1.0 / den) : 0.0;
        const double num = (seg->h[j] - (sj * seg->a[j])) - (seg->h[k] - (sk * seg->a[k]));

        pts[idx] = npclip(num * inv, 0.0, 1.0);
        idx++;
      }
    }
  }
  for (int i = 0; i < (SCHEMA_BP_N - 1); i++)
  {
    for (int k = i + 1; k < SCHEMA_BP_N; k++)
    {
      const double lo = (pts[i] <= pts[k]) ? pts[i] : pts[k];
      const double hi = (pts[i] <= pts[k]) ? pts[k] : pts[i];

      pts[i] = lo;
      pts[k] = hi;
    }
  }
}

/** Check smooth exterior stationary point(s) on one open interval `(sa, sb)`. */
static void eval_box_interval(const box_seg_t *seg, double sa, double sb, box_hit_t *hit)
{
  const double sm = 0.5 * (sa + sb);
  double       A = 0.0;
  double       B = 0.0;
  double       C = 0.0;

  for (int j = 0; j < 3; j++)
  {
    const double qm = seg->a[j] + (sm * seg->d[j]);
    const double ml = (qm < -seg->h[j]) ? 1.0 : 0.0;
    const double mh = (qm > seg->h[j]) ? 1.0 : 0.0;
    const double ma = ml + mh;
    const double w0 = (ml * (seg->a[j] + seg->h[j])) + (mh * (seg->a[j] - seg->h[j]));
    const double vj = ma * seg->d[j];

    A += vj * vj;
    B += w0 * vj;
    C += w0 * w0;
  }
  const double dr2 = seg->dr * seg->dr;
  const double s0 = (A > SCHEMA_A_EPS) ? (-B / A) : sa;
  const double disc = npmaximum(0.0, (A * C) - (B * B));
  const double den = A - dr2;
  const int    taper = ((fabs(seg->dr) > SCHEMA_TINY) ? 1 : 0) * ((den > (dr2 * SCHEMA_TAPER_EPS)) ? 1 : 0)
                       * ((A > SCHEMA_A_EPS) ? 1 : 0);
  const double off = (taper != 0) ? ((fabs(seg->dr) / A) * sqrt(disc / den)) : 0.0;

  eval_box_s(seg, npclip(s0 - off, sa, sb), hit);
  eval_box_s(seg, npclip(s0 + off, sa, sb), hit);
}

double wbc_schema_cap_box(const double p0[3], const double p1[3], const double rad[2], const double c[3],
                          const double h[3], const double R[9], double out[4])
{
  double    dp0[3];
  double    dp1[3];
  double    pts[SCHEMA_BP_N];
  box_seg_t seg;
  box_hit_t hit = {DBL_MAX, 0.0, {0.0, 1.0, 0.0}};

  for (int j = 0; j < 3; j++)
  {
    dp0[j] = p0[j] - c[j];
    dp1[j] = p1[j] - p0[j];
    seg.h[j] = h[j];
  }
  seg.r0 = rad[0];
  seg.dr = rad[1] - rad[0];
  wbc_schema_rot3(R, dp0, 1, seg.a);
  wbc_schema_rot3(R, dp1, 1, seg.d);
  collect_breakpoints(&seg, pts);
  for (int k = 0; k < SCHEMA_BP_N; k++)
  {
    eval_box_s(&seg, pts[k], &hit);
  }
  for (int k = 0; k < (SCHEMA_BP_N - 1); k++)
  {
    eval_box_interval(&seg, pts[k], pts[k + 1], &hit);
  }
  wbc_schema_rot3(R, hit.n, 0, out);
  out[3] = hit.s;
  return hit.d;
}

int wbc_schema_broadphase(const double mid[3], double bound, const double c[3], const double h[3],
                          const double R[9])
{
  double dm[3];
  double loc[3];
  double e2 = 0.0;

  for (int k = 0; k < 3; k++)
  {
    dm[k] = mid[k] - c[k];
  }
  wbc_schema_rot3(R, dm, 1, loc);
  for (int k = 0; k < 3; k++)
  {
    const double ex = npmaximum(fabs(loc[k]) - h[k], 0.0);

    e2 += ex * ex;
  }
  return (e2 <= (bound * bound)) ? 1 : 0;
}

double wbc_schema_cap_cap(const wbc_schema_t *ws, int ci, int cj, double n_out[3], double st[2])
{
  const double *p0 = &ws->p0[3 * ci];
  const double *p1 = &ws->p1[3 * ci];
  const double *q0 = &ws->p0[3 * cj];
  const double *q1 = &ws->p1[3 * cj];
  double        d1[3];
  double        d2[3];
  double        r[3];
  double        a = 0.0;
  double        e = 0.0;
  double        f = 0.0;
  double        c = 0.0;
  double        bb = 0.0;

  for (int k = 0; k < 3; k++)
  {
    d1[k] = p1[k] - p0[k];
    d2[k] = q1[k] - q0[k];
    r[k] = p0[k] - q0[k];
    a += d1[k] * d1[k];
    e += d2[k] * d2[k];
    f += d2[k] * r[k];
    c += d1[k] * r[k];
    bb += d1[k] * d2[k];
  }
  const double den = (a * e) - (bb * bb);
  const double sa = npmaximum(a, DBL_EPSILON);
  const double se = npmaximum(e, DBL_EPSILON);
  double       s = npclip((den > (DBL_EPSILON * a * e))
                          ? (((bb * f) - (c * e)) / npmaximum(den, DBL_EPSILON))
                          : (-c / sa),
                          0.0, 1.0);
  double       t = ((bb * s) + f) / se;

  s = (t < 0.0) ? npclip(-c / sa, 0.0, 1.0) : ((t > 1.0) ? npclip((bb - c) / sa, 0.0, 1.0) : s);
  t = npclip(t, 0.0, 1.0);
  double g2 = 0.0;
  double gap[3];

  for (int k = 0; k < 3; k++)
  {
    gap[k] = (p0[k] + (s * d1[k])) - (q0[k] + (t * d2[k]));
    g2 += gap[k] * gap[k];
  }
  const double dist = sqrt(g2);
  const double inv_d = 1.0 / npmaximum(dist, DBL_EPSILON);

  for (int k = 0; k < 3; k++)
  {
    n_out[k] = gap[k] * inv_d;
  }
  st[0] = s;
  st[1] = t;
  return (dist - (ws->r0[ci] + (s * (ws->r1[ci] - ws->r0[ci]))))
         - (ws->r0[cj] + (t * (ws->r1[cj] - ws->r0[cj])));
}
