/** raster_cloth.c - the robot's clothes a frame: how their limbs move and draw them, how they are drawn (`raster_cloth.py`). */
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/* A square under this is no way at all: scaled as it comes, not divided by nothing. */
#define RS_CLOTH_BARE 1e-24

/* The library's entries, as tools.cores.raster_cloth calls them. */
void rs_cloth_quats(int n, const double *restrict turns, double *restrict quats);
void rs_cloth_held(int n, const int32_t *restrict corner, const double *restrict local, const double *restrict place,
                   const double *restrict quat, double *restrict at);
void rs_cloth_framed(int n, const double *restrict at, const double *restrict was, const double *restrict to,
                     const double *restrict turned, double share, double *restrict places, double *restrict quats);
void rs_cloth_drawn_back(int n, const int32_t *restrict corner, const int32_t *restrict limb, const double *restrict pull,
                         const double *restrict height, const double *restrict places, const double *restrict quats,
                         const double *restrict at, double *restrict force);
int  rs_cloth_round(int n, const int32_t *restrict starts, const int32_t *restrict corner, const int32_t *restrict limb,
                    const double *restrict places, const double *restrict quats, const double *restrict at);
int  rs_cloth_torn(int n, const double *restrict length, const double *restrict most);
void rs_cloth_faced(int ncorner, const double *restrict at, int ntri, const int32_t *restrict tri, double *restrict faced);
void rs_cloth_woven(int n, const int32_t *restrict starts, const int32_t *restrict which, const double *restrict share,
                    const double *restrict at, const double *restrict faced, double fuller, const double *restrict place,
                    double *restrict pos, double *restrict norm);
void rs_cloth_under(int n, const int32_t *restrict corner, const int32_t *restrict beneath, double gap,
                    const double *restrict over, const double *restrict way, double *restrict pos);

/** The three numbers at `v` scaled to one long. */
static inline void rs_cloth_one(double *restrict v)
{
  const double far = ((v[0] * v[0]) + (v[1] * v[1])) + (v[2] * v[2]);
  const double by = 1.0 / sqrt((far > RS_CLOTH_BARE) ? far : RS_CLOTH_BARE);
  v[0] *= by;
  v[1] *= by;
  v[2] *= by;
}

/** The four numbers at `q` scaled to one long. */
static inline void rs_cloth_one4(double *restrict q)
{
  const double far = (((q[0] * q[0]) + (q[1] * q[1])) + (q[2] * q[2])) + (q[3] * q[3]);
  const double by = 1.0 / sqrt((far > RS_CLOTH_BARE) ? far : RS_CLOTH_BARE);
  q[0] *= by;
  q[1] *= by;
  q[2] *= by;
  q[3] *= by;
}

/** The turn `r` (3 rows of 3) of the quaternion `q`, w ahead. */
static inline void rs_cloth_turn(const double *restrict q, double *restrict r)
{
  const double w = q[0];
  const double x = q[1];
  const double y = q[2];
  const double z = q[3];
  r[0] = 1.0 - (2.0 * ((y * y) + (z * z)));
  r[1] = 2.0 * ((x * y) - (w * z));
  r[2] = 2.0 * ((x * z) + (w * y));
  r[3] = 2.0 * ((x * y) + (w * z));
  r[4] = 1.0 - (2.0 * ((x * x) + (z * z)));
  r[5] = 2.0 * ((y * z) - (w * x));
  r[6] = 2.0 * ((x * z) - (w * y));
  r[7] = 2.0 * ((y * z) + (w * x));
  r[8] = 1.0 - (2.0 * ((x * x) + (y * y)));
}

/** The quaternions, w ahead, of `n` turns (3 rows of 3): each off its row of the turn's own square that is longest. */
void rs_cloth_quats(int n, const double *restrict turns, double *restrict quats)
{
  for (int k = 0; k < n; k++)
  {
    const double *r = &turns[(size_t)k * 9u];
    double       *q = &quats[(size_t)k * 4u];
    /* Four times q's square, a row each: the row of the part that is largest is not near nothing. */
    const double rows[4][4] = {
      {((1.0 + r[0]) + r[4]) + r[8], r[7] - r[5], r[2] - r[6], r[3] - r[1]},
      {r[7] - r[5], ((1.0 + r[0]) - r[4]) - r[8], r[1] + r[3], r[2] + r[6]},
      {r[2] - r[6], r[1] + r[3], ((1.0 - r[0]) + r[4]) - r[8], r[5] + r[7]},
      {r[3] - r[1], r[2] + r[6], r[5] + r[7], ((1.0 - r[0]) - r[4]) + r[8]},
    };
    size_t best = 0u;
    for (size_t i = 1u; i < 4u; i++)
    {
      best = (rows[i][i] > rows[best][best]) ? i : best;
    }
    for (size_t i = 0u; i < 4u; i++)
    {
      q[i] = rows[best][i];
    }
    rs_cloth_one4(q);
  }
}

/** The corners a segment holds, `local` in its frame, laid at their numbers in `at`: the segment at `place`, turned `quat`. */
void rs_cloth_held(int n, const int32_t *restrict corner, const double *restrict local, const double *restrict place,
                   const double *restrict quat, double *restrict at)
{
  double r[9];
  rs_cloth_turn(quat, r);
  for (int i = 0; i < n; i++)
  {
    const double *h = &local[(size_t)i * 3u];
    double       *a = &at[(size_t)corner[i] * 3u];
    a[0] = (((r[0] * h[0]) + (r[1] * h[1])) + (r[2] * h[2])) + place[0];
    a[1] = (((r[3] * h[0]) + (r[4] * h[1])) + (r[5] * h[2])) + place[1];
    a[2] = (((r[6] * h[0]) + (r[7] * h[1])) + (r[8] * h[2])) + place[2];
  }
}

/** Each segment a `share` of the way from its frame before (`at`, `was`) to its next (`to`, `turned`): places straight, turns the
 * short way round. */
void rs_cloth_framed(int n, const double *restrict at, const double *restrict was, const double *restrict to,
                     const double *restrict turned, double share, double *restrict places, double *restrict quats)
{
  for (int k = 0; k < n; k++)
  {
    const size_t p = (size_t)k * 3u;
    const size_t q = (size_t)k * 4u;
    const double alike = (((was[q] * turned[q]) + (was[q + 1u] * turned[q + 1u])) + (was[q + 2u] * turned[q + 2u])) +
                         (was[q + 3u] * turned[q + 3u]);
    const double way = (alike < 0.0) ? -share : share;
    for (size_t i = 0u; i < 3u; i++)
    {
      places[p + i] = at[p + i] + (share * (to[p + i] - at[p + i]));
    }
    for (size_t i = 0u; i < 4u; i++)
    {
      quats[q + i] = ((1.0 - share) * was[q + i]) + (way * turned[q + i]);
    }
    rs_cloth_one4(&quats[q]);
  }
}

/** The `force` on each corner that goes round a limb: along the limb alone, back to the `height` it hangs at there at rest. */
void rs_cloth_drawn_back(int n, const int32_t *restrict corner, const int32_t *restrict limb, const double *restrict pull,
                         const double *restrict height, const double *restrict places, const double *restrict quats,
                         const double *restrict at, double *restrict force)
{
  for (int i = 0; i < n; i++)
  {
    const double *p = &places[(size_t)limb[i] * 3u];
    const double *a = &at[(size_t)corner[i] * 3u];
    double       *f = &force[(size_t)corner[i] * 3u];
    double        r[9];
    rs_cloth_turn(&quats[(size_t)limb[i] * 4u], r);
    const double up = (((a[0] - p[0]) * r[1]) + ((a[1] - p[1]) * r[4])) + ((a[2] - p[2]) * r[7]);
    const double by = pull[i] * (height[i] - up);
    f[0] = by * r[1];
    f[1] = by * r[4];
    f[2] = by * r[7];
  }
}

/** How far the corner `a` stands to the left and ahead in the frame at `p`, turned `r`. */
static inline void rs_cloth_beside(const double *restrict a, const double *restrict p, const double *restrict r,
                                   double *restrict out)
{
  out[0] = (((a[0] - p[0]) * r[0]) + ((a[1] - p[1]) * r[3])) + ((a[2] - p[2]) * r[6]);
  out[1] = (((a[0] - p[0]) * r[2]) + ((a[1] - p[1]) * r[5])) + ((a[2] - p[2]) * r[8]);
}

/** How many of a garment's `n` rows (`starts`, `corner`) go round the bone of their `limb`, its frame's upright: a row's sides
 * that cross to the left of it, those that come forward less those that go back, are not none. */
int rs_cloth_round(int n, const int32_t *restrict starts, const int32_t *restrict corner, const int32_t *restrict limb,
                   const double *restrict places, const double *restrict quats, const double *restrict at)
{
  int out = 0;
  for (int h = 0; h < n; h++)
  {
    const double *p = &places[(size_t)limb[h] * 3u];
    double        r[9];
    double        was[2];
    double        is[2];
    int           winds = 0;
    rs_cloth_turn(&quats[(size_t)limb[h] * 4u], r);
    rs_cloth_beside(&at[(size_t)corner[starts[h + 1] - 1] * 3u], p, r, was);
    for (int32_t k = starts[h]; k < starts[h + 1]; k++)
    {
      rs_cloth_beside(&at[(size_t)corner[k] * 3u], p, r, is);
      const int    comes = ((is[1] > 0.0) ? 1 : 0) - ((was[1] > 0.0) ? 1 : 0);
      const double side = (was[0] * is[1]) - (is[0] * was[1]);
      winds += ((side * (double)comes) > 0.0) ? comes : 0;
      was[0] = is[0];
      was[1] = is[1];
    }
    out += (winds != 0) ? 1 : 0;
  }
  return out;
}

/** How many of `n` threads are longer than the `most` each may be: all of them where one's length is no number. */
int rs_cloth_torn(int n, const double *restrict length, const double *restrict most)
{
  int out = 0;
  int bare = 0;
  for (int i = 0; i < n; i++)
  {
    out += (length[i] > most[i]) ? 1 : 0;
    bare += (length[i] == length[i]) ? 0 : 1;
  }
  return (bare > 0) ? n : out;
}

/** The way each corner of a sheet faces, one long: its triangles' mean by their area. */
void rs_cloth_faced(int ncorner, const double *restrict at, int ntri, const int32_t *restrict tri, double *restrict faced)
{
  const size_t n = (size_t)ncorner * 3u;
  for (size_t i = 0u; i < n; i++)
  {
    faced[i] = 0.0;
  }
  for (int t = 0; t < ntri; t++)
  {
    const int32_t *own = &tri[(size_t)t * 3u];
    const double  *a = &at[(size_t)own[0] * 3u];
    const double  *b = &at[(size_t)own[1] * 3u];
    const double  *c = &at[(size_t)own[2] * 3u];
    const double   u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double   v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    const double   way[3] = {(u[1] * v[2]) - (u[2] * v[1]), (u[2] * v[0]) - (u[0] * v[2]), (u[0] * v[1]) - (u[1] * v[0])};
    for (size_t k = 0u; k < 3u; k++)
    {
      double *f = &faced[(size_t)own[k] * 3u];
      f[0] += way[0];
      f[1] += way[1];
      f[2] += way[2];
    }
  }
  for (size_t i = 0u; i < n; i += 3u)
  {
    rs_cloth_one(&faced[i]);
  }
}

/** The `n` corners drawn, about `place`: each a sum of the sheet's (`starts`, `which`, `share`: a sparse row each), `fuller` out
 * along the way it faces, `norm`. */
void rs_cloth_woven(int n, const int32_t *restrict starts, const int32_t *restrict which, const double *restrict share,
                    const double *restrict at, const double *restrict faced, double fuller, const double *restrict place,
                    double *restrict pos, double *restrict norm)
{
  for (int i = 0; i < n; i++)
  {
    double sum[3] = {0.0, 0.0, 0.0};
    double way[3] = {0.0, 0.0, 0.0};
    for (int32_t k = starts[i]; k < starts[i + 1]; k++)
    {
      const double *a = &at[(size_t)which[k] * 3u];
      const double *f = &faced[(size_t)which[k] * 3u];
      for (size_t j = 0u; j < 3u; j++)
      {
        sum[j] += share[k] * a[j];
        way[j] += share[k] * f[j];
      }
    }
    rs_cloth_one(way);
    for (size_t j = 0u; j < 3u; j++)
    {
      norm[((size_t)i * 3u) + j] = way[j];
      pos[((size_t)i * 3u) + j] = (sum[j] + (fuller * way[j])) + place[j];
    }
  }
}

/** Of the cloth worn beneath another each `corner` drawn no nearer the other's outside than `gap` within: `beneath` the other's
 * corner it lies under, `over` where that one's corners are and `way` how they face. */
void rs_cloth_under(int n, const int32_t *restrict corner, const int32_t *restrict beneath, double gap,
                    const double *restrict over, const double *restrict way, double *restrict pos)
{
  for (int i = 0; i < n; i++)
  {
    const double *o = &over[(size_t)beneath[i] * 3u];
    const double *w = &way[(size_t)beneath[i] * 3u];
    double       *p = &pos[(size_t)corner[i] * 3u];
    const double  past = ((((p[0] - o[0]) * w[0]) + ((p[1] - o[1]) * w[1])) + ((p[2] - o[2]) * w[2])) + gap;
    const double  in = (past > 0.0) ? past : 0.0;
    p[0] -= in * w[0];
    p[1] -= in * w[1];
    p[2] -= in * w[2];
  }
}
