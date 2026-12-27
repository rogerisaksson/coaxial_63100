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
void rs_cloth_carried(int n, const int32_t *restrict corner, const int32_t *restrict limb, const double *restrict air,
                      const double *restrict places, const double *restrict quats, const double *restrict to,
                      const double *restrict turned, double seconds, const double *restrict at, double *restrict went,
                      double *restrict speed, double *restrict force);
int  rs_cloth_round(int n, const int32_t *restrict starts, const int32_t *restrict corner, const int32_t *restrict limb,
                    const double *restrict places, const double *restrict quats, const double *restrict at);
int  rs_cloth_torn(int n, const double *restrict length, const double *restrict most);
void rs_cloth_woven(int n, const int32_t *restrict starts, const int32_t *restrict which, const double *restrict share,
                    const double *restrict at, double *restrict out);
void rs_cloth_faced(int n, const int32_t *restrict beside, const double *restrict at, double *restrict faced);
void rs_cloth_strained(int n, const int32_t *restrict cell, const double *restrict flat, const double *restrict at,
                       double *restrict strain);
void rs_cloth_folded(int n, int nway, const double *restrict ways, const double *restrict waves,
                     const double *restrict strain, const double *restrict press, const double *restrict faced,
                     double *restrict at);
void rs_cloth_drawn(int n, const int32_t *restrict which, const double *restrict share, const double *restrict fuller,
                    const double *restrict at, const double *restrict faced, const double *restrict out,
                    const double *restrict place, double *restrict pos, double *restrict norm);
void rs_cloth_under(int n, const int32_t *restrict corner, const int32_t *restrict beneath, const double *restrict gap,
                    double reach, const double *restrict over, const double *restrict way, double *restrict pos);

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

/** The cloth round a limb goes with it. The limb goes from its frame (`places`, `quats`) to its next (`to`, `turned`) in `seconds`:
 * each corner's `speed` is changed by what the limb's own has changed by there since the frame before (`went`, told anew), and the
 * air drags on the corner, `air` N a m/s, as fast as it goes about its limb and not about the world: that much to its `force`. */
void rs_cloth_carried(int n, const int32_t *restrict corner, const int32_t *restrict limb, const double *restrict air,
                      const double *restrict places, const double *restrict quats, const double *restrict to,
                      const double *restrict turned, double seconds, const double *restrict at, double *restrict went,
                      double *restrict speed, double *restrict force)
{
  for (int i = 0; i < n; i++)
  {
    const size_t  p = (size_t)limb[i] * 3u;
    const size_t  q = (size_t)limb[i] * 4u;
    const size_t  c = (size_t)corner[i] * 3u;
    const double *a = &at[c];
    double        r[9];
    double        s[9];
    rs_cloth_turn(&quats[q], r);
    rs_cloth_turn(&turned[q], s);
    const double off[3] = {a[0] - places[p], a[1] - places[p + 1u], a[2] - places[p + 2u]};
    const double own[3] = {((r[0] * off[0]) + (r[3] * off[1])) + (r[6] * off[2]),
                           ((r[1] * off[0]) + (r[4] * off[1])) + (r[7] * off[2]),
                           ((r[2] * off[0]) + (r[5] * off[1])) + (r[8] * off[2])};
    for (size_t k = 0u; k < 3u; k++)
    {
      const double on = (((s[3u * k] * own[0]) + (s[(3u * k) + 1u] * own[1])) + (s[(3u * k) + 2u] * own[2])) + to[p + k];
      const double goes = (on - a[k]) / seconds;
      double      *was = &went[((size_t)i * 3u) + k];
      speed[c + k] += goes - *was;
      force[c + k] += air[i] * goes;
      *was = goes;
    }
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

/** Each of `n` rows of three numbers a sum of the rows `at`: a sparse row each (`starts`, `which`, `share`). */
void rs_cloth_woven(int n, const int32_t *restrict starts, const int32_t *restrict which, const double *restrict share,
                    const double *restrict at, double *restrict out)
{
  for (int i = 0; i < n; i++)
  {
    double sum[3] = {0.0, 0.0, 0.0};
    for (int32_t k = starts[i]; k < starts[i + 1]; k++)
    {
      const double *a = &at[(size_t)which[k] * 3u];
      sum[0] += share[k] * a[0];
      sum[1] += share[k] * a[1];
      sum[2] += share[k] * a[2];
    }
    out[(size_t)i * 3u] = sum[0];
    out[((size_t)i * 3u) + 1u] = sum[1];
    out[((size_t)i * 3u) + 2u] = sum[2];
  }
}

/** The way a skin faces at each of its `n` corners, one long: across the two ways told by the four `beside` it. */
void rs_cloth_faced(int n, const int32_t *restrict beside, const double *restrict at, double *restrict faced)
{
  for (int i = 0; i < n; i++)
  {
    const int32_t *own = &beside[(size_t)i * 4u];
    const double  *a = &at[(size_t)own[0] * 3u];
    const double  *b = &at[(size_t)own[1] * 3u];
    const double  *c = &at[(size_t)own[2] * 3u];
    const double  *d = &at[(size_t)own[3] * 3u];
    const double   u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double   v[3] = {d[0] - c[0], d[1] - c[1], d[2] - c[2]};
    double        *f = &faced[(size_t)i * 3u];
    f[0] = (u[1] * v[2]) - (u[2] * v[1]);
    f[1] = (u[2] * v[0]) - (u[0] * v[2]);
    f[2] = (u[0] * v[1]) - (u[1] * v[0]);
    rs_cloth_one(f);
  }
}

/** How each `cell` of a sheet, four corners, is drawn out or pressed together against the flat piece it was cut as: of the square
 * of a way's length there the parts across, slanting and up. `flat` is the inverse of the flat cell's own two ways. */
void rs_cloth_strained(int n, const int32_t *restrict cell, const double *restrict flat, const double *restrict at,
                       double *restrict strain)
{
  for (int i = 0; i < n; i++)
  {
    const int32_t *own = &cell[(size_t)i * 4u];
    const double  *g = &flat[(size_t)i * 4u];
    const double  *a = &at[(size_t)own[0] * 3u];
    const double  *b = &at[(size_t)own[1] * 3u];
    const double  *c = &at[(size_t)own[2] * 3u];
    const double  *d = &at[(size_t)own[3] * 3u];
    double         across[3];
    double         up[3];
    for (size_t k = 0u; k < 3u; k++)
    {
      const double row = 0.5 * ((c[k] - a[k]) + (d[k] - b[k]));
      const double column = 0.5 * ((b[k] - a[k]) + (d[k] - c[k]));
      across[k] = (row * g[0]) + (column * g[2]);
      up[k] = (row * g[1]) + (column * g[3]);
    }
    double *s = &strain[(size_t)i * 3u];
    s[0] = ((across[0] * across[0]) + (across[1] * across[1])) + (across[2] * across[2]);
    s[1] = ((across[0] * up[0]) + (across[1] * up[1])) + (across[2] * up[2]);
    s[2] = ((up[0] * up[0]) + (up[1] * up[1])) + (up[2] * up[2]);
  }
}

/** Cloth pressed together along a way lies in folds across it, as deep as what is over asks for: each corner moved along the way it
 * faces by its place in the folds of `nway` ways (`waves`, m where all the cloth is over), the most pressed way's the most.
 * `ways` tells a way's own length's square of `strain`, `press` how much of that goes with no fold to see and the most that one
 * is made of: what is pressed past that lies over itself. */
void rs_cloth_folded(int n, int nway, const double *restrict ways, const double *restrict waves,
                     const double *restrict strain, const double *restrict press, const double *restrict faced,
                     double *restrict at)
{
  for (int i = 0; i < n; i++)
  {
    const double *s = &strain[(size_t)i * 3u];
    const double *w = &waves[(size_t)i * (size_t)nway];
    double        sum = 0.0;
    double        all = RS_CLOTH_BARE;
    for (int k = 0; k < nway; k++)
    {
      const double *q = &ways[(size_t)k * 3u];
      const double  over = (1.0 - press[0]) - (((q[0] * s[0]) + (q[1] * s[1])) + (q[2] * s[2]));
      const double  pressed = (over > 0.0) ? over : 0.0;
      const double  weight = pressed * pressed;
      sum += (weight * sqrt((pressed < press[1]) ? pressed : press[1])) * w[k];
      all += weight;
    }
    const double  by = sum / all;
    const double *f = &faced[(size_t)i * 3u];
    double       *a = &at[(size_t)i * 3u];
    a[0] += by * f[0];
    a[1] += by * f[1];
    a[2] += by * f[2];
  }
}

/** The `n` corners drawn, about `place`: each a `share` of the four corners of its skin about it (`which`), `fuller` along the way
 * `out` of the cloth there, and the way it faces, `norm`: at a seam its own skin's, where the way out is all of theirs that meet. */
void rs_cloth_drawn(int n, const int32_t *restrict which, const double *restrict share, const double *restrict fuller,
                    const double *restrict at, const double *restrict faced, const double *restrict out,
                    const double *restrict place, double *restrict pos, double *restrict norm)
{
  for (int i = 0; i < n; i++)
  {
    const int32_t *own = &which[(size_t)i * 4u];
    const double  *w = &share[(size_t)i * 4u];
    double         sum[3] = {place[0], place[1], place[2]};
    double         face[3] = {0.0, 0.0, 0.0};
    double         way[3] = {0.0, 0.0, 0.0};
    for (size_t k = 0u; k < 4u; k++)
    {
      const size_t c = (size_t)own[k] * 3u;
      for (size_t j = 0u; j < 3u; j++)
      {
        sum[j] += w[k] * at[c + j];
        face[j] += w[k] * faced[c + j];
        way[j] += w[k] * out[c + j];
      }
    }
    rs_cloth_one(face);
    rs_cloth_one(way);
    for (size_t j = 0u; j < 3u; j++)
    {
      norm[((size_t)i * 3u) + j] = face[j];
      pos[((size_t)i * 3u) + j] = sum[j] + (fuller[i] * way[j]);
    }
  }
}

/** Of the cloth worn beneath another each `corner` drawn no nearer the other's outside than its `gap` within: `beneath` the other's
 * corner it lies under, `over` where that one's corners are and `way` how they face. Past half the square of `reach` from that
 * corner it is let go, by all of it free: the other cloth has slid away. */
void rs_cloth_under(int n, const int32_t *restrict corner, const int32_t *restrict beneath, const double *restrict gap,
                    double reach, const double *restrict over, const double *restrict way, double *restrict pos)
{
  for (int i = 0; i < n; i++)
  {
    const double *o = &over[(size_t)beneath[i] * 3u];
    const double *w = &way[(size_t)beneath[i] * 3u];
    double       *p = &pos[(size_t)corner[i] * 3u];
    const double  d[3] = {p[0] - o[0], p[1] - o[1], p[2] - o[2]};
    const double  past = (((d[0] * w[0]) + (d[1] * w[1])) + (d[2] * w[2])) + gap[i];
    const double  near = 2.0 - (2.0 * ((((d[0] * d[0]) + (d[1] * d[1])) + (d[2] * d[2])) / (reach * reach)));
    const double  held = (near > 0.0) ? ((near < 1.0) ? near : 1.0) : 0.0;
    const double  in = (past > 0.0) ? (held * past) : 0.0;
    p[0] -= in * w[0];
    p[1] -= in * w[1];
    p[2] -= in * w[2];
  }
}
