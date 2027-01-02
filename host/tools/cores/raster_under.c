/** raster_under.c - a cloth drawn outside the shells it hangs on and inside every layer of the one over it; a robot seen through its
 * clothes (`raster_under.py`). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The cells each way of the box the outer cloth's corners are sorted into, and all of them. */
#define RU_SIDE 32
#define RU_CELLS (RU_SIDE * RU_SIDE * RU_SIDE)
/* The corners woven beside one. */
#define RU_BESIDE 4.0
/* The bytes of a dot's ink: its colours, and after them the screen it is drawn through. */
#define RU_INK 4u
#define RU_SCREEN 3u
/* A face so little along a corner's way is none it comes out through; and further than any is, m. */
#define RU_NONE 1e-6
#define RU_AWAY 1e30
/* Nearer than any dot is, by one over the way there. */
#define RU_NEARER 1e30F

/* The library's entries, as tools.cores.raster_under calls them. */
void rs_under_sorted(int m, const double *restrict over, double *restrict box, int32_t *restrict starts,
                     int32_t *restrict order, double *restrict laid);
void rs_under_held(int n, int first, const int32_t *restrict corner, const double *restrict gap,
                   const double *restrict let_go, const double *restrict box, const int32_t *restrict starts,
                   const int32_t *restrict order, const double *restrict laid, const double *restrict over,
                   const double *restrict way, const double *restrict pos, int32_t *restrict near, double *restrict off);
void rs_under_spread(int n, const int32_t *restrict beside, const double *restrict off, double *restrict out);
void rs_under_turned(int n, const int32_t *restrict whose, const double *restrict faces, const double *restrict places,
                     const double *restrict quats, double *restrict out);
void rs_under_cleared(int n, int first, double lift, const int32_t *restrict corner, const int32_t *restrict shell,
                      const double *restrict clear, const int32_t *restrict starts, const double *restrict faces,
                      const double *restrict pos, const double *restrict way, int32_t *restrict face, double *restrict off);
void rs_under_midway(int n, const int32_t *restrict corner, const int32_t *restrict shell, const double *restrict clear,
                     const int32_t *restrict starts, const double *restrict faces, const double *restrict at,
                     const double *restrict gone, const int32_t *restrict face, double *restrict rest);
void rs_under_seen(int n, int worn, double share, const float *restrict depths, const uint8_t *restrict inks,
                   float *restrict depth, uint8_t *restrict ink);

/** What `a` and `b` make of each other, three numbers each. */
static inline double ru_dot(const double *restrict a, const double *restrict b)
{
  return ((a[0] * b[0]) + (a[1] * b[1])) + (a[2] * b[2]);
}

/** Which of the box's cells along `axis` the place `at` lies in, the nearest where it lies outside; no number in the first. */
static inline int ru_cell(const double *restrict box, int axis, double at)
{
  const double cell = (at - box[axis]) * box[3];

  return (cell > 0.0) ? ((cell < (double)(RU_SIDE - 1)) ? (int)cell : (RU_SIDE - 1)) : 0;
}

/** The number of the box's cell that the place `at` lies in. */
static inline int ru_which(const double *restrict box, const double *restrict at)
{
  return (((ru_cell(box, 2, at[2]) * RU_SIDE) + ru_cell(box, 1, at[1])) * RU_SIDE) + ru_cell(box, 0, at[0]);
}

/** The `m` corners `over` sorted into the cells of the box round them: `box` its low corner and the cells a metre, `starts` (RU_CELLS + 1)
 * where each cell's begin in `order` (m), their numbers, and in `laid`, their places. */
void rs_under_sorted(int m, const double *restrict over, double *restrict box, int32_t *restrict starts,
                     int32_t *restrict order, double *restrict laid)
{
  double wide = 1e-6;

  if (m > 0)
  {
    for (int axis = 0; axis < 3; axis++)
    {
      double low = over[axis];
      double high = over[axis];

      for (int i = 1; i < m; i++)
      {
        const double at = over[((size_t)i * 3u) + (size_t)axis];

        low = (at < low) ? at : low;
        high = (at > high) ? at : high;
      }
      box[axis] = low;
      wide = ((high - low) > wide) ? (high - low) : wide;
    }
  }
  else
  {
    box[0] = 0.0;
    box[1] = 0.0;
    box[2] = 0.0;
  }
  box[3] = (double)RU_SIDE / wide;
  for (int cell = 0; cell <= RU_CELLS; cell++)
  {
    starts[cell] = 0;
  }
  for (int i = 0; i < m; i++)
  {
    starts[ru_which(box, &over[(size_t)i * 3u]) + 1]++;
  }
  for (int cell = 0; cell < RU_CELLS; cell++)
  {
    starts[cell + 1] += starts[cell];
  }
  /* Each cell's own from its end down: its start is then where they begin, and the next cell's where they end. */
  for (int i = m - 1; i >= 0; i--)
  {
    const double *o = &over[(size_t)i * 3u];
    const int     cell = ru_which(box, o) + 1;

    starts[cell]--;
    order[starts[cell]] = i;
    for (size_t axis = 0u; axis < 3u; axis++)
    {
      laid[((size_t)starts[cell] * 3u) + axis] = o[axis];
    }
  }
  for (int cell = 0; cell < RU_CELLS; cell++)
  {
    starts[cell] = starts[cell + 1];
  }
  starts[RU_CELLS] = m;
}

/** Which of the `n` corners at `row` lies nearest the place `at`, no further than the root of `least`, which is told how far that is by its
 * square; -1 where none does. */
static inline int ru_among(int n, const double *restrict row, const double *restrict at, double *restrict least)
{
  int    found = -1;
  double nearest = *least;

  for (int k = 0; k < n; k++)
  {
    const double *o = &row[(size_t)k * 3u];
    const double  d[3] = {at[0] - o[0], at[1] - o[1], at[2] - o[2]};
    const double  far = ru_dot(d, d);
    const bool    nearer = far < nearest;

    nearest = nearer ? far : nearest;
    found = nearer ? k : found;
  }
  *least = nearest;
  return found;
}

/** How far the place `at` lies from the box's cells numbered `cell` along `axis`, by its square; nothing where it lies in them. */
static inline double ru_aside(const double *restrict box, int axis, int cell, double at)
{
  const double low = box[axis] + ((double)cell / box[3]);
  const double high = low + (1.0 / box[3]);
  const double off = (at < low) ? (low - at) : ((at > high) ? (at - high) : 0.0);

  return off * off;
}

/** The number of the corner nearest the place `at`, nearer than the root of `least`; `begin`, which lies that far off, where none is. Looked
 * for in the cells the ball about `at` touches, a row of them at a time: their corners lie one after the other in `laid`. */
static int32_t ru_nearest(const double *restrict box, const int32_t *restrict starts, const int32_t *restrict order,
                          const double *restrict laid, const double *restrict at, double least, int32_t begin)
{
  const double far = sqrt(least);
  const int    low[3] = {ru_cell(box, 0, at[0] - far), ru_cell(box, 1, at[1] - far), ru_cell(box, 2, at[2] - far)};
  const int    high[3] = {ru_cell(box, 0, at[0] + far), ru_cell(box, 1, at[1] + far), ru_cell(box, 2, at[2] + far)};
  int32_t      found = begin;
  double       nearest = least;

  for (int z = low[2]; z <= high[2]; z++)
  {
    const double up = ru_aside(box, 2, z, at[2]);
    const int    last = (up < nearest) ? high[1] : (low[1] - 1);   /* a layer as far off as the nearest has none nearer */

    for (int y = low[1]; y <= last; y++)
    {
      if ((up + ru_aside(box, 1, y, at[1])) < nearest)
      {
        const int     row = ((z * RU_SIDE) + y) * RU_SIDE;
        const int32_t from = starts[row + low[0]];
        const int     k = ru_among(starts[row + high[0] + 1] - from, &laid[(size_t)from * 3u], at, &nearest);

        found = (k >= 0) ? order[from + k] : found;
      }
    }
  }
  return found;
}

/** How much is held of what lies off by the root of `square`, 1 to 0: past half the square of `most` it is let go, by all of it free. */
static inline double ru_kept(double square, double most)
{
  const double near = 2.0 - (2.0 * (square / (most * most)));

  return (near > 0.0) ? ((near < 1.0) ? near : 1.0) : 0.0;
}

/* Corner `i` moved on by what it lacks of its gap over the corner `found`, that kept as the one asked last. */
static int32_t ru_held(const double *restrict over, int32_t found, const double *restrict way, const double at[3],
                       const double *p, const double *restrict let_go, const double *restrict gap, int i, double *d,
                       int32_t *restrict near)
{
  const double *o = &over[(size_t)found * 3u];
  const double *w = &way[(size_t)found * 3u];
  const double  from[3] = {at[0] - o[0], at[1] - o[1], at[2] - o[2]};
  const double  before[3] = {p[0] - o[0], p[1] - o[1], p[2] - o[2]};
  const double  out = ru_dot(from, w);
  const double  lay = ru_dot(before, w);
  const double  held = ru_kept(ru_dot(from, from) - (out * out), let_go[0]) * ((lay > 0.0) ? ru_kept(lay * lay, let_go[1]) : 1.0);
  const double  in = ((out + gap[i]) > 0.0) ? (held * (out + gap[i])) : 0.0;

  d[0] -= in * w[0];
  d[1] -= in * w[1];
  d[2] -= in * w[2];
  int32_t last = found;

  near[i] = found;
  return last;
}

/* Corner `i` moved on over the nearest corner under it, where one is. */
static int32_t ru_held_near(const double *p, double *d, const double *restrict let_go, const double *restrict over,
                            int32_t *restrict near, int i, const double *restrict box, const int32_t *restrict starts,
                            const int32_t *restrict order, const double *restrict laid, const double *restrict way,
                            const double *restrict gap, int32_t last)
{
  const double at[3] = {p[0] + d[0], p[1] + d[1], p[2] + d[2]};
  double       least = let_go[1] * let_go[1];
  int32_t      found = -1;

  found = (ru_among(1, &over[(size_t)last * 3u], at, &least) >= 0) ? last : found;
  found = (ru_among(1, &over[(size_t)near[i] * 3u], at, &least) >= 0) ? near[i] : found;
  found = ru_nearest(box, starts, order, laid, at, least, found);
  return (found >= 0) ? ru_held(over, found, way, at, p, let_go, gap, i, d, near) : last;
}

/** Each `corner` of the cloth at `pos`, moved `off` from there so far, moved on till it lies its `gap` within the corner of `over` nearest
 * it, along the way that one faces (`way`). Let go (`let_go`) as it lies so far past that corner along the cloth, beyond its hem, and as it
 * lay so far out of it before it was moved. After the `first` round one that has not moved lies as it lay, and is not asked again. The
 * nearest is looked for from the one it was `near` before or that of the corner asked last, which lies beside it, whichever is nearer. */
void rs_under_held(int n, int first, const int32_t *restrict corner, const double *restrict gap,
                   const double *restrict let_go, const double *restrict box, const int32_t *restrict starts,
                   const int32_t *restrict order, const double *restrict laid, const double *restrict over,
                   const double *restrict way, const double *restrict pos, int32_t *restrict near, double *restrict off)
{
  int32_t last = (n > 0) ? near[0] : 0;

  for (int i = 0; i < n; i++)
  {
    const double *p = &pos[(size_t)corner[i] * 3u];
    double       *d = &off[(size_t)corner[i] * 3u];

    if ((first != 0) || (ru_dot(d, d) > 0.0))
    {
      last = ru_held_near(p, d, let_go, over, near, i, box, starts, order, laid, way, gap, last);
    }
  }
}

/** What each of `n` corners is moved, `off`, shared with the four woven `beside` it: half its own, half the mean of theirs. */
void rs_under_spread(int n, const int32_t *restrict beside, const double *restrict off, double *restrict out)
{
  for (int i = 0; i < n; i++)
  {
    const int32_t *own = &beside[(size_t)i * 4u];

    for (size_t axis = 0u; axis < 3u; axis++)
    {
      const double round = (off[((size_t)own[0] * 3u) + axis] + off[((size_t)own[1] * 3u) + axis])
                           + (off[((size_t)own[2] * 3u) + axis] + off[((size_t)own[3] * 3u) + axis]);

      out[((size_t)i * 3u) + axis] = 0.5 * (off[((size_t)i * 3u) + axis] + (round / RU_BESIDE));
    }
  }
}

/** The `n` `faces` of some shells, each the way it looks and how far in it lies in the frame of the segment `whose` it is, as they stand with
 * the segments at `places`, turned `quats`, w ahead. */
void rs_under_turned(int n, const int32_t *restrict whose, const double *restrict faces, const double *restrict places,
                     const double *restrict quats, double *restrict out)
{
  for (int i = 0; i < n; i++)
  {
    const double *q = &quats[(size_t)whose[i] * 4u];
    const double *w = &faces[(size_t)i * 4u];
    double       *o = &out[(size_t)i * 4u];
    /* Twice what the turn's axis makes across the way, once and once more. */
    const double once[3] = {2.0 * ((q[2] * w[2]) - (q[3] * w[1])), 2.0 * ((q[3] * w[0]) - (q[1] * w[2])),
                            2.0 * ((q[1] * w[1]) - (q[2] * w[0]))};

    o[0] = (w[0] + (q[0] * once[0])) + ((q[2] * once[2]) - (q[3] * once[1]));
    o[1] = (w[1] + (q[0] * once[1])) + ((q[3] * once[0]) - (q[1] * once[2]));
    o[2] = (w[2] + (q[0] * once[2])) + ((q[1] * once[1]) - (q[2] * once[0]));
    o[3] = w[3] - ru_dot(o, &places[(size_t)whose[i] * 3u]);
  }
}

/** How far the place `at` stands off the plane of a shell's `face`: the way it faces, and how far in it lies. */
static inline double ru_off(const double *restrict face, const double *restrict at)
{
  return ru_dot(face, at) + face[3];
}

/** Which of a shell's `faces`, `n` of them, the place `at` lies furthest out of: it stands off the shell by that one. */
static inline int ru_furthest(int n, const double *restrict faces, const double *restrict at)
{
  int    found = 0;
  double most = ru_off(faces, at);

  for (int k = 1; k < n; k++)
  {
    const double off = ru_off(&faces[(size_t)k * 4u], at);

    found = (off > most) ? k : found;
    most = (off > most) ? off : most;
  }
  return found;
}

/** The same, and how many times `way` the place goes till it stands `clear` of the first of the `faces` it comes out through, told `by`. */
static inline int ru_through(int n, const double *restrict faces, const double *restrict at, const double *restrict way,
                             double clear, double *restrict by)
{
  int    found = 0;
  double most = ru_off(faces, at);
  double first = RU_AWAY;

  for (int k = 0; k < n; k++)
  {
    const double *w = &faces[(size_t)k * 4u];
    const double  off = ru_off(w, at);
    const double  along = ru_dot(w, way);
    const double  far = (along > RU_NONE) ? ((clear - off) / along) : RU_AWAY;

    found = (off > most) ? k : found;
    most = (off > most) ? off : most;
    first = (far < first) ? far : first;
  }
  *by = first;
  return found;
}

/* A corner `in` short of clear moved out: along the cloth's own way where that is not much farther, else through the
   face. */
static void ru_cleared(double by, double lift, double in, double *d, const double *u, const double *w)
{
  const bool lifted = by < (lift * in);

  d[0] += lifted ? (by * u[0]) : (in * w[0]);
  d[1] += lifted ? (by * u[1]) : (in * w[1]);
  d[2] += lifted ? (by * u[2]) : (in * w[2]);
}

/* Corner `i` found inside the shell taken out of it, the face it goes by kept. */
static void ru_cleared_through(const int32_t *starts, const int32_t *shell, int i, const double *own,
                               const double at[3], const double *u, const double *restrict clear,
                               int32_t *restrict face, double lift, double *d)
{
  double        by = 0.0;
  const int     found = ru_through(starts[shell[i] + 1] - starts[shell[i]], own, at, u, clear[i], &by);
  const double *w = &own[(size_t)found * 4u];
  const double  in = clear[i] - ru_off(w, at);

  face[i] = found;
  if (in > 0.0)
  {
    ru_cleared(by, lift, in, d, u, w);
  }
}

/** Each `corner` of the cloth at `pos`, moved `off` from there so far, moved on till it stands `clear` of a `shell` it hangs on: `n` pairs of the
 * two, in turn. A shell is convex, its `faces` from its `starts` on: the way each faces and how far in it lies. A corner goes out along the
 * way the cloth faces there (`way`), as cloth is lifted: each through the face it lay nearest, those either side of an edge parted and the
 * cloth between them cut it off. Where that is `lift` times as far as the nearest face, it goes by that one. `face` is the one a corner stood
 * furthest out of before: clear of that one still, it stands clear of them all. After the `first` round one that has not moved is not
 * asked again. */
void rs_under_cleared(int n, int first, double lift, const int32_t *restrict corner, const int32_t *restrict shell,
                      const double *restrict clear, const int32_t *restrict starts, const double *restrict faces,
                      const double *restrict pos, const double *restrict way, int32_t *restrict face, double *restrict off)
{
  for (int i = 0; i < n; i++)
  {
    const double *p = &pos[(size_t)corner[i] * 3u];
    const double *u = &way[(size_t)corner[i] * 3u];
    double       *d = &off[(size_t)corner[i] * 3u];
    const double *own = &faces[(size_t)starts[shell[i]] * 4u];
    const double  at[3] = {p[0] + d[0], p[1] + d[1], p[2] + d[2]};
    const bool    asked = (first != 0) || (ru_dot(d, d) > 0.0);

    if (asked && (ru_off(&own[(size_t)face[i] * 4u], at) < clear[i]))
    {
      ru_cleared_through(starts, shell, i, own, at, u, clear, face, lift, d);
    }
  }
}

/** What `rest` each `corner` of the cloth that has `gone` from where it hung goes still, now that it lies `at`: half the way out of each `shell`
 * it does not stand `clear` of, through the nearest of its `faces`. What two shells leave no room for lies midway so. */
void rs_under_midway(int n, const int32_t *restrict corner, const int32_t *restrict shell, const double *restrict clear,
                     const int32_t *restrict starts, const double *restrict faces, const double *restrict at,
                     const double *restrict gone, const int32_t *restrict face, double *restrict rest)
{
  for (int i = 0; i < n; i++)
  {
    const double *p = &at[(size_t)corner[i] * 3u];
    const double *g = &gone[(size_t)corner[i] * 3u];
    double       *d = &rest[(size_t)corner[i] * 3u];
    const double *own = &faces[(size_t)starts[shell[i]] * 4u];

    if ((ru_dot(g, g) > 0.0) && (ru_off(&own[(size_t)face[i] * 4u], p) < clear[i]))
    {
      const double *w = &own[(size_t)ru_furthest(starts[shell[i] + 1] - starts[shell[i]], own, p) * 4u];
      const double  in = clear[i] - ru_off(w, p);
      const double  by = (in > 0.0) ? (0.5 * in) : 0.0;

      d[0] += by * w[0];
      d[1] += by * w[1];
      d[2] += by * w[2];
    }
  }
}

/** Which of the `worn` garments lies farthest of those nearer than `last` at the dot `i` of `n`, by `depths`, one over the way there, a garment's
 * after another's; -1 where none does. */
static inline int ru_next(int n, int worn, int i, const float *restrict depths, float last)
{
  int   which = -1;
  float next = RU_NEARER;

  for (int k = 0; k < worn; k++)
  {
    const float told = depths[((size_t)k * (size_t)n) + (size_t)i];
    const float at = (told > last) ? told : RU_NEARER;

    which = (at < next) ? k : which;
    next = (at < next) ? at : next;
  }
  return which;
}

/** `n` dots of a robot, its `depth` and its `ink`, seen through what is `worn` over it, each garment's `depths` and `inks` as it is drawn alone: it
 * covers `share` of what lies behind it, the farthest first; what stands out through it stays whole. The robot keeps the screen its own dots
 * are drawn through, cloth has its own where nothing lies behind it. */
void rs_under_seen(int n, int worn, double share, const float *restrict depths, const uint8_t *restrict inks,
                   float *restrict depth, uint8_t *restrict ink)
{
  for (int i = 0; i < n; i++)
  {
    uint8_t   *own = &ink[(size_t)i * RU_INK];
    const bool there = depth[i] > 0.0F;
    double     seen[RU_SCREEN] = {there ? (double)own[0] : 0.0, there ? (double)own[1] : 0.0, there ? (double)own[2] : 0.0};
    int        which = ru_next(n, worn, i, depths, depth[i]);

    for (int laid = 0; (laid < worn) && (which >= 0); laid++)
    {
      const size_t   at = ((size_t)which * (size_t)n) + (size_t)i;
      const uint8_t *over = &inks[at * RU_INK];

      for (size_t shade = 0u; shade < RU_SCREEN; shade++)
      {
        seen[shade] += share * ((double)over[shade] - seen[shade]);
      }
      own[RU_SCREEN] = there ? own[RU_SCREEN] : over[RU_SCREEN];
      depth[i] = depths[at];
      which = ru_next(n, worn, i, depths, depth[i]);
    }
    for (size_t shade = 0u; shade < RU_SCREEN; shade++)
    {
      own[shade] = (uint8_t)(seen[shade] + 0.5);
    }
  }
}
