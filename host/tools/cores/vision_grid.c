/** vision_grid.c - C11 2D convex hull and 1D/2D/3D grid connected-components union-find kernels. */
#include "vision.h"

#include <math.h>
#include <stdbool.h>

static inline bool vs_xy_less(double ax, double ay, double bx, double by)
{
  return (ax < bx) || ((ax == bx) && (ay < by));
}

static void vs_sift_xy(double *xy, int32_t root, int32_t end)
{
  int32_t at = root;

  while (((2 * at) + 1) < end)
  {
    int32_t child = (2 * at) + 1;
    if (((child + 1) < end)
        && vs_xy_less(xy[2 * child], xy[(2 * child) + 1], xy[2 * (child + 1)], xy[(2 * (child + 1)) + 1]))
    {
      child++;
    }
    if (!vs_xy_less(xy[2 * at], xy[(2 * at) + 1], xy[2 * child], xy[(2 * child) + 1]))
    {
      break;
    }
    const double tx = xy[2 * at];
    const double ty = xy[(2 * at) + 1];
    xy[2 * at] = xy[2 * child];
    xy[(2 * at) + 1] = xy[(2 * child) + 1];
    xy[2 * child] = tx;
    xy[(2 * child) + 1] = ty;
    at = child;
  }
}

static inline double vs_cross_xy(const double *o, const double *a, const double *b)
{
  return ((a[0] - o[0]) * (b[1] - o[1])) - ((a[1] - o[1]) * (b[0] - o[0]));
}

/* `n_pts` points sorted in place by the heap, their repeats dropped: how many are left. */
static int32_t vs_sorted_xy(int32_t n_pts, double *work_xy)
{
  for (int32_t start = (n_pts - 2) / 2; start >= 0; start--)
  {
    vs_sift_xy(work_xy, start, n_pts);
  }
  for (int32_t end = n_pts - 1; end > 0; end--)
  {
    const double tx = work_xy[0];
    const double ty = work_xy[1];
    work_xy[0] = work_xy[2 * end];
    work_xy[1] = work_xy[(2 * end) + 1];
    work_xy[2 * end] = tx;
    work_xy[(2 * end) + 1] = ty;
    vs_sift_xy(work_xy, 0, end);
  }
  int32_t u = 1;
  for (int32_t i = 1; i < n_pts; i++)
  {
    if ((work_xy[2 * i] != work_xy[2 * (u - 1)]) || (work_xy[(2 * i) + 1] != work_xy[(2 * (u - 1)) + 1]))
    {
      work_xy[2 * u] = work_xy[2 * i];
      work_xy[(2 * u) + 1] = work_xy[(2 * i) + 1];
      u++;
    }
  }
  return u;
}

/* The hull of `n_pts` finite points laid in `work_xy`: sorted there, its repeats dropped, its corners counter-clockwise
   into `out_xy`; how many (all of them where under three are left). */
static int32_t vs_hull_xy(int32_t n_pts, double *restrict work_xy, double *restrict out_xy)
{
  int32_t       kept;
  const int32_t u = vs_sorted_xy(n_pts, work_xy);

  if (u < 3)
  {
    for (int32_t i = 0; i < (2 * u); i++)
    {
      out_xy[i] = work_xy[i];
    }
    kept = u;
  }
  else
  {
    int32_t k = 0;
    for (int32_t i = 0; i < u; i++)
    {
      const double *p = &work_xy[2 * i];
      while ((k >= 2) && (vs_cross_xy(&out_xy[2 * (k - 2)], &out_xy[2 * (k - 1)], p) <= 0.0))
      {
        k--;
      }
      out_xy[2 * k] = p[0];
      out_xy[(2 * k) + 1] = p[1];
      k++;
    }
    const int32_t lower_top = k;
    for (int32_t i = u - 1; i >= 0; i--)
    {
      const double *p = &work_xy[2 * i];
      while ((k >= (lower_top + 2)) && (vs_cross_xy(&out_xy[2 * (k - 2)], &out_xy[2 * (k - 1)], p) <= 0.0))
      {
        k--;
      }
      out_xy[2 * k] = p[0];
      out_xy[(2 * k) + 1] = p[1];
      k++;
    }
    const int32_t lower_keep = lower_top - 1;
    const int32_t upper_keep = k - lower_top - 1;
    for (int32_t i = 0; i < upper_keep; i++)
    {
      out_xy[2 * (lower_keep + i)] = out_xy[2 * (lower_top + i)];
      out_xy[(2 * (lower_keep + i)) + 1] = out_xy[(2 * (lower_top + i)) + 1];
    }
    kept = lower_keep + upper_keep;
  }
  return kept;
}

int32_t vs_convex_f64(const double *restrict pts_in, int32_t n_pts, double *restrict work_xy, double *restrict out_xy)
{
  int32_t kept = 0;

  if (n_pts > 0x3FFFFFFF)
  {
    kept = -1;
  }
  else if ((n_pts > 0) && (pts_in != NULL) && (work_xy != NULL) && (out_xy != NULL))
  {
    bool finite = true;

    for (int32_t i = 0; i < n_pts; i++)
    {
      const double x = pts_in[2 * i];
      const double y = pts_in[(2 * i) + 1];
      if ((isfinite(x) == 0) || (isfinite(y) == 0))
      {
        finite = false;
        break;
      }
      work_xy[2 * i] = (x == 0.0) ? 0.0 : x;
      work_xy[(2 * i) + 1] = (y == 0.0) ? 0.0 : y;
    }
    kept = finite ? vs_hull_xy(n_pts, work_xy, out_xy) : -1;
  }
  else
  {
    /* no points, or nowhere to lay them: none kept */
  }
  return kept;
}

static inline void vs_write_coord(int64_t *coords_out, int32_t ndim, int32_t stride, int32_t dst, int32_t i0,
                                  int32_t i1, int32_t i2)
{
  if (ndim == 3)
  {
    coords_out[dst] = (int64_t)i0;
    coords_out[stride + dst] = (int64_t)i1;
    coords_out[(2 * stride) + dst] = (int64_t)i2;
  }
  else if (ndim == 2)
  {
    coords_out[dst] = (int64_t)i1;
    coords_out[stride + dst] = (int64_t)i2;
  }
  else
  {
    coords_out[dst] = (int64_t)i2;
  }
}

static inline void vs_uf_union(int32_t *restrict parent_buf, int32_t p, int32_t q)
{
  int32_t ra = p;
  int32_t rb = q;
  while (parent_buf[ra] != ra)
  {
    parent_buf[ra] = parent_buf[parent_buf[ra]];
    ra = parent_buf[ra];
  }
  while (parent_buf[rb] != rb)
  {
    parent_buf[rb] = parent_buf[parent_buf[rb]];
    rb = parent_buf[rb];
  }
  if (ra < rb)
  {
    parent_buf[rb] = ra;
  }
  else if (rb < ra)
  {
    parent_buf[ra] = rb;
  }
  else
  {
    /* one root already */
  }
}

/* Whether each of the offsets but the cell itself has its opposite among them. */
static bool vs_offs_sym(const int32_t *offs3, int32_t n_off)
{
  bool sym = true;
  for (int32_t o = 0; o < n_off; o++)
  {
    const int32_t a0 = offs3[3 * o];
    const int32_t a1 = offs3[(3 * o) + 1];
    const int32_t a2 = offs3[(3 * o) + 2];
    if ((a0 == 0) && (a1 == 0) && (a2 == 0))
    {
      continue;
    }
    bool found = false;
    for (int32_t j = 0; j < n_off; j++)
    {
      if ((offs3[3 * j] == -a0) && (offs3[(3 * j) + 1] == -a1) && (offs3[(3 * j) + 2] == -a2))
      {
        found = true;
        break;
      }
    }
    if (!found)
    {
      sym = false;
      break;
    }
  }
  return sym;
}

static int32_t vs_pack_offs(const int32_t *restrict offs3, int32_t n_off, int32_t d1, int32_t d2,
                            int32_t *restrict ko0, int32_t *restrict ko1, int32_t *restrict ko2,
                            ptrdiff_t *restrict kdf)
{
  int32_t packed = -1;

  if ((n_off > 0) && (n_off <= 32))
  {
    const bool sym = vs_offs_sym(offs3, n_off);
    int32_t k = 0;
    for (int32_t o = 0; o < n_off; o++)
    {
      const int32_t a0 = offs3[3 * o];
      const int32_t a1 = offs3[(3 * o) + 1];
      const int32_t a2 = offs3[(3 * o) + 2];
      if ((a0 == 0) && (a1 == 0) && (a2 == 0))
      {
        continue;
      }
      if (sym && !((a0 < 0) || ((a0 == 0) && (a1 < 0)) || ((a0 == 0) && (a1 == 0) && (a2 < 0))))
      {
        continue;
      }
      bool dup = false;
      for (int32_t j = 0; j < k; j++)
      {
        if ((ko0[j] == a0) && (ko1[j] == a1) && (ko2[j] == a2))
        {
          dup = true;
          break;
        }
      }
      if (!dup)
      {
        ko0[k] = a0;
        ko1[k] = a1;
        ko2[k] = a2;
        kdf[k] = ((((ptrdiff_t)a0 * (ptrdiff_t)d1) + (ptrdiff_t)a1) * (ptrdiff_t)d2) + (ptrdiff_t)a2;
        k++;
      }
    }
    packed = k;
  }
  return packed;
}

/* Each active cell's place among the active ones into `pos_buf` (-1 where none) - with codes, each place's cell into
   `aux_buf` too: how many are active. */
static int32_t vs_grid_pos(const uint8_t *restrict on_u8, const int64_t *restrict codes, size_t n_tot,
                           int32_t *restrict pos_buf, int32_t *restrict aux_buf)
{
  int32_t k_act = 0;

  if (codes != NULL)
  {
    for (size_t f = 0U; f < n_tot; f++)
    {
      if (codes[f] >= 0)
      {
        pos_buf[f] = k_act;
        aux_buf[k_act] = (int32_t)f;
        k_act++;
      }
      else
      {
        pos_buf[f] = -1;
      }
    }
  }
  else
  {
    for (size_t f = 0U; f < n_tot; f++)
    {
      if (on_u8[f] != 0U)
      {
        pos_buf[f] = k_act;
        k_act++;
      }
      else
      {
        pos_buf[f] = -1;
      }
    }
  }
  return k_act;
}

/* The active cell `fi` at place `p`, all its packed offsets inside the grid, joined to each active one their flat steps
   `kdf` lead to, with codes to those of its own code. */
static inline void vs_grid_join_steps(const int64_t *restrict codes, size_t fi, int32_t p,
                                      const ptrdiff_t *restrict kdf, int32_t k_off, const int32_t *restrict pos_buf,
                                      int32_t *restrict parent_buf)
{
  if (codes == NULL)
  {
    for (int32_t o = 0; o < k_off; o++)
    {
      const ptrdiff_t at = (ptrdiff_t)fi + kdf[o];
      const int32_t   q = pos_buf[(size_t)at];
      if (q >= 0)
      {
        vs_uf_union(parent_buf, p, q);
      }
    }
  }
  else
  {
    const int64_t cp = codes[fi];
    for (int32_t o = 0; o < k_off; o++)
    {
      const ptrdiff_t at = (ptrdiff_t)fi + kdf[o];
      const size_t    nf = (size_t)at;
      const int32_t   q = pos_buf[nf];
      if ((q >= 0) && (cp == codes[nf]))
      {
        vs_uf_union(parent_buf, p, q);
      }
    }
  }
}

/* The active cell `fi` at place `p`, at (`i0`, `i1`, `i2`) by the grid's border, joined so to each active one a packed
   offset leads to inside it. */
static inline void vs_grid_join_rim(const int64_t *restrict codes, size_t fi, int32_t p, int32_t i0, int32_t i1,
                                    int32_t i2, int32_t d0, int32_t d1, int32_t d2, const int32_t *restrict ko0,
                                    const int32_t *restrict ko1, const int32_t *restrict ko2,
                                    const ptrdiff_t *restrict kdf, int32_t k_off, const int32_t *restrict pos_buf,
                                    int32_t *restrict parent_buf)
{
  for (int32_t o = 0; o < k_off; o++)
  {
    const int32_t n0 = i0 + ko0[o];
    const int32_t n1 = i1 + ko1[o];
    const int32_t n2 = i2 + ko2[o];
    if (((uint32_t)n0 < (uint32_t)d0) && ((uint32_t)n1 < (uint32_t)d1) && ((uint32_t)n2 < (uint32_t)d2))
    {
      const ptrdiff_t at = (ptrdiff_t)fi + kdf[o];
      const size_t    nf = (size_t)at;
      const int32_t   q = pos_buf[nf];
      if ((q >= 0) && ((codes == NULL) || (codes[fi] == codes[nf])))
      {
        vs_uf_union(parent_buf, p, q);
      }
    }
  }
}

/* The joins of a grid row's cells from `lo` to before `hi`, its first cell `f0`, all their packed offsets inside. */
static inline void vs_grid_join_inner(const int64_t *restrict codes, size_t f0, int32_t lo, int32_t hi,
                                      const ptrdiff_t *restrict kdf, int32_t k_off, const int32_t *restrict pos_buf,
                                      int32_t *restrict parent_buf)
{
  for (int32_t i2 = lo; i2 < hi; i2++)
  {
    const size_t  fi = f0 + (size_t)i2;
    const int32_t p = pos_buf[fi];

    if (p >= 0)
    {
      vs_grid_join_steps(codes, fi, p, kdf, k_off, pos_buf, parent_buf);
    }
  }
}

/* ... and of the row (`i0`, `i1`)'s cells from `lo` to before `hi` by the grid's border. */
static inline void vs_grid_join_border(const int64_t *restrict codes, size_t f0, int32_t i0, int32_t i1, int32_t lo,
                                       int32_t hi, int32_t d0, int32_t d1, int32_t d2, const int32_t *restrict ko0,
                                       const int32_t *restrict ko1, const int32_t *restrict ko2,
                                       const ptrdiff_t *restrict kdf, int32_t k_off, const int32_t *restrict pos_buf,
                                       int32_t *restrict parent_buf)
{
  for (int32_t i2 = lo; i2 < hi; i2++)
  {
    const size_t  fi = f0 + (size_t)i2;
    const int32_t p = pos_buf[fi];

    if (p >= 0)
    {
      vs_grid_join_rim(codes, fi, p, i0, i1, i2, d0, d1, d2, ko0, ko1, ko2, kdf, k_off, pos_buf, parent_buf);
    }
  }
}

/* The packed offsets' joins, row by row: `box` each axis's first and past-last cell their reach keeps inside the grid,
   a cell there joined by the flat index's steps, one by the border by each neighbour's coordinates. */
static void vs_grid_join_near(const int64_t *restrict codes, int32_t d0, int32_t d1, int32_t d2,
                              const int32_t *restrict ko0, const int32_t *restrict ko1, const int32_t *restrict ko2,
                              const ptrdiff_t *restrict kdf, int32_t k_off, const int32_t box[6],
                              const int32_t *restrict pos_buf, int32_t *restrict parent_buf)
{
  size_t f = 0U;

  for (int32_t i0 = 0; i0 < d0; i0++)
  {
    const bool in0 = (i0 >= box[0]) && (i0 < box[1]) && (box[4] < box[5]);
    for (int32_t i1 = 0; i1 < d1; i1++)
    {
      const bool    in01 = in0 && (i1 >= box[2]) && (i1 < box[3]);
      const int32_t lo = in01 ? box[4] : 0;
      const int32_t hi = in01 ? box[5] : 0;

      vs_grid_join_border(codes, f, i0, i1, 0, lo, d0, d1, d2, ko0, ko1, ko2, kdf, k_off, pos_buf, parent_buf);
      vs_grid_join_inner(codes, f, lo, hi, kdf, k_off, pos_buf, parent_buf);
      vs_grid_join_border(codes, f, i0, i1, hi, d2, d0, d1, d2, ko0, ko1, ko2, kdf, k_off, pos_buf, parent_buf);
      f += (size_t)d2;
    }
  }
}

/* The cell `fi` at place `p`, (`i0`, `i1`, `i2`), joined to each active one an offset leads to inside the grid. */
static inline void vs_grid_join_by(const int64_t *restrict codes, size_t fi, int32_t p, int32_t i0, int32_t i1,
                                   int32_t i2, int32_t d0, int32_t d1, int32_t d2, const int32_t *restrict offs3,
                                   int32_t n_off, const int32_t *restrict pos_buf, int32_t *restrict parent_buf)
{
  for (int32_t o = 0; o < n_off; o++)
  {
    const int32_t n0 = i0 + offs3[3 * o];
    const int32_t n1 = i1 + offs3[(3 * o) + 1];
    const int32_t n2 = i2 + offs3[(3 * o) + 2];
    if (((uint32_t)n0 < (uint32_t)d0) && ((uint32_t)n1 < (uint32_t)d1) && ((uint32_t)n2 < (uint32_t)d2))
    {
      const size_t  nf = ((((size_t)n0 * (size_t)d1) + (size_t)n1) * (size_t)d2) + (size_t)n2;
      const int32_t q = pos_buf[nf];
      if ((q >= 0) && ((codes == NULL) || (codes[fi] == codes[nf])))
      {
        vs_uf_union(parent_buf, p, q);
      }
    }
  }
}

/* The joins of offsets the packing took not (none, or past 32): each neighbour by its coordinates, the grid's own. */
static void vs_grid_join_far(const int64_t *restrict codes, int32_t d0, int32_t d1, int32_t d2,
                             const int32_t *restrict offs3, int32_t n_off, const int32_t *restrict pos_buf,
                             int32_t *restrict parent_buf)
{
  size_t f = 0U;

  for (int32_t i0 = 0; i0 < d0; i0++)
  {
    for (int32_t i1 = 0; i1 < d1; i1++)
    {
      for (int32_t i2 = 0; i2 < d2; i2++)
      {
        const size_t  fi = f;
        const int32_t p = pos_buf[fi];

        f++;
        if (p < 0)
        {
          continue;
        }
        vs_grid_join_by(codes, fi, p, i0, i1, i2, d0, d1, d2, offs3, n_off, pos_buf, parent_buf);
      }
    }
  }
}

/* With codes, each active cell's coordinates at its own place among the active ones. */
static void vs_grid_coded(int32_t ndim, int32_t d0, int32_t d1, int32_t d2, int32_t k_act,
                          const int32_t *restrict pos_buf, int64_t *restrict coords_out)
{
  size_t f = 0U;

  for (int32_t i0 = 0; i0 < d0; i0++)
  {
    for (int32_t i1 = 0; i1 < d1; i1++)
    {
      for (int32_t i2 = 0; i2 < d2; i2++)
      {
        const int32_t p = pos_buf[f];

        f++;
        if (p >= 0)
        {
          vs_write_coord(coords_out, ndim, k_act, p, i0, i1, i2);
        }
      }
    }
  }
}

/* Without codes, the components: each root numbered in its order, each one's start among the cells into `starts_out`,
   each active cell's coordinates in its component's run; how many components. */
static int32_t vs_grid_components(int32_t ndim, int32_t d0, int32_t d1, int32_t d2, int32_t k_act,
                                  const int32_t *restrict pos_buf, const int32_t *restrict parent_buf,
                                  int32_t *restrict aux_buf, int64_t *restrict coords_out,
                                  int32_t *restrict label_out, int32_t *restrict starts_out)
{
  int32_t n_comp = 0;
  int32_t acc = 0;
  size_t  f = 0U;

  for (int32_t p = 0; p < k_act; p++)
  {
    if (parent_buf[p] == p)
    {
      aux_buf[p] = n_comp;
      starts_out[n_comp] = 0;
      n_comp++;
    }
    starts_out[aux_buf[parent_buf[p]]] += 1;
  }
  for (int32_t g = 0; g < n_comp; g++)
  {
    const int32_t cnt = starts_out[g];
    starts_out[g] = acc;
    label_out[g] = acc;
    acc += cnt;
  }
  starts_out[n_comp] = acc;
  for (int32_t i0 = 0; i0 < d0; i0++)
  {
    for (int32_t i1 = 0; i1 < d1; i1++)
    {
      for (int32_t i2 = 0; i2 < d2; i2++)
      {
        const int32_t p = pos_buf[f];

        f++;
        if (p >= 0)
        {
          const int32_t g = aux_buf[parent_buf[p]];
          const int32_t dst = label_out[g];

          label_out[g] = dst + 1;
          vs_write_coord(coords_out, ndim, k_act, dst, i0, i1, i2);
        }
      }
    }
  }
  return n_comp;
}

/* The cells the packed offsets' reach keeps inside the grid: each axis's first and past-last into `box`. */
static void vs_offs_box(const int32_t *ko0, const int32_t *ko1, const int32_t *ko2, int32_t k_off, int32_t d0,
                        int32_t d1, int32_t d2, int32_t box[6])
{
  int32_t min0 = 0;
  int32_t max0 = 0;
  int32_t min1 = 0;
  int32_t max1 = 0;
  int32_t min2 = 0;
  int32_t max2 = 0;
  for (int32_t o = 0; o < k_off; o++)
  {
    if (ko0[o] < min0)
    {
      min0 = ko0[o];
    }
    if (ko0[o] > max0)
    {
      max0 = ko0[o];
    }
    if (ko1[o] < min1)
    {
      min1 = ko1[o];
    }
    if (ko1[o] > max1)
    {
      max1 = ko1[o];
    }
    if (ko2[o] < min2)
    {
      min2 = ko2[o];
    }
    if (ko2[o] > max2)
    {
      max2 = ko2[o];
    }
  }
  box[0] = -min0;
  box[1] = d0 - max0;
  box[2] = -min1;
  box[3] = d1 - max1;
  box[4] = -min2;
  box[5] = d2 - max2;
}

/* Whether a grid's rank, sides and offsets' count are ones the kernel holds: its cells within an int32's count. */
static bool vs_grid_sized(int32_t ndim, int32_t d0, int32_t d1, int32_t d2, int32_t n_off)
{
  return (d0 > 0) && (d1 > 0) && (d2 > 0) && (n_off >= 0) && (ndim >= 1) && (ndim <= 3)
         && (((int64_t)d0 * (int64_t)d1 * (int64_t)d2) <= (int64_t)0x7FFFFFFF);
}

int32_t vs_grid_cc(const uint8_t *restrict on_u8, const int64_t *restrict codes, int32_t ndim, int32_t d0, int32_t d1,
                   int32_t d2, const int32_t *restrict offs3, int32_t n_off, int32_t *restrict pos_buf,
                   int32_t *restrict parent_buf, int32_t *restrict aux_buf, int64_t *restrict coords_out,
                   int32_t *restrict label_out, int32_t *restrict starts_out)
{
  int32_t found = 0;

  if (vs_grid_sized(ndim, d0, d1, d2, n_off) && ((on_u8 != NULL) || (codes != NULL)) && (pos_buf != NULL)
      && (parent_buf != NULL) && (aux_buf != NULL) && (coords_out != NULL) && (label_out != NULL)
      && ((codes != NULL) || (starts_out != NULL)))
  {
    const size_t  n_tot = (size_t)d0 * (size_t)d1 * (size_t)d2;
    const int32_t k_act = vs_grid_pos(on_u8, codes, n_tot, pos_buf, aux_buf);

    if (k_act > 0)
    {
      int32_t   ko0[32];
      int32_t   ko1[32];
      int32_t   ko2[32];
      ptrdiff_t kdf[32];

      for (int32_t p = 0; p < k_act; p++)
      {
        parent_buf[p] = p;
      }
      const int32_t k_off = vs_pack_offs(offs3, n_off, d1, d2, ko0, ko1, ko2, kdf);
      if (k_off > 0)
      {
        int32_t box[6];

        vs_offs_box(ko0, ko1, ko2, k_off, d0, d1, d2, box);
        vs_grid_join_near(codes, d0, d1, d2, ko0, ko1, ko2, kdf, k_off, box, pos_buf, parent_buf);
      }
      else if (k_off < 0)
      {
        vs_grid_join_far(codes, d0, d1, d2, offs3, n_off, pos_buf, parent_buf);
      }
      else
      {
        /* every offset the cell itself: nothing joins */
      }
      for (int32_t p = 0; p < k_act; p++)
      {
        parent_buf[p] = parent_buf[parent_buf[p]];
        label_out[p] = parent_buf[p];
      }
      if (codes != NULL)
      {
        vs_grid_coded(ndim, d0, d1, d2, k_act, pos_buf, coords_out);
        found = k_act;
      }
      else
      {
        found = vs_grid_components(ndim, d0, d1, d2, k_act, pos_buf, parent_buf, aux_buf, coords_out, label_out,
                                   starts_out);
      }
    }
  }
  return found;
}
