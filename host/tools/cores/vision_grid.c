/** vision_grid.c - C11 1D/2D/3D grid connected-components union-find kernels. */
#include "vision.h"

#include <math.h>
#include <stdbool.h>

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

/* The offsets a cell's neighbours are told by, at the most. */
#define VS_OFFS_MOST 32

/* Whether the offset (`a0`, `a1`, `a2`) joins cells no other does: not the cell itself, nor, where each has its opposite
   among them (`sym`), the later of the two. */
static bool vs_off_joins(bool sym, int32_t a0, int32_t a1, int32_t a2)
{
  const bool itself = (a0 == 0) && (a1 == 0) && (a2 == 0);
  const bool former = (a0 < 0) || ((a0 == 0) && (a1 < 0)) || ((a0 == 0) && (a1 == 0) && (a2 < 0));

  return !itself && (!sym || former);
}

/* Whether the first `k` packed offsets hold (`a0`, `a1`, `a2`). */
static bool vs_off_packed(const int32_t *restrict ko0, const int32_t *restrict ko1, const int32_t *restrict ko2, int32_t k,
                          int32_t a0, int32_t a1, int32_t a2)
{
  bool held = false;

  for (int32_t j = 0; !held && (j < k); j++)
  {
    held = (ko0[j] == a0) && (ko1[j] == a1) && (ko2[j] == a2);
  }
  return held;
}

static int32_t vs_pack_offs(const int32_t *restrict offs3, int32_t n_off, int32_t d1, int32_t d2,
                            int32_t *restrict ko0, int32_t *restrict ko1, int32_t *restrict ko2,
                            ptrdiff_t *restrict kdf)
{
  const bool fits = (n_off > 0) && (n_off <= VS_OFFS_MOST);
  const bool sym = fits && vs_offs_sym(offs3, n_off);
  int32_t    k = 0;

  for (int32_t o = 0; fits && (o < n_off); o++)
  {
    const int32_t a0 = offs3[3 * o];
    const int32_t a1 = offs3[(3 * o) + 1];
    const int32_t a2 = offs3[(3 * o) + 2];

    if (vs_off_joins(sym, a0, a1, a2) && !vs_off_packed(ko0, ko1, ko2, k, a0, a1, a2))
    {
      ko0[k] = a0;
      ko1[k] = a1;
      ko2[k] = a2;
      kdf[k] = ((((ptrdiff_t)a0 * (ptrdiff_t)d1) + (ptrdiff_t)a1) * (ptrdiff_t)d2) + (ptrdiff_t)a2;
      k++;
    }
  }
  return fits ? k : -1;
}

/* Each active cell's place into `pos_buf`, -1 where none: how many are active. */
static int32_t vs_pos_on(size_t n_tot, const uint8_t *restrict on_u8, int32_t *restrict pos_buf)
{
  int32_t k_act = 0;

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
  return k_act;
}

/* Each coded cell's place into `pos_buf`, -1 where none, and each place's cell into `aux_buf`: how many are coded. */
static int32_t vs_pos_coded(size_t n_tot, const int64_t *restrict codes, int32_t *restrict pos_buf,
                            int32_t *restrict aux_buf)
{
  int32_t k_act = 0;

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
  return k_act;
}

/* Each active cell's place among the active ones into `pos_buf` (-1 where none) - with codes, each place's cell into
   `aux_buf` too: how many are active. */
static int32_t vs_grid_pos(const uint8_t *restrict on_u8, const int64_t *restrict codes, size_t n_tot,
                           int32_t *restrict pos_buf, int32_t *restrict aux_buf)
{
  int32_t k_act = 0;

  if (codes != NULL)
  {
    k_act = vs_pos_coded(n_tot, codes, pos_buf, aux_buf);
  }
  else
  {
    k_act = vs_pos_on(n_tot, on_u8, pos_buf);
  }
  return k_act;
}

/* The cell `fi` at `p` joined to each active one of its own code a step of `kdf` leads to. */
static inline void vs_steps_coded(const int64_t *restrict codes, size_t fi, int32_t k_off,
                                  const ptrdiff_t *restrict kdf, const int32_t *restrict pos_buf,
                                  int32_t *restrict parent_buf, int32_t p)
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

/* The cell `fi` at `p` joined to each active one a step of `kdf` leads to. */
static inline void vs_steps_on(int32_t k_off, size_t fi, const ptrdiff_t *restrict kdf, const int32_t *restrict pos_buf,
                               int32_t *restrict parent_buf, int32_t p)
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

/* The active cell `fi` at place `p`, all its packed offsets inside the grid, joined to each active one their flat steps
   `kdf` lead to, with codes to those of its own code. */
static inline void vs_grid_join_steps(const int64_t *restrict codes, size_t fi, int32_t p,
                                      const ptrdiff_t *restrict kdf, int32_t k_off, const int32_t *restrict pos_buf,
                                      int32_t *restrict parent_buf)
{
  if (codes == NULL)
  {
    vs_steps_on(k_off, fi, kdf, pos_buf, parent_buf, p);
  }
  else
  {
    vs_steps_coded(codes, fi, k_off, kdf, pos_buf, parent_buf, p);
  }
}

/* The active cell `fi` at place `p` joined to the cell `nf` where that is active, with codes where it is of its own. */
static inline void vs_grid_join(const int64_t *restrict codes, size_t fi, int32_t p, size_t nf,
                                const int32_t *restrict pos_buf, int32_t *restrict parent_buf)
{
  const int32_t q = pos_buf[nf];

  if ((q >= 0) && ((codes == NULL) || (codes[fi] == codes[nf])))
  {
    vs_uf_union(parent_buf, p, q);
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
    const ptrdiff_t beside = (ptrdiff_t)fi + kdf[o];
    if (((uint32_t)n0 < (uint32_t)d0) && ((uint32_t)n1 < (uint32_t)d1) && ((uint32_t)n2 < (uint32_t)d2))
    {
      vs_grid_join(codes, fi, p, (size_t)beside, pos_buf, parent_buf);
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
      vs_grid_join(codes, fi, p, ((((size_t)n0 * (size_t)d1) + (size_t)n1) * (size_t)d2) + (size_t)n2, pos_buf, parent_buf);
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

/* The `k_act` active cells joined by their offsets, each labelled by its root. */
static void vs_grid_labelled(const int64_t *restrict codes, int32_t d0, int32_t d1, int32_t d2,
                             const int32_t *restrict offs3, int32_t n_off, int32_t k_act,
                             const int32_t *restrict pos_buf, int32_t *restrict parent_buf, int32_t *restrict label_out)
{
  int32_t   ko0[VS_OFFS_MOST];
  int32_t   ko1[VS_OFFS_MOST];
  int32_t   ko2[VS_OFFS_MOST];
  ptrdiff_t kdf[VS_OFFS_MOST];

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
}

int32_t vs_grid_cc(const uint8_t *restrict on_u8, const int64_t *restrict codes, int32_t ndim, int32_t d0, int32_t d1,
                   int32_t d2, const int32_t *restrict offs3, int32_t n_off, int32_t *restrict pos_buf,
                   int32_t *restrict parent_buf, int32_t *restrict aux_buf, int64_t *restrict coords_out,
                   int32_t *restrict label_out, int32_t *restrict starts_out)
{
  const bool    sound = vs_grid_sized(ndim, d0, d1, d2, n_off) && ((on_u8 != NULL) || (codes != NULL))
                     && (pos_buf != NULL) && (parent_buf != NULL) && (aux_buf != NULL) && (coords_out != NULL)
                     && (label_out != NULL) && ((codes != NULL) || (starts_out != NULL));
  const size_t  n_tot = sound ? ((size_t)d0 * (size_t)d1 * (size_t)d2) : 0U;
  const int32_t k_act = sound ? vs_grid_pos(on_u8, codes, n_tot, pos_buf, aux_buf) : 0;
  int32_t       found = 0;

  if (k_act > 0)
  {
    vs_grid_labelled(codes, d0, d1, d2, offs3, n_off, k_act, pos_buf, parent_buf, label_out);
  }
  if ((k_act > 0) && (codes != NULL))
  {
    vs_grid_coded(ndim, d0, d1, d2, k_act, pos_buf, coords_out);
    found = k_act;
  }
  else if (k_act > 0)
  {
    found = vs_grid_components(ndim, d0, d1, d2, k_act, pos_buf, parent_buf, aux_buf, coords_out, label_out,
                               starts_out);
  }
  else
  {
    /* no active cell, or no such grid */
  }
  return found;
}
