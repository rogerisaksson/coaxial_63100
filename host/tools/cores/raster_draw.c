/** raster_draw.c - C11 ascii3d triangle/cell raster and resolve kernels. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* The step in depth between neighbouring cells the wire is drawn at, a share of the depth, and past every coordinate a
 * drawing has, where a running least starts (ascii3d.py WIRE_STEP, FAR). */
#define RD_WIRE_STEP 0.018
#define RD_FAR       1e30

/* The library's entries, as tools.cores.raster_draw calls them. */
void rs_ascii3d_raster(int n_verts, const double *restrict pos, int n_tris,
                       const int32_t *restrict idx, const double *restrict nrm,
                       const double *restrict m, const double *restrict cam8,
                       int cols, int top, int bottom, int cull, const int32_t *restrict tints,
                       double *restrict sx, double *restrict sy, double *restrict ooz,
                       double *restrict vx, double *restrict vy, double *restrict vz,
                       double *restrict depth, double *restrict value, int32_t *restrict who);
void rs_ascii3d_resolve(const double *restrict depth, const double *restrict value,
                        const int32_t *restrict who, int width, int height, int cols,
                        int cell_rows, int supersample, const int32_t *restrict ramp_codes,
                        int ramp_len, int invert, int has_ink, int32_t ink_code,
                        int32_t ink_colour, int has_shades, const int32_t *restrict shades_lut,
                        int wire, double *restrict shade, double *restrict near_b,
                        int32_t *restrict paintbox, int32_t *restrict band,
                        int32_t *restrict out_code, int32_t *restrict out_tone,
                        int32_t *restrict out_len);

static inline int rd_clamp_int(double v, int lo, int hi)
{
  int held;
  if (!(v >= (double)lo))
  {
    held = lo;
  }
  else if (v >= (double)hi)
  {
    held = hi;
  }
  else
  {
    held = (int)v;
  }
  return held;
}

static void rd_ascii3d_fill(double *restrict depth, double *restrict value, int32_t *restrict who,
                            int32_t wear, double lit, const double *tri9, double area,
                            int first, int last, int left, int right, int top, int cols)
{
  const double x0 = tri9[0];
  const double py0 = tri9[1];
  const double x1 = tri9[2];
  const double py1 = tri9[3];
  const double x2 = tri9[4];
  const double py2 = tri9[5];
  const double oa = tri9[6];
  const double ob = tri9[7];
  const double og = tri9[8];
  const double inv = 1.0 / area;
  const double e0x = x2 - x1;
  const double e0y = py2 - py1;
  const double e1x = x0 - x2;
  const double e1y = py0 - py2;
  const double e2x = x1 - x0;
  const double e2y = py1 - py0;

  for (int py = first; py < last; py++)
  {
    const int    rel = py - top;
    const size_t row = (size_t)rel * (size_t)cols;
    const double dy1 = (double)py - py1;
    const double dy2 = (double)py - py2;
    const double dy0 = (double)py - py0;
    for (int px = left; px < right; px++)
    {
      const double w0 = ((e0x * dy1) - (e0y * ((double)px - x1))) * inv;
      if (w0 < 0.0)
      {
        continue;
      }
      const double w1 = ((e1x * dy2) - (e1y * ((double)px - x2))) * inv;
      if (w1 < 0.0)
      {
        continue;
      }
      const double w2 = ((e2x * dy0) - (e2y * ((double)px - x0))) * inv;
      if (w2 < 0.0)
      {
        continue;
      }
      const double here = ((w0 * oa) + (w1 * ob)) + (w2 * og);
      const size_t at = row + (size_t)px;
      if (here <= depth[at])
      {
        continue;
      }
      depth[at] = here;
      value[at] = lit;
      if (who != NULL)
      {
        who[at] = wear;
      }
    }
  }
}

/* The vertices seen from `cam8` (distance, scale, centre): screen x, y, nearness and view x, y, z; 0 behind. */
static void rd_project(int n_verts, const double *restrict pos, const double *restrict m, const double *restrict cam8,
                       double *restrict sx, double *restrict sy, double *restrict ooz, double *restrict vx,
                       double *restrict vy, double *restrict vz)
{
  const double distance = cam8[0];
  const double scale = cam8[1];
  const double cx = cam8[2];
  const double cy = cam8[3];
  for (int v = 0; v < n_verts; v++)
  {
    const size_t i = (size_t)v * 3u;
    const double px = pos[i];
    const double py = pos[i + 1u];
    const double pz = pos[i + 2u];
    const double z = ((m[6] * px) + (m[7] * py)) + (m[8] * pz);
    const double behind = distance - z;
    if (behind <= 1e-6)
    {
      sx[v] = 0.0;
      sy[v] = 0.0;
      ooz[v] = 0.0;
      vx[v] = 0.0;
      vy[v] = 0.0;
      vz[v] = 0.0;
      continue;
    }
    const double x = ((m[0] * px) + (m[1] * py)) + (m[2] * pz);
    const double y = ((m[3] * px) + (m[4] * py)) + (m[5] * pz);
    const double near_v = 1.0 / behind;
    ooz[v] = near_v;
    vx[v] = x;
    vy[v] = y;
    vz[v] = z;
    sx[v] = cx + ((scale * near_v) * x);
    sy[v] = cy - ((scale * near_v) * y);
  }
}

/* Lambert light on a face of normal `n3` at `pt3`, turned to the eye, from the lamp at `cam8[4..6]`. */
static double rd_tri_lit(const double *restrict m, const double *restrict n3, const double *restrict cam8,
                         const double *pt3)
{
  const double n0 = n3[0];
  const double n1 = n3[1];
  const double n2 = n3[2];
  double       nx = ((m[0] * n0) + (m[1] * n1)) + (m[2] * n2);
  double       ny = ((m[3] * n0) + (m[4] * n1)) + (m[5] * n2);
  double       nz = ((m[6] * n0) + (m[7] * n1)) + (m[8] * n2);
  double       ex = -pt3[0];
  double       ey = -pt3[1];
  double       ez = cam8[0] - pt3[2];
  double       elen = sqrt(((ex * ex) + (ey * ey)) + (ez * ez));
  if (elen == 0.0)
  {
    elen = 1.0;
  }
  ex /= elen;
  ey /= elen;
  ez /= elen;
  if ((((nx * ex) + (ny * ey)) + (nz * ez)) < 0.0)
  {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }
  double lx = cam8[4] - pt3[0];
  double ly = cam8[5] - pt3[1];
  double lz = cam8[6] - pt3[2];
  double llen = sqrt(((lx * lx) + (ly * ly)) + (lz * lz));
  if (llen == 0.0)
  {
    llen = 1.0;
  }
  lx /= llen;
  ly /= llen;
  lz /= llen;
  const double lam = ((nx * lx) + (ny * ly)) + (nz * lz);
  return (lam > 0.0) ? lam : 0.0;
}

static inline double rd_tri_span(double a, double b, double c, double *hi_out)
{
  double lo = (a < b) ? a : b;
  double hi = (a > b) ? a : b;
  *hi_out = (c > hi) ? c : hi;
  return (c < lo) ? c : lo;
}

static void rd_raster_emit_tri(size_t t, int a, int b, int c, int cols, int top, int bottom, int first, int last,
                               double x1, double py1, double x2, double py2, double oa, double ob, double og,
                               double area, const int32_t *restrict tints, const double *restrict nrm,
                               const double *restrict m, const double *restrict cam8, const double *restrict sx,
                               const double *restrict sy, const double *restrict vx, const double *restrict vy,
                               const double *restrict vz, int32_t tri, double *restrict depth, double *restrict value,
                               int32_t *restrict who)
{
  double       max_x = 0.0;
  const double min_x = rd_tri_span(sx[a], x1, x2, &max_x);
  int          left = rd_clamp_int(min_x, -2, cols + 2);
  int          right = rd_clamp_int(max_x, -2, cols + 2) + 1;
  if ((right > 0) && (left < cols))
  {
    const bool    tiny = ((right - left) == 1) && ((last - first) == 1);
    const double  pt3[3] = {((vx[a] + vx[b]) + vx[c]) / 3.0, ((vy[a] + vy[b]) + vy[c]) / 3.0,
                            ((vz[a] + vz[b]) + vz[c]) / 3.0};
    const double  lit = rd_tri_lit(m, &nrm[t], cam8, pt3);
    const int32_t wear = ((who != NULL) && (tints != NULL)) ? (tints[tri] + 1) : 0;
    const int     c_first = (first < top) ? top : first;
    const int     c_last = (last > bottom) ? bottom : last;
    left = (left < 0) ? 0 : left;
    right = (right > cols) ? cols : right;
    if (tiny)
    {
      double       near_z = (oa > ob) ? oa : ob;
      const size_t at = (((size_t)c_first - (size_t)top) * (size_t)cols) + (size_t)left;
      near_z = (og > near_z) ? og : near_z;
      if (near_z > depth[at])
      {
        if ((who != NULL) && (tints != NULL))
        {
          who[at] = wear;
        }
        depth[at] = near_z;
        value[at] = lit;
      }
    }
    else
    {
      const double tri9[9] = {sx[a], sy[a], x1, py1, x2, py2, oa, ob, og};
      rd_ascii3d_fill(depth, value, who, wear, lit, tri9, area, c_first, c_last, left, right, top, cols);
    }
  }
}

static void rd_raster_tri(int tri, int n_verts, const int32_t *restrict idx, const double *restrict nrm,
                          const double *restrict m, const double *restrict cam8, int cols, int top, int bottom,
                          int cull, const int32_t *restrict tints, const double *restrict sx,
                          const double *restrict sy, const double *restrict ooz, const double *restrict vx,
                          const double *restrict vy, const double *restrict vz, double *restrict depth,
                          double *restrict value, int32_t *restrict who)
{
  const size_t t = (size_t)tri * 3u;
  const int    a = (int)idx[t];
  const int    b = (int)idx[t + 1u];
  const int    c = (int)idx[t + 2u];
  if ((a >= 0) && (a < n_verts) && (b >= 0) && (b < n_verts) && (c >= 0) && (c < n_verts))
  {
    const double oa = ooz[a];
    double       ob = ooz[b];
    double       og = ooz[c];
    if ((oa != 0.0) && (ob != 0.0) && (og != 0.0))
    {
      double       high = 0.0;
      const double low = rd_tri_span(sy[a], sy[b], sy[c], &high);
      const int    first = rd_clamp_int(low, top - 2, bottom + 2);
      const int    last = rd_clamp_int(high, top - 2, bottom + 2) + 1;
      double       x1 = sx[b];
      double       py1 = sy[b];
      double       x2 = sx[c];
      double       py2 = sy[c];
      double       area = ((x1 - sx[a]) * (py2 - sy[a])) - ((py1 - sy[a]) * (x2 - sx[a]));
      if ((first < bottom) && (last > top) && !((area <= 0.0) && ((cull != 0) || (area == 0.0))))
      {
        if (area <= 0.0)
        {
          const double tx = x1;
          const double ty = py1;
          const double to = ob;
          x1 = x2;
          py1 = py2;
          x2 = tx;
          py2 = ty;
          ob = og;
          og = to;
          area = -area;
        }
        rd_raster_emit_tri(t, a, b, c, cols, top, bottom, first, last, x1, py1, x2, py2, oa, ob, og, area,
                           tints, nrm, m, cam8, sx, sy, vx, vy, vz, tri, depth, value, who);
      }
    }
  }
}

/** Rasterise `n_tris` triangles into `(depth, value, who)` matching `ascii3d.rasterise` (0-ULP). */
void rs_ascii3d_raster(int n_verts, const double *restrict pos, int n_tris,
                       const int32_t *restrict idx, const double *restrict nrm,
                       const double *restrict m, const double *restrict cam8,
                       int cols, int top, int bottom, int cull, const int32_t *restrict tints,
                       double *restrict sx, double *restrict sy, double *restrict ooz,
                       double *restrict vx, double *restrict vy, double *restrict vz,
                       double *restrict depth, double *restrict value, int32_t *restrict who)
{
  const bool laid = (cols > 0) && (bottom > top) && (n_verts >= 0) && (n_tris >= 0);
  if (laid)
  {
    const size_t deep = ((size_t)bottom - (size_t)top) * (size_t)cols;
    (void)memset(depth, 0, deep * sizeof(double));
    (void)memset(value, 0, deep * sizeof(double));
    if (who != NULL)
    {
      (void)memset(who, 0, deep * sizeof(int32_t));
    }
    rd_project(n_verts, pos, m, cam8, sx, sy, ooz, vx, vy, vz);
    for (int tri = 0; tri < n_tris; tri++)
    {
      rd_raster_tri(tri, n_verts, idx, nrm, m, cam8, cols, top, bottom, cull, tints, sx, sy, ooz, vx, vy, vz,
                    depth, value, who);
    }
  }
}

static bool rd_ascii3d_inked(const double *near_b, const int32_t *band, int at, int c, int r,
                             int width, int height)
{
  const double  here = near_b[at];
  const int32_t mine = band[at];
  const int     nb[4] = {(c > 0) ? (at - 1) : -1, ((c + 1) < width) ? (at + 1) : -1,
                         (r > 0) ? (at - width) : -1, ((r + 1) < height) ? (at + width) : -1};
  bool          inked = false;
  for (int k = 0; k < 4; k++)
  {
    const int other = nb[k];
    if (other >= 0)
    {
      const double  there = near_b[other];
      const int64_t jump = (int64_t)mine - (int64_t)band[other];
      if ((there == 0.0) || ((here - there) > (0.10 * here)) || (jump >= 2) || (jump <= -2))
      {
        inked = true;
        break;
      }
    }
  }
  return inked;
}

/* A cell's four neighbours - left, right, up, down - by their places in the picture, -1 off it. */
static inline void rd_cell_nbrs(int at, int c, int r, int width, int height, int nb[4])
{
  nb[0] = (c > 0) ? (at - 1) : -1;
  nb[1] = ((c + 1) < width) ? (at + 1) : -1;
  nb[2] = (r > 0) ? (at - width) : -1;
  nb[3] = ((r + 1) < height) ? (at + width) : -1;
}

static void rd_ascii3d_wire(const double *near_b, const int32_t *paintbox, int has_shades,
                            const int32_t *shades_lut, int32_t ink_colour, int at, int c, int r,
                            int width, int height, double z_lo, double z_hi,
                            int32_t *out_code, int32_t *out_tone)
{
  const double here = near_b[at];
  bool         horiz = false;
  bool         vert = false;
  int          nb[4];
  rd_cell_nbrs(at, c, r, width, height, nb);
  for (int k = 0; k < 4; k++)
  {
    const int other = nb[k];
    if (other >= 0)
    {
      const double there = near_b[other];
      if ((there == 0.0) || ((here - there) > (RD_WIRE_STEP * here)))
      {
        if (k < 2)
        {
          horiz = true;
        }
        else
        {
          vert = true;
        }
      }
    }
  }
  if (horiz || vert)
  {
    *out_code = (horiz && vert) ? (int32_t)'+' : (horiz ? (int32_t)'|' : (int32_t)'-');
    int32_t wearing = ((paintbox != NULL) && (paintbox[at] != 0)) ? (paintbox[at] - 1) : ink_colour;
    if ((wearing >= 0) && (has_shades != 0))
    {
      const double span = ((z_hi - z_lo) != 0.0) ? (z_hi - z_lo) : 1.0;
      int          third = rd_clamp_int(3.0 * (here - z_lo) / span, 0, 2);
      if (wearing < 256)
      {
        wearing = shades_lut[(wearing * 3) + third];
      }
    }
    *out_tone = wearing;
  }
  else
  {
    *out_code = 0x20;
    *out_tone = -1;
  }
}

static inline int rd_cell_samples(const double *restrict depth, const double *restrict value,
                                  const int32_t *restrict who, int r, int c, int cols, int cell_rows,
                                  int supersample, double *total_out, double *deep_out, int32_t *wore_out)
{
  double  total = 0.0;
  double  deep = 0.0;
  int     seen = 0;
  int32_t wore = 0;
  for (int dr = 0; dr < cell_rows; dr++)
  {
    const int base = (((r * cell_rows) + dr) * cols) + (c * supersample);
    for (int dc = 0; dc < supersample; dc++)
    {
      const double d = depth[base + dc];
      if (d != 0.0)
      {
        total += value[base + dc];
        seen++;
      }
      if (d > deep)
      {
        deep = d;
        wore = (who != NULL) ? who[base + dc] : 0;
      }
    }
  }
  *total_out = total;
  *deep_out = deep;
  *wore_out = wore;
  return seen;
}

/* Samples folded to cells: mean shade, nearest depth and paint, ink band; the depth span into `z_span`. */
static void rd_fold(const double *restrict depth, const double *restrict value, const int32_t *restrict who,
                    int width, int height, int cols, int cell_rows, int supersample, int invert, int has_ink,
                    int steps, double *restrict shade, double *restrict near_b, int32_t *restrict paintbox,
                    int32_t *restrict band, double *z_span)
{
  double z_lo = RD_FAR;
  double z_hi = 0.0;
  for (int r = 0; r < height; r++)
  {
    const int row = r * width;
    for (int c = 0; c < width; c++)
    {
      double    total = 0.0;
      double    deep = 0.0;
      int32_t   wore = 0;
      const int seen = rd_cell_samples(depth, value, who, r, c, cols, cell_rows, supersample, &total, &deep, &wore);
      const int at = row + c;
      shade[at] = (seen > 0) ? (total / (double)seen) : 0.0;
      near_b[at] = (seen > 0) ? deep : 0.0;
      if (paintbox != NULL)
      {
        paintbox[at] = (seen > 0) ? wore : 0;
      }
      if (seen > 0)
      {
        z_lo = (deep < z_lo) ? deep : z_lo;
        z_hi = (deep > z_hi) ? deep : z_hi;
      }
      if ((has_ink != 0) && (seen > 0))
      {
        const double lit = (invert != 0) ? (1.0 - shade[at]) : shade[at];
        /* Held to an `int`'s range ahead of its cast; the bands' steps are taken in 64 bits below. */
        band[at] = (int32_t)rd_clamp_int((1.0 - lit) * (double)steps, INT32_MIN, INT32_MAX);
      }
      else
      {
        band[at] = 0;
      }
    }
  }
  z_span[0] = z_lo;
  z_span[1] = z_hi;
}

static inline void rd_resolve_lit(const int32_t *restrict ramp_codes, int ramp_len, int invert, int has_ink,
                                  int32_t ink_code, int32_t ink_colour, int has_shades,
                                  const int32_t *restrict shades_lut, int wire, const double *restrict shade,
                                  const double *restrict near_b, const int32_t *restrict paintbox,
                                  const int32_t *restrict band, const double *z_span, int at, int c, int r,
                                  int width, int height, int32_t *out_code, int32_t *out_tone)
{
  const int steps = ramp_len - 1;
  if (wire != 0)
  {
    rd_ascii3d_wire(near_b, paintbox, has_shades, shades_lut, ink_colour, at, c, r, width, height,
                    z_span[0], z_span[1], out_code, out_tone);
  }
  else if ((has_ink != 0) && rd_ascii3d_inked(near_b, band, at, c, r, width, height))
  {
    *out_code = ink_code;
    *out_tone = ink_colour;
  }
  else
  {
    const double cl = (shade[at] < 0.0) ? 0.0 : ((shade[at] > 1.0) ? 1.0 : shade[at]);
    int          ridx = rd_clamp_int((1.0 - cl) * (double)steps, 0, steps);
    ridx = (invert != 0) ? (steps - ridx) : ridx;
    *out_code = ramp_codes[ridx];
    int32_t wear = ((paintbox != NULL) && (paintbox[at] != 0)) ? (paintbox[at] - 1) : -1;
    if ((wear >= 0) && (has_shades != 0) && (wear < 256))
    {
      const int64_t denom = (steps > 1) ? (int64_t)steps : 1;
      const int64_t deep3 = ((int64_t)band[at] * 3) / denom;
      const int     third = (deep3 < 0) ? 0 : ((deep3 > 2) ? 2 : (int)deep3);
      wear = shades_lut[(wear * 3) + third];
    }
    *out_tone = wear;
  }
}

/** Downsample framebuffer into per-cell `(code, tone)` and trimmed `row_len` (`ascii3d.resolve`). */
void rs_ascii3d_resolve(const double *restrict depth, const double *restrict value,
                        const int32_t *restrict who, int width, int height, int cols,
                        int cell_rows, int supersample, const int32_t *restrict ramp_codes,
                        int ramp_len, int invert, int has_ink, int32_t ink_code,
                        int32_t ink_colour, int has_shades, const int32_t *restrict shades_lut,
                        int wire, double *restrict shade, double *restrict near_b,
                        int32_t *restrict paintbox, int32_t *restrict band,
                        int32_t *restrict out_code, int32_t *restrict out_tone,
                        int32_t *restrict out_len)
{
  /* A sample and a cell are placed in an `int`: a cell row wider than the framebuffer's, or a
   * framebuffer of more samples than an `int` counts, is refused. */
  bool fits = (width > 0) && (height > 0) && (cols > 0) && (cell_rows > 0) && (supersample > 0) && (ramp_len > 0);
  if (fits)
  {
    const int cell_max = INT32_MAX / cols;
    fits = (((int64_t)width * (int64_t)supersample) <= (int64_t)cols)
           && (((int64_t)height * (int64_t)cell_rows) <= (int64_t)cell_max);
  }
  if (fits)
  {
    const int32_t bg_code = (invert != 0) ? ramp_codes[0] : ramp_codes[ramp_len - 1];
    double        z_span[2];
    rd_fold(depth, value, who, width, height, cols, cell_rows, supersample, invert, has_ink, ramp_len - 1, shade,
            near_b, paintbox, band, z_span);
    for (int r = 0; r < height; r++)
    {
      const int row = r * width;
      for (int c = 0; c < width; c++)
      {
        const int at = row + c;
        if (near_b[at] == 0.0)
        {
          out_code[at] = bg_code;
          out_tone[at] = -1;
        }
        else
        {
          rd_resolve_lit(ramp_codes, ramp_len, invert, has_ink, ink_code, ink_colour, has_shades, shades_lut, wire,
                         shade, near_b, paintbox, band, z_span, at, c, r, width, height, &out_code[at], &out_tone[at]);
        }
      }
      int end = width;
      while ((end > 0) && (out_code[row + end - 1] == bg_code) && (out_tone[row + end - 1] == -1))
      {
        end--;
      }
      out_len[r] = (int32_t)end;
    }
  }
}
