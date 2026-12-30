/** raster_rim.c - C11 Braille colour-run encoder and swept rotor rim dot kernels. */
#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The library's entries, as tools.cores.raster_braille calls them. */
int64_t rs_braille_runs(const uint8_t *restrict cells, const double *restrict ink, int ink_step,
                        int width, int height, int n_ov, const int32_t *restrict ov_r,
                        const int32_t *restrict ov_c, const int64_t *restrict ov_k,
                        int64_t *restrict key_buf, int32_t *restrict row_off,
                        int32_t *restrict run_at, int32_t *restrict run_end,
                        int64_t *restrict run_key);
void    rs_rim_dots(const int32_t *restrict px, const int32_t *restrict py, int n,
                    int width, int height, uint8_t *restrict rim);
void    rs_swept_rings(int n_rings, int n_pts, const double *restrict rings,
                       const double *restrict spots, const double *restrict turn9,
                       const double *restrict at3, const double *restrict m9,
                       const double *restrict c3, double distance, double scale, double cx, double cy,
                       double aspect, double rim_every, int width, int height, uint8_t *restrict rim);

static void rr_pack_step(const uint8_t *restrict cells, const double *restrict ink, size_t n, int64_t step,
                         int64_t *restrict key_buf)
{
  for (size_t i = 0u; i < n; i++)
  {
    const size_t   o = i * 3u;
    const double   dr = (ink[o] > 0.0) ? ((ink[o] < 255.0) ? ink[o] : 255.0) : 0.0;
    const double   dg = (ink[o + 1u] > 0.0) ? ((ink[o + 1u] < 255.0) ? ink[o + 1u] : 255.0) : 0.0;
    const double   db = (ink[o + 2u] > 0.0) ? ((ink[o + 2u] < 255.0) ? ink[o + 2u] : 255.0) : 0.0;
    const int64_t  qr = ((int64_t)dr / step) * step;
    const int64_t  qg = ((int64_t)dg / step) * step;
    const int64_t  qb = ((int64_t)db / step) * step;
    const uint64_t r = (uint64_t)qr;
    const uint64_t g = (uint64_t)qg;
    const uint64_t b = (uint64_t)qb;
    const uint64_t bits = (r << 16u) | (g << 8u) | b;
    const int64_t  pk = (int64_t)bits;
    key_buf[i] = (cells[i] > 0u) ? pk : -1;
  }
}

static int32_t rr_scan_runs(int width, int height, const int64_t *restrict key_buf, int32_t *restrict row_off,
                            int32_t *restrict run_at, int32_t *restrict run_end, int64_t *restrict run_key)
{
  int32_t total = 0;
  for (int r = 0; r < height; r++)
  {
    row_off[r] = total;
    const int64_t *row_k = &key_buf[(size_t)r * (size_t)width];
    int64_t        carry = -1;
    const int32_t  start = total;
    int64_t        cur_k = -1;
    int32_t        cur_at = 0;
    for (int c = 0; c < width; c++)
    {
      const int64_t raw = row_k[c];
      carry = (raw >= 0) ? raw : carry;
      const int64_t eff = (raw >= 0) ? raw : ((carry >= 0) ? (carry & 0xFFFFFFLL) : -1LL);
      if (c == 0)
      {
        cur_k = eff;
        cur_at = 0;
      }
      else if (eff != cur_k)
      {
        run_at[total] = cur_at;
        run_end[total] = c;
        run_key[total] = cur_k;
        total++;
        cur_k = eff;
        cur_at = c;
      }
      else
      {
        /* Run continues at the same colour. */
      }
    }
    if (carry < 0)
    {
      total = start;
    }
    else
    {
      run_at[total] = cur_at;
      run_end[total] = width;
      run_key[total] = cur_k;
      total++;
    }
  }
  row_off[height] = total;
  return total;
}

/* Each cell's key of its ink's whole bytes, -1 where it is blank. */
static void rr_pack_plain(size_t n, const double *restrict ink, int64_t *restrict key_buf,
                          const uint8_t *restrict cells)
{
  for (size_t i = 0u; i < n; i++)
  {
    const size_t   o = i * 3u;
    const double   dr = (ink[o] > 0.0) ? ((ink[o] < 255.0) ? ink[o] : 255.0) : 0.0;
    const double   dg = (ink[o + 1u] > 0.0) ? ((ink[o + 1u] < 255.0) ? ink[o + 1u] : 255.0) : 0.0;
    const double   db = (ink[o + 2u] > 0.0) ? ((ink[o + 2u] < 255.0) ? ink[o + 2u] : 255.0) : 0.0;
    const uint32_t pk_u = (((uint32_t)(int32_t)dr) << 16u) | (((uint32_t)(int32_t)dg) << 8u) |
                          ((uint32_t)(int32_t)db);
    key_buf[i] = (cells[i] > 0u) ? (int64_t)pk_u : -1;
  }
}

/* The picture's cells keyed, the overlay's over them, and its rows' runs told: how many. */
static int64_t rr_runs_told(int width, int height, int ink_step, const double *restrict ink, int64_t *restrict key_buf,
                            const uint8_t *restrict cells, int n_ov, const int32_t *restrict ov_r,
                            const int32_t *restrict ov_c, const int64_t *restrict ov_k, int32_t *restrict row_off,
                            int32_t *restrict run_at, int32_t *restrict run_end, int64_t *restrict run_key)
{
  const size_t  n = (size_t)width * (size_t)height;
  const int64_t step = (ink_step > 1) ? (int64_t)ink_step : 1;
  if (step == 1)
  {
    rr_pack_plain(n, ink, key_buf, cells);
  }
  else
  {
    rr_pack_step(cells, ink, n, step, key_buf);
  }
  for (int j = 0; j < n_ov; j++)
  {
    const int32_t rr = ov_r[j];
    const int32_t cc = ov_c[j];
    if ((rr >= 0) && (rr < height) && (cc >= 0) && (cc < width))
    {
      key_buf[((size_t)rr * (size_t)width) + (size_t)cc] = ov_k[j];
    }
  }
  return (int64_t)rr_scan_runs(width, height, key_buf, row_off, run_at, run_end, run_key);
}

/** Fused DOD Braille colour-key pack, carry-across-blanks, and flat SoA run-length encoder. */
int64_t rs_braille_runs(const uint8_t *restrict cells, const double *restrict ink, int ink_step,
                        int width, int height, int n_ov, const int32_t *restrict ov_r,
                        const int32_t *restrict ov_c, const int64_t *restrict ov_k,
                        int64_t *restrict key_buf, int32_t *restrict row_off,
                        int32_t *restrict run_at, int32_t *restrict run_end,
                        int64_t *restrict run_key)
{
  int64_t total = 0;
  if ((width > 0) && (height > 0))
  {
    total = rr_runs_told(width, height, ink_step, ink, key_buf, cells, n_ov, ov_r, ov_c, ov_k, row_off, run_at, run_end,
                         run_key);
  }
  else if (height == 0)
  {
    row_off[0] = 0;
  }
  else
  {
    /* Rows of no width. */
  }
  return total;
}

static inline bool rr_rim_free(const uint8_t *restrict rim, int x, int y, int width, int height)
{
  const size_t sw = (size_t)width;
  const size_t o = ((size_t)y * sw) + (size_t)x;
  return (rim[o] == 0u) && !((y > 0) && (rim[o - sw] != 0u)) && !(((y + 1) < height) && (rim[o + sw] != 0u)) &&
         !((x > 0) && (rim[o - 1u] != 0u)) && !(((x + 1) < width) && (rim[o + 1u] != 0u));
}

/** Mark 4-neighbor-thinned swept rotor rim dots `(px[i], py[i])` into `rim` (`height x width`). */
void rs_rim_dots(const int32_t *restrict px, const int32_t *restrict py, int n,
                 int width, int height, uint8_t *restrict rim)
{
  const int    dots = ((width > 0) && (height > 0)) ? n : 0;
  const size_t sw = (size_t)width;
  for (int i = 0; i < dots; i++)
  {
    const int x = px[i];
    const int y = py[i];
    if ((x >= 0) && (x < width) && (y >= 0) && (y < height) && rr_rim_free(rim, x, y, width, height))
    {
      rim[((size_t)y * sw) + (size_t)x] = 1u;
    }
  }
}

/* Whether a dot at (fx, fy) rounds off a picture `width` by `height`, or is no number. */
static inline bool rr_off_picture(double fx, double fy, int width, int height)
{
  return (isfinite(fx) == 0) || (isfinite(fy) == 0) || (fx < -0.5) || (fx >= (double)width) || (fy < -0.5) ||
         (fy >= (double)height);
}

/* A ring's dots laid along it, evenly and as near `rim_every` apart as makes them whole. */
static void rr_ring_dots(int width, int height, double total, double rim_every, int n_pts, const double *knots,
                         const uint8_t *seg, const double *ds, const double *sx, const double *sy,
                         uint8_t *restrict rim)
{
  const size_t sw_row = (size_t)width;
  const int    max_dots = (width > (INT_MAX / height)) ? INT_MAX : (width * height);
  const double raw_n = rint(total / rim_every);
  const int    n_dot = ((isfinite(raw_n) == 0) || (raw_n >= (double)max_dots))
                         ? max_dots
                         : ((raw_n < 1.0) ? 1 : (int)raw_n);
  const double step = total / (double)n_dot;
  int          k = 0;
  for (int i = 0; i < n_dot; i++)
  {
    const double ask = (double)i * step;
    while (((k + 1) < n_pts) && (knots[k + 1] <= ask))
    {
      k++;
    }
    if ((seg[k] == 0u) || (ds[k] <= 1e-9))
    {
      continue;
    }
    const int    j = ((k + 1) < n_pts) ? (k + 1) : 0;
    const double t = (ask - knots[k]) / ds[k];
    const double fx = sx[k] + ((sx[j] - sx[k]) * t);
    const double fy = sy[k] + ((sy[j] - sy[k]) * t);
    if (rr_off_picture(fx, fy, width, height))
    {
      continue;
    }
    const int px = (int)rint(fx);
    const int py = (int)rint(fy);
    if ((px >= 0) && (px < width) && (py >= 0) && (py < height) && rr_rim_free(rim, px, py, width, height))
    {
      rim[((size_t)py * sw_row) + (size_t)px] = 1u;
    }
  }
}

static void rr_emit_ring(int n_pts, const double *sx, const double *sy, const double *ds, const double *knots,
                         const uint8_t *seg, double rim_every, int width, int height, uint8_t *restrict rim)
{
  const double total = knots[n_pts];
  if ((isfinite(total) != 0) && (total >= 1.0))
  {
    rr_ring_dots(width, height, total, rim_every, n_pts, knots, seg, ds, sx, sy, rim);
  }
}

/** Fused DOD swept-rotor ring projection, arc-length resample, and 4-neighbor thinning (`n_pts <= 256`). */
void rs_swept_rings(int n_rings, int n_pts, const double *restrict rings,
                    const double *restrict spots, const double *restrict turn9,
                    const double *restrict at3, const double *restrict m9,
                    const double *restrict c3, double distance, double scale, double cx, double cy,
                    double aspect, double rim_every, int width, int height, uint8_t *restrict rim)
{
  if ((n_rings > 0) && (n_pts > 1) && (n_pts <= 256) && (width > 0) && (height > 0) && (rim_every > 0.0))
  {
    const double cr0 = ((c3[0] * m9[0]) + (c3[1] * m9[1])) + (c3[2] * m9[2]);
    const double cr1 = ((c3[0] * m9[3]) + (c3[1] * m9[4])) + (c3[2] * m9[5]);
    const double cr2 = ((c3[0] * m9[6]) + (c3[1] * m9[7])) + (c3[2] * m9[8]);
    double       sx[257];
    double       sy[257];
    double       sw[257];
    double       ds[256];
    double       knots[257];
    uint8_t      seg[256];
    for (int r = 0; r < n_rings; r++)
    {
      const double *ring = &rings[(size_t)r * (size_t)n_pts * 3u];
      const double *sp = &spots[(size_t)r * 3u];
      const double  hx = at3[0] + (((turn9[0] * sp[0]) + (turn9[1] * sp[1])) + (turn9[2] * sp[2]));
      const double  hy = at3[1] + (((turn9[3] * sp[0]) + (turn9[4] * sp[1])) + (turn9[5] * sp[2]));
      const double  hz = at3[2] + (((turn9[6] * sp[0]) + (turn9[7] * sp[1])) + (turn9[8] * sp[2]));
      for (int i = 0; i < n_pts; i++)
      {
        const size_t o = (size_t)i * 3u;
        const double px = (((turn9[0] * ring[o]) + (turn9[1] * ring[o + 1u])) + (turn9[2] * ring[o + 2u])) + hx;
        const double py = (((turn9[3] * ring[o]) + (turn9[4] * ring[o + 1u])) + (turn9[5] * ring[o + 2u])) + hy;
        const double pz = (((turn9[6] * ring[o]) + (turn9[7] * ring[o + 1u])) + (turn9[8] * ring[o + 2u])) + hz;
        const double dd = distance - ((((px * m9[6]) + (py * m9[7])) + (pz * m9[8])) - cr2);
        const double w = (dd != 0.0) ? (1.0 / dd) : 0.0;
        sx[i] = cx + ((scale * w) * ((((px * m9[0]) + (py * m9[1])) + (pz * m9[2])) - cr0));
        sy[i] = cy - (((scale * w) * aspect) * ((((px * m9[3]) + (py * m9[4])) + (pz * m9[5])) - cr1));
        sw[i] = w;
      }
      sx[n_pts] = sx[0];
      sy[n_pts] = sy[0];
      sw[n_pts] = sw[0];
      knots[0] = 0.0;
      for (int i = 0; i < n_pts; i++)
      {
        const bool   ok = (sw[i] > 0.0) & (sw[i + 1] > 0.0);
        const double d = ok ? hypot(sx[i + 1] - sx[i], sy[i + 1] - sy[i]) : 0.0;
        seg[i] = ok ? 1u : 0u;
        ds[i] = d;
        knots[i + 1] = knots[i] + d;
      }
      rr_emit_ring(n_pts, sx, sy, ds, knots, seg, rim_every, width, height, rim);
    }
  }
}
