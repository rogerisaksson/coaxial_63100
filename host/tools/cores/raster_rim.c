/** raster_rim.c - C11 Braille colour-run encoder and swept rotor rim dot kernels. */
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/** Fused DOD Braille colour-key pack, carry-across-blanks, and flat SoA run-length encoder. */
int64_t rs_braille_runs(const uint8_t *restrict cells, const double *restrict ink, int ink_step,
                        int width, int height, int n_ov, const int32_t *restrict ov_r,
                        const int32_t *restrict ov_c, const int64_t *restrict ov_k,
                        int64_t *restrict key_buf, int32_t *restrict row_off,
                        int32_t *restrict run_at, int32_t *restrict run_end,
                        int64_t *restrict run_key)
{
  if (width <= 0 || height <= 0)
  {
    if (height == 0)
    {
      row_off[0] = 0;
    }
    return 0;
  }
  const size_t  n = (size_t)width * (size_t)height;
  const int64_t step = (ink_step > 1) ? (int64_t)ink_step : 1;
  if (step == 1)
  {
    for (size_t i = 0u; i < n; i++)
    {
      const size_t  o = i * 3u;
      const double  dr = (ink[o] > 0.0) ? ((ink[o] < 255.0) ? ink[o] : 255.0) : 0.0;
      const double  dg = (ink[o + 1u] > 0.0) ? ((ink[o + 1u] < 255.0) ? ink[o + 1u] : 255.0) : 0.0;
      const double  db = (ink[o + 2u] > 0.0) ? ((ink[o + 2u] < 255.0) ? ink[o + 2u] : 255.0) : 0.0;
      const int32_t r = (int32_t)dr;
      const int32_t g = (int32_t)dg;
      const int32_t b = (int32_t)db;
      const int32_t pk = (int32_t)(((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b);
      key_buf[i] = (int64_t)((cells[i] > 0u) ? pk : -1);
    }
  }
  else
  {
    for (size_t i = 0u; i < n; i++)
    {
      const size_t   o = i * 3u;
      const double   dr = (ink[o] > 0.0) ? ((ink[o] < 255.0) ? ink[o] : 255.0) : 0.0;
      const double   dg = (ink[o + 1u] > 0.0) ? ((ink[o + 1u] < 255.0) ? ink[o + 1u] : 255.0) : 0.0;
      const double   db = (ink[o + 2u] > 0.0) ? ((ink[o + 2u] < 255.0) ? ink[o + 2u] : 255.0) : 0.0;
      const uint64_t r = (uint64_t)(((int64_t)dr / step) * step);
      const uint64_t g = (uint64_t)(((int64_t)dg / step) * step);
      const uint64_t b = (uint64_t)(((int64_t)db / step) * step);
      key_buf[i] = (cells[i] > 0u) ? (int64_t)((r << 16) | (g << 8) | b) : -1;
    }
  }
  for (int j = 0; j < n_ov; j++)
  {
    const int32_t rr = ov_r[j], cc = ov_c[j];
    if (rr >= 0 && rr < height && cc >= 0 && cc < width)
    {
      key_buf[(size_t)rr * (size_t)width + (size_t)cc] = ov_k[j];
    }
  }
  int32_t total = 0;
  for (int r = 0; r < height; r++)
  {
    row_off[r] = total;
    const int64_t *row_k = key_buf + (size_t)r * (size_t)width;
    int64_t        carry = -1;
    int32_t        start = total;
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
  return (int64_t)total;
}

/** Mark 4-neighbor-thinned swept rotor rim dots `(px[i], py[i])` into `rim` (`height x width`). */
void rs_rim_dots(const int32_t *restrict px, const int32_t *restrict py, int n,
                 int width, int height, uint8_t *restrict rim)
{
  if (n <= 0 || width <= 0 || height <= 0)
  {
    return;
  }
  const size_t sw = (size_t)width;
  for (int i = 0; i < n; i++)
  {
    const int x = px[i], y = py[i];
    if (x < 0 || x >= width || y < 0 || y >= height)
    {
      continue;
    }
    const size_t o = (size_t)y * sw + (size_t)x;
    if (rim[o] || (y > 0 && rim[o - sw]) || (y + 1 < height && rim[o + sw]) ||
        (x > 0 && rim[o - 1u]) || (x + 1 < width && rim[o + 1u]))
    {
      continue;
    }
    rim[o] = 1u;
  }
}

/** Fused DOD swept-rotor ring projection, arc-length resample, and 4-neighbor thinning (`n_pts <= 256`). */
void rs_swept_rings(int n_rings, int n_pts, const double *restrict rings,
                    const double *restrict spots, const double *restrict turn9,
                    const double *restrict at3, const double *restrict m9,
                    const double *restrict c3, double distance, double scale, double cx, double cy,
                    double aspect, double rim_every, int width, int height, uint8_t *restrict rim)
{
  if (n_rings <= 0 || n_pts <= 1 || n_pts > 256 || width <= 0 || height <= 0 || !(rim_every > 0.0))
  {
    return;
  }
  const double t0 = turn9[0], t1 = turn9[1], t2 = turn9[2];
  const double t3 = turn9[3], t4 = turn9[4], t5 = turn9[5];
  const double t6 = turn9[6], t7 = turn9[7], t8 = turn9[8];
  const double m0 = m9[0], m1 = m9[1], m2 = m9[2];
  const double m3 = m9[3], m4 = m9[4], m5 = m9[5];
  const double m6 = m9[6], m7 = m9[7], m8 = m9[8];
  const double c0 = c3[0], c1 = c3[1], c2 = c3[2];
  const double cr0 = (c0 * m0 + c1 * m1) + c2 * m2;
  const double cr1 = (c0 * m3 + c1 * m4) + c2 * m5;
  const double cr2 = (c0 * m6 + c1 * m7) + c2 * m8;
  const size_t sw_row = (size_t)width;
  double       sx[257], sy[257], sw[257], ds[256], knots[257];
  uint8_t      seg[256];

  for (int r = 0; r < n_rings; r++)
  {
    const double *ring = rings + (size_t)r * (size_t)n_pts * 3u;
    const double *sp = spots + (size_t)r * 3u;
    const double  hx = at3[0] + ((t0 * sp[0] + t1 * sp[1]) + t2 * sp[2]);
    const double  hy = at3[1] + ((t3 * sp[0] + t4 * sp[1]) + t5 * sp[2]);
    const double  hz = at3[2] + ((t6 * sp[0] + t7 * sp[1]) + t8 * sp[2]);
    for (int i = 0; i < n_pts; i++)
    {
      const size_t o = (size_t)i * 3u;
      const double rx = ring[o], ry = ring[o + 1u], rz = ring[o + 2u];
      const double px = ((t0 * rx + t1 * ry) + t2 * rz) + hx;
      const double py = ((t3 * rx + t4 * ry) + t5 * rz) + hy;
      const double pz = ((t6 * rx + t7 * ry) + t8 * rz) + hz;
      const double qx = ((px * m0 + py * m1) + pz * m2) - cr0;
      const double qy = ((px * m3 + py * m4) + pz * m5) - cr1;
      const double qz = ((px * m6 + py * m7) + pz * m8) - cr2;
      const double dd = distance - qz;
      const double safe_dd = (dd != 0.0) ? dd : 1.0;
      const double inv_dd = 1.0 / safe_dd;
      const double w = (dd != 0.0) ? inv_dd : 0.0;
      const double sw_k = scale * w;
      sx[i] = cx + sw_k * qx;
      sy[i] = cy - sw_k * aspect * qy;
      sw[i] = w;
    }
    sx[n_pts] = sx[0];
    sy[n_pts] = sy[0];
    sw[n_pts] = sw[0];
    knots[0] = 0.0;
    for (int i = 0; i < n_pts; i++)
    {
      const int    ok = (sw[i] > 0.0) & (sw[i + 1] > 0.0);
      const double d = ok ? hypot(sx[i + 1] - sx[i], sy[i + 1] - sy[i]) : 0.0;
      seg[i] = (uint8_t)ok;
      ds[i] = d;
      knots[i + 1] = knots[i] + d;
    }
    const double total = knots[n_pts];
    if (!isfinite(total) || total < 1.0)
    {
      continue;
    }
    const int    max_dots = (width > INT_MAX / height) ? INT_MAX : (width * height);
    const double raw_n = rint(total / rim_every);
    const int    n_dot = (!isfinite(raw_n) || raw_n >= (double)max_dots)
                           ? max_dots
                           : ((raw_n < 1.0) ? 1 : (int)raw_n);
    const double step = total / (double)n_dot;
    int          k = 0;
    for (int i = 0; i < n_dot; i++)
    {
      const double ask = (double)i * step;
      while (k + 1 < n_pts && knots[k + 1] <= ask)
      {
        k++;
      }
      if (!seg[k] || ds[k] <= 1e-9)
      {
        continue;
      }
      const int    j = (k + 1 < n_pts) ? (k + 1) : 0;
      const double t = (ask - knots[k]) / ds[k];
      const double fx = sx[k] + (sx[j] - sx[k]) * t;
      const double fy = sy[k] + (sy[j] - sy[k]) * t;
      if (!isfinite(fx) || !isfinite(fy) || fx < -0.5 || fx >= (double)width || fy < -0.5 ||
          fy >= (double)height)
      {
        continue;
      }
      const int px = (int)rint(fx);
      const int py = (int)rint(fy);
      if (px < 0 || px >= width || py < 0 || py >= height)
      {
        continue;
      }
      const size_t o = (size_t)py * sw_row + (size_t)px;
      if (rim[o] || (py > 0 && rim[o - sw_row]) || (py + 1 < height && rim[o + sw_row]) ||
          (px > 0 && rim[o - 1u]) || (px + 1 < width && rim[o + 1u]))
      {
        continue;
      }
      rim[o] = 1u;
    }
  }
}
