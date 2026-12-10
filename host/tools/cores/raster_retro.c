/** raster_retro.c - SIMD C11 kernels for FLIR thermal ironbow, CRT degauss/brownout/H-sync,
 *  P7 phosphor radar trail, gimbal RF-multipath glitch, analog VU needle, and Sync-Ratio scope.
 */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static inline uint64_t rr_next_u64(uint64_t *state)
{
  uint64_t z = (*state += 0x9E3779B97F4A7C15ULL);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31);
}

/** Fast branchless vectorisable sine approximation (max error ~0.0011, zero libm calls). */
static inline double rr_fast_sin(double x)
{
  const double inv_tau = 0.15915494309189533577;
  const double tau = 6.28318530717958647692;
  const double pi = 3.14159265358979323846;
  const double k = floor(x * inv_tau + 0.5);
  const double y = x - k * tau;
  const double ay = (y < 0.0) ? -y : y;
  const double raw = (4.0 / pi) * y - (4.0 / (pi * pi)) * y * ay;
  const double araw = (raw < 0.0) ? -raw : raw;
  return 0.225 * (raw * araw - raw) + raw;
}

static inline double rr_clamp01(double v)
{
  const double lo = (v > 0.0) ? v : 0.0;
  return (lo < 1.0) ? lo : 1.0;
}

static inline float rr_clamp01f(float v)
{
  const float lo = (v > 0.0f) ? v : 0.0f;
  return (lo < 1.0f) ? lo : 1.0f;
}

/** Branchless unit-stride SoA SIMD FLIR ironbow grading directly on raster depth + RGBA buffer.
 *  Cold airframe maps to deep indigo/violet; hot motor/board/sink thermal parts blaze
 *  crimson -> molten amber -> incandescent white scaled by live peak temperature `peak_c`.
 */
void rs_flir_grade(const double *restrict depth, uint8_t *restrict rgba, int n_px,
                   double peak_c, double ambient_c)
{
  if (n_px <= 0)
  {
    return;
  }
  const float span_c = (float)((peak_c - ambient_c > 1.0) ? (peak_c - ambient_c) : 1.0);
  const float hot_boost = rr_clamp01f(span_c * (1.0f / 65.0f));
  const float warm_k = 0.65f + 0.55f * hot_boost;
  const float lum_k = 0.36f + 0.16f * hot_boost;
  float       r_in[64];
  float       g_in[64];
  float       b_in[64];
  float       r_out[64];
  float       g_out[64];
  float       b_out[64];
  for (int base = 0; base < n_px; base += 64)
  {
    const int n = (n_px - base < 64) ? (n_px - base) : 64;
    for (int j = 0; j < n; j++)
    {
      const size_t o = (size_t)(base + j) * 4u;
      r_in[j] = (float)rgba[o] * (1.0f / 255.0f);
      g_in[j] = (float)rgba[o + 1u] * (1.0f / 255.0f);
      b_in[j] = (float)rgba[o + 2u] * (1.0f / 255.0f);
    }
    /* Pure unit-stride float SIMD loop (8-wide AVX/AVX2, 16-wide AVX-512, SVE2/SME2). */
    for (int j = 0; j < n; j++)
    {
      const float r0 = r_in[j];
      const float g0 = g_in[j];
      const float b0 = b_in[j];
      const float lum = 0.299f * r0 + 0.587f * g0 + 0.114f * b0;
      const float warm_raw = (r0 - b0) * 0.95f + (r0 - g0) * 0.35f;
      const float warm = (warm_raw > 0.0f) ? warm_raw : 0.0f;
      const float heat = rr_clamp01f(0.14f + lum_k * lum + warm * warm_k);
      const float t0 = rr_clamp01f(heat * (1.0f / 0.28f));
      const float t1 = rr_clamp01f((heat - 0.28f) * (1.0f / 0.28f));
      const float t2 = rr_clamp01f((heat - 0.56f) * (1.0f / 0.26f));
      const float t3 = rr_clamp01f((heat - 0.82f) * (1.0f / 0.18f));
      const float fr = 12.0f + 48.0f * t0 + 136.0f * t1 + 54.0f * t2 + 5.0f * t3;
      const float fg = 14.0f + 10.0f * t0 + 18.0f * t1 + 128.0f * t2 + 80.0f * t3;
      const float fb = 52.0f + 78.0f * t0 - 38.0f * t1 - 68.0f * t2 + 206.0f * t3;
      r_out[j] = (fr < 0.0f) ? 0.0f : ((fr > 255.0f) ? 255.0f : fr);
      g_out[j] = (fg < 0.0f) ? 0.0f : ((fg > 255.0f) ? 255.0f : fg);
      b_out[j] = (fb < 0.0f) ? 0.0f : ((fb > 255.0f) ? 255.0f : fb);
    }
    for (int j = 0; j < n; j++)
    {
      if (depth[base + j] > 0.0)
      {
        const size_t o = (size_t)(base + j) * 4u;
        rgba[o] = (uint8_t)(int)(r_out[j] + 0.5f);
        rgba[o + 1u] = (uint8_t)(int)(g_out[j] + 0.5f);
        rgba[o + 2u] = (uint8_t)(int)(b_out[j] + 0.5f);
      }
    }
  }
}

/** Branchless SIMD per-row CRT degauss shear, HV brownout pinch, and H-sync lock-in solver. */
void rs_crt_degauss_grid(int height, int width, double u, double env, double brownout,
                         double hum_phase, double hsync_u, int32_t *restrict shift_row,
                         uint8_t *restrict pinch_cols, uint8_t *restrict chroma_row)
{
  if (height <= 0 || width <= 0)
  {
    return;
  }
  const double inv_h = 1.0 / (double)((height > 1) ? (height - 1) : 1);
  const double y_wave = u * (double)(height - 1);
  const double inv_band = 1.0 / ((height * 0.28 > 2.5) ? (height * 0.28) : 2.5);
  const double pinch_base = (brownout > 0.08) ? (brownout * 2.2) : 0.0;
  for (int r = 0; r < height; r++)
  {
    const double dr = (double)r - y_wave;
    const double adr = (dr < 0.0) ? -dr : dr;
    const double dist = adr * inv_band;
    const double loc_raw = (1.0 - dist) * env;
    const double loc = (loc_raw > 0.0) ? loc_raw : 0.0;
    const double phase = dr * 1.35 + u * 24.0;
    const double dg_sh = loc * 3.2 * rr_fast_sin(phase);
    /* Creeping 50/60 Hz AC hum wobble under HV brownout. */
    const double hum_w = rr_fast_sin((double)r * 0.42 - hum_phase);
    const double hum_sh = (brownout > 0.18) ? (brownout * 1.15 * hum_w) : 0.0;
    /* Crisp H-sync lock-in exponential slide on page/mode cut. */
    const double ny = (double)r * inv_h;
    const double hs_sh = (hsync_u > 0.02) ? (hsync_u * hsync_u * 4.5 * rr_fast_sin(ny * 9.0 + hsync_u * 14.0)) : 0.0;
    const double tot = dg_sh + hum_sh + hs_sh;
    const int    ish = (int)((tot >= 0.0) ? (tot + 0.5) : (tot - 0.5));
    shift_row[r] = (int32_t)((ish < -6) ? -6 : ((ish > 6) ? 6 : ish));
    /* Outer edge pinch strengthens near screen top/bottom corners under HV sag. */
    const double yc = ny * 2.0 - 1.0;
    const double pinch_f = pinch_base * (0.45 + 0.55 * yc * yc) + ((hum_w > 0.65 && brownout > 0.25) ? 0.65 : 0.0);
    const int    ip = (int)(pinch_f + 0.2);
    pinch_cols[r] = (uint8_t)((ip < 0) ? 0 : ((ip > 3) ? 3 : ip));
    const double ch_f = loc * 255.0 + ((brownout > 0.30 && hum_w > 0.55) ? (brownout * 120.0) : 0.0);
    const int    ic = (int)(ch_f + 0.5);
    chroma_row[r] = (uint8_t)((ic < 0) ? 0 : ((ic > 255) ? 255 : ic));
  }
}

/** Vectorised world-to-radar projection + P7 long-persistence phosphor Braille trail stamper. */
void rs_radar_p7_trail(const double *restrict pts_x, const double *restrict pts_z,
                       const double *restrict ages, int n_pts, double ax, double az,
                       double fx, double fz, double rx, double rz, double range_m,
                       double cx, double cy, double lim_x, double lim_y, double max_age,
                       int w_cells, int h_cells, uint8_t *restrict bits, uint8_t *restrict decay_lvl)
{
  static const uint8_t BBIT[2][4] = {{0x01u, 0x02u, 0x04u, 0x40u}, {0x08u, 0x10u, 0x20u, 0x80u}};
  if (n_pts <= 0 || w_cells <= 0 || h_cells <= 0 || range_m <= 1e-6 || max_age <= 1e-6)
  {
    return;
  }
  const int w_px = w_cells * 2;
  const int h_px = h_cells * 4;
  const int cap = (n_pts > 128) ? 128 : n_pts;
  int32_t   px_buf[128];
  int32_t   py_buf[128];
  uint8_t   lv_buf[128];
  const double inv_r = 1.0 / range_m;
  const double inv_age = 1.0 / max_age;
  const double r_cut = range_m * 0.90;
  /* Stage 1: pure branchless SIMD world -> radar dot projection & decay bucketing. */
  for (int i = 0; i < cap; i++)
  {
    const double dx = pts_x[i] - ax;
    const double dz = pts_z[i] - az;
    const double fwd = dx * fx + dz * fz;
    const double side = dx * rx + dz * rz;
    const double d2 = side * side + fwd * fwd;
    const double d = sqrt(d2);
    const double d_safe = (d > 1e-6) ? d : 1e-6;
    const double frac = (d * inv_r < 1.0) ? (d * inv_r) : 1.0;
    const double sc = frac / d_safe;
    const double sx = cx + side * sc * lim_x;
    const double sy = cy - fwd * sc * lim_y;
    const double u_age = rr_clamp01(1.0 - ages[i] * inv_age);
    const double dec = u_age * u_age;
    const int    lvl = (int)(dec * 3.99) + 1;
    const int    ok = (d <= r_cut) & (ages[i] >= 0.0) & (ages[i] < max_age);
    px_buf[i] = (int32_t)floor(sx + 0.5);
    py_buf[i] = (int32_t)floor(sy + 0.5);
    lv_buf[i] = ok ? (uint8_t)((lvl < 1) ? 1 : ((lvl > 4) ? 4 : lvl)) : 0u;
  }
  /* Stage 2: stamp valid P7 trail dots into radar Braille bitmasks without lowering fresher cells. */
  for (int i = 0; i < cap; i++)
  {
    const uint8_t lv = lv_buf[i];
    const int     ix = px_buf[i];
    const int     iy = py_buf[i];
    if (lv > 0u && ix >= 0 && ix < w_px && iy >= 0 && iy < h_px)
    {
      const int    rr = iy >> 2;
      const int    cc = ix >> 1;
      const size_t idx = (size_t)rr * (size_t)w_cells + (size_t)cc;
      bits[idx] |= BBIT[ix & 1][iy & 3];
      if (lv > decay_lvl[idx])
      {
        decay_lvl[idx] = lv;
      }
    }
  }
}

/** Gimbal RF-multipath / VHS horizontal tracking tear + sparse snow injection in C11. */
void rs_gimbal_rf_glitch(uint8_t *restrict dots, double *restrict ink, const double *restrict ground,
                         int h_cells, int w_cells, uint64_t seed, double intensity)
{
  if (intensity <= 0.04 || h_cells < 4 || w_cells < 8)
  {
    return;
  }
  const int h_px = h_cells * 4;
  const int w_px = w_cells * 2;
  uint64_t  rng = seed ^ 0x51A7F3C92D8B4E11ULL;
  const int n_bands = (intensity > 0.55) ? 2 : 1;
  uint8_t   tmp_row[256];
  const int rw = (w_px <= 256) ? w_px : 256;

  for (int b = 0; b < n_bands; b++)
  {
    const int y0 = 2 + (int)(rr_next_u64(&rng) % (uint64_t)(h_px - 4));
    const int bh = (intensity > 0.65) ? 3 : 2;
    const int dir = (rr_next_u64(&rng) & 1u) ? 1 : -1;
    const int mag = 1 + (int)(intensity * 2.4);
    const int sh = dir * mag;
    for (int dy = 0; dy < bh && y0 + dy < h_px; dy++)
    {
      uint8_t *row = dots + (size_t)(y0 + dy) * (size_t)w_px;
      memcpy(tmp_row, row, (size_t)rw);
      for (int x = 0; x < rw; x++)
      {
        const int src = x - sh;
        row[x] = (src >= 0 && src < rw) ? tmp_row[src] : 0u;
      }
      /* Sparse horizontal RF sync snow ticks along the torn tracking bar. */
      const int n_sp = 2 + (int)(intensity * (double)rw * 0.22);
      for (int s = 0; s < n_sp; s++)
      {
        const int sx = (int)(rr_next_u64(&rng) % (uint64_t)rw);
        row[sx] = 1u;
      }
      const int rr = (y0 + dy) >> 2;
      for (int cc = 0; cc < w_cells; cc++)
      {
        const size_t ci = ((size_t)rr * (size_t)w_cells + (size_t)cc) * 3u;
        const double k = 0.25 + 0.35 * intensity;
        const double tr = (dir > 0) ? 168.0 : 235.0;
        const double tg = (dir > 0) ? 232.0 : 178.0;
        const double tb = (dir > 0) ? 236.0 : 96.0;
        ink[ci] = ground[ci] + (tr - ground[ci]) * k;
        ink[ci + 1u] = ground[ci + 1u] + (tg - ground[ci + 1u]) * k;
        ink[ci + 2u] = ground[ci + 2u] + (tb - ground[ci + 2u]) * k;
      }
    }
  }
}

static inline void rr_plot_dot(int ix, int iy, int w_px, int h_px, int w_cells, uint8_t k,
                               uint8_t *restrict bits, uint8_t *restrict kind)
{
  static const uint8_t BBIT[2][4] = {{0x01u, 0x02u, 0x04u, 0x40u}, {0x08u, 0x10u, 0x20u, 0x80u}};
  if (ix >= 0 && ix < w_px && iy >= 0 && iy < h_px)
  {
    const size_t idx = (size_t)(iy >> 2) * (size_t)w_cells + (size_t)(ix >> 1);
    bits[idx] |= BBIT[ix & 1][iy & 3];
    if (k >= kind[idx])
    {
      kind[idx] = k;
    }
  }
}

/** Analog Weston/Simpson mechanical VU needle meter rasterised into Braille cells.
 *  `kind`: 1=scale arc, 2=major tick, 3=redline zone, 4=needle normal, 5=needle redline/pin, 6=pivot.
 */
void rs_vu_needle(int w_cells, int h_cells, double frac, double redline,
                  uint8_t *restrict bits, uint8_t *restrict kind)
{
  if (w_cells < 4 || h_cells < 2)
  {
    return;
  }
  const int n_cells = w_cells * h_cells;
  for (int i = 0; i < n_cells; i++)
  {
    bits[i] = 0u;
    kind[i] = 0u;
  }
  const int    w_px = w_cells * 2;
  const int    h_px = h_cells * 4;
  const double cx = (double)(w_px - 1) * 0.5;
  const double cy = (double)(h_px - 1) + 0.6;
  const double rx = (double)w_px * 0.46;
  const double ry = (double)h_px * 0.88;
  const double a_lo = -1.26;
  const double a_hi = 1.26;
  const double f_cl = rr_clamp01(frac);
  const double red_cl = rr_clamp01(redline);
  /* 1. Outer semi-circular scale arc + danger redline zone. */
  const int steps = 40;
  for (int s = 0; s <= steps; s++)
  {
    const double u = (double)s / (double)steps;
    const double ang = a_lo + (a_hi - a_lo) * u;
    const double px = cx + rx * sin(ang);
    const double py = cy - ry * cos(ang);
    const uint8_t k = (u >= red_cl) ? 3u : 1u;
    rr_plot_dot((int)floor(px + 0.5), (int)floor(py + 0.5), w_px, h_px, w_cells, k, bits, kind);
  }
  /* 2. Five crisp radial scale ticks. */
  for (int t = 0; t <= 4; t++)
  {
    const double u = (double)t * 0.25;
    const double ang = a_lo + (a_hi - a_lo) * u;
    const double sa = sin(ang);
    const double ca = cos(ang);
    const uint8_t k = (u >= red_cl) ? 3u : 2u;
    for (int d = 0; d < 2; d++)
    {
      const double sc = 0.82 + 0.14 * (double)d;
      rr_plot_dot((int)floor(cx + rx * sc * sa + 0.5), (int)floor(cy - ry * sc * ca + 0.5),
                  w_px, h_px, w_cells, k, bits, kind);
    }
  }
  /* 3. Sweeping mechanical needle from pivot to tip. */
  const double n_ang = a_lo + (a_hi - a_lo) * f_cl;
  const double n_sa = sin(n_ang);
  const double n_ca = cos(n_ang);
  const uint8_t nk = (f_cl >= red_cl) ? 5u : 4u;
  const int n_seg = (h_px > w_px) ? h_px : w_px;
  for (int s = 1; s <= n_seg; s++)
  {
    const double u = (double)s / (double)n_seg * 0.92;
    const int    ix = (int)floor(cx + rx * u * n_sa + 0.5);
    const int    iy = (int)floor(cy - ry * u * n_ca + 0.5);
    rr_plot_dot(ix, iy, w_px, h_px, w_cells, nk, bits, kind);
  }
  /* 4. Pivot jewel at bottom center. */
  const int pcx = (int)floor(cx + 0.5);
  rr_plot_dot(pcx, h_px - 1, w_px, h_px, w_cells, 6u, bits, kind);
  rr_plot_dot(pcx - 1, h_px - 1, w_px, h_px, w_cells, 6u, bits, kind);
  rr_plot_dot(pcx + 1, h_px - 1, w_px, h_px, w_cells, 6u, bits, kind);
}

/** Evangelion / MAGI dual-phase Sync-Ratio Braille waveform rasteriser in C11.
 *  `kind`: 1=baseline, 2=left wave (cyan/green), 3=right wave (teal/emerald), 4=warn divergence, 5=crit divergence.
 */
void rs_sync_waves(int w_cells, int h_cells, const double *restrict left_w,
                   const double *restrict right_w, int n_hist, double warn_thr,
                   uint8_t *restrict bits, uint8_t *restrict kind)
{
  if (w_cells < 4 || h_cells < 2 || n_hist <= 0)
  {
    return;
  }
  const int n_cells = w_cells * h_cells;
  for (int i = 0; i < n_cells; i++)
  {
    bits[i] = 0u;
    kind[i] = 0u;
  }
  const int    w_px = w_cells * 2;
  const int    h_px = h_cells * 4;
  const double mid = (double)(h_px - 1) * 0.5;
  const double amp = (double)(h_px - 2) * 0.46;
  /* Dotted center zero axis. */
  const int mid_i = (int)floor(mid + 0.5);
  for (int x = 0; x < w_px; x += 2)
  {
    rr_plot_dot(x, mid_i, w_px, h_px, w_cells, 1u, bits, kind);
  }
  const int n_draw = (n_hist < w_px) ? n_hist : w_px;
  const int x_off = w_px - n_draw;
  for (int i = 0; i < n_draw; i++)
  {
    const double lv = left_w[i];
    const double rv = right_w[i];
    const double lc = (lv < -1.0) ? -1.0 : ((lv > 1.0) ? 1.0 : lv);
    const double rc = (rv < -1.0) ? -1.0 : ((rv > 1.0) ? 1.0 : rv);
    const int    x = x_off + i;
    const int    yl = (int)floor(mid - lc * amp + 0.5);
    const int    yr = (int)floor(mid - rc * amp + 0.5);
    const double diff = (lc >= rc) ? (lc - rc) : (rc - lc);
    const uint8_t dk = (diff >= warn_thr * 1.65) ? 5u : ((diff >= warn_thr) ? 4u : 0u);
    if (dk > 0u)
    {
      const int y_lo = (yl < yr) ? yl : yr;
      const int y_hi = (yl > yr) ? yl : yr;
      for (int y = y_lo; y <= y_hi; y++)
      {
        rr_plot_dot(x, y, w_px, h_px, w_cells, dk, bits, kind);
      }
    }
    rr_plot_dot(x, yl, w_px, h_px, w_cells, (dk > 0u) ? dk : 2u, bits, kind);
    rr_plot_dot(x, yr, w_px, h_px, w_cells, (dk > 0u) ? dk : 3u, bits, kind);
  }
}

static inline void rr_plot_seg(double x0, double y0, double x1, double y1, int steps,
                               int w_px, int h_px, int w_cells, uint8_t k,
                               uint8_t *restrict bits, uint8_t *restrict kind)
{
  const double inv = 1.0 / (double)((steps > 0) ? steps : 1);
  for (int s = 1; s <= steps; s++)
  {
    const double u = (double)s * inv;
    const int    ix = (int)floor(x0 + (x1 - x0) * u + 0.5);
    const int    iy = (int)floor(y0 + (y1 - y0) * u + 0.5);
    rr_plot_dot(ix, iy, w_px, h_px, w_cells, k, bits, kind);
  }
}

/** Tektronix P31 spherical quaternion FDAI / S3 vector CRT rasteriser in C11.
 *  `kind`: 1=outer rim, 2=equator/meridian, 3=P31 wake, 4=Y-axis(cyan), 5=X-axis(amber),
 *          6=Z-axis(green), 7=axis-angle vector, 8=hot beam tip.
 */
void rs_quat_sphere(int w_cells, int h_cells, double qi, double qj, double qk, double qw,
                    const double *restrict wake_x, const double *restrict wake_y, int n_wake,
                    uint8_t *restrict bits, uint8_t *restrict kind)
{
  if (w_cells < 4 || h_cells < 2)
  {
    return;
  }
  const int n_cells = w_cells * h_cells;
  for (int i = 0; i < n_cells; i++)
  {
    bits[i] = 0u;
    kind[i] = 0u;
  }
  const int    w_px = w_cells * 2;
  const int    h_px = h_cells * 4;
  const double cx = (double)(w_px - 1) * 0.5;
  const double cy = (double)(h_px - 1) * 0.5;
  const double rx = cx - 1.5;
  const double ry = cy - 1.2;
  const double tau = 6.28318530717958647692;
  /* 1. Outer P31 sphere graticule rim, tilted equator ellipse, and vertical meridian. */
  for (int s = 0; s < 36; s++)
  {
    const double a = (double)s * (tau / 36.0);
    const double ca = cos(a);
    const double sa = sin(a);
    rr_plot_dot((int)floor(cx + rx * ca + 0.5), (int)floor(cy + ry * sa + 0.5),
                w_px, h_px, w_cells, 1u, bits, kind);
    if ((s & 1) == 0)
    {
      rr_plot_dot((int)floor(cx + rx * ca + 0.5), (int)floor(cy + ry * 0.30 * sa + 0.5),
                  w_px, h_px, w_cells, 2u, bits, kind);
      rr_plot_dot((int)floor(cx + rx * 0.30 * ca + 0.5), (int)floor(cy + ry * sa + 0.5),
                  w_px, h_px, w_cells, 2u, bits, kind);
    }
  }
  /* 2. P31 phosphor wake trail behind the quaternion axis-angle tip. */
  const int nw = (n_wake > 16) ? 16 : n_wake;
  for (int i = 0; i < nw; i++)
  {
    const int ix = (int)floor(cx + rx * wake_x[i] + 0.5);
    const int iy = (int)floor(cy - ry * wake_y[i] + 0.5);
    rr_plot_dot(ix, iy, w_px, h_px, w_cells, 3u, bits, kind);
  }
  /* 3. Orthogonal rotated 3D body axes (X, Y, Z) projected with subtle 16-deg elevation tilt. */
  const double norm = sqrt(qi * qi + qj * qj + qk * qk + qw * qw);
  const double inv_n = (norm > 1e-9) ? (1.0 / norm) : 1.0;
  const double x = qi * inv_n;
  const double y = qj * inv_n;
  const double z = qk * inv_n;
  const double w = qw * inv_n;
  const double r00 = 1.0 - 2.0 * (y * y + z * z);
  const double r10 = 2.0 * (x * y + z * w);
  const double r20 = 2.0 * (x * z - y * w);
  const double r01 = 2.0 * (x * y - z * w);
  const double r11 = 1.0 - 2.0 * (x * x + z * z);
  const double r21 = 2.0 * (y * z + x * w);
  const double r02 = 2.0 * (x * z + y * w);
  const double r12 = 2.0 * (y * z - x * w);
  const double r22 = 1.0 - 2.0 * (x * x + y * y);
  const double ax_v[3][3] = {{r00, r10, r20}, {r01, r11, r21}, {r02, r12, r22}};
  const uint8_t ax_k[3] = {5u, 4u, 6u};
  for (int a = 0; a < 3; a++)
  {
    const double px = ax_v[a][0] * 0.72;
    const double py = (ax_v[a][2] * 0.94 - ax_v[a][1] * 0.30) * 0.72;
    rr_plot_seg(cx, cy, cx + rx * px, cy - ry * py, 6, w_px, h_px, w_cells, ax_k[a], bits, kind);
  }
  /* 4. Live canonical quaternion imaginary vector sin(theta/2) * u_hat + hot tip. */
  const double sgn = (w >= 0.0) ? 1.0 : -1.0;
  const double vx = sgn * x;
  const double vy = sgn * y;
  const double vz = sgn * z;
  const double vmag = sqrt(vx * vx + vy * vy + vz * vz);
  if (vmag >= 0.02)
  {
    const double sx = vx * 0.96;
    const double sy = (vz * 0.94 - vy * 0.30) * 0.96;
    const double tx = cx + rx * sx;
    const double ty = cy - ry * sy;
    rr_plot_seg(cx, cy, tx, ty, 8, w_px, h_px, w_cells, 7u, bits, kind);
    rr_plot_dot((int)floor(tx + 0.5), (int)floor(ty + 0.5), w_px, h_px, w_cells, 8u, bits, kind);
  }
  else
  {
    rr_plot_dot((int)floor(cx + 0.5), (int)floor(cy + 0.5), w_px, h_px, w_cells, 8u, bits, kind);
  }
}

/** Tektronix P31 4-channel bipolar quaternion oscilloscope (qi, qj, qk, qw) in C11.
 *  `kind`: 1=axis/rails, 2=qw(bright green-white), 3=qk(amber), 4=qj(cyan), 5=qi(P31 green), 6=tip.
 */
void rs_quat_waves(int w_cells, int h_cells, const double *restrict qi_h,
                   const double *restrict qj_h, const double *restrict qk_h,
                   const double *restrict qw_h, int n_hist,
                   uint8_t *restrict bits, uint8_t *restrict kind)
{
  if (w_cells < 4 || h_cells < 2 || n_hist <= 0)
  {
    return;
  }
  const int n_cells = w_cells * h_cells;
  for (int i = 0; i < n_cells; i++)
  {
    bits[i] = 0u;
    kind[i] = 0u;
  }
  const int    w_px = w_cells * 2;
  const int    h_px = h_cells * 4;
  const double mid = (double)(h_px - 1) * 0.5;
  const int    mid_i = (int)floor(mid + 0.5);
  for (int x = 0; x < w_px; x += 3)
  {
    rr_plot_dot(x, mid_i, w_px, h_px, w_cells, 1u, bits, kind);
  }
  for (int x = 0; x < w_px; x += 6)
  {
    rr_plot_dot(x, 0, w_px, h_px, w_cells, 1u, bits, kind);
    rr_plot_dot(x, h_px - 1, w_px, h_px, w_cells, 1u, bits, kind);
  }
  const int     n_draw = (n_hist < w_px) ? n_hist : w_px;
  const int     x_off = w_px - n_draw;
  const double *ch[4] = {qw_h, qk_h, qj_h, qi_h};
  const uint8_t ck[4] = {2u, 3u, 4u, 5u};
  for (int c = 0; c < 4; c++)
  {
    const double *src = ch[c];
    const uint8_t k = ck[c];
    int           prev_y = -1;
    for (int i = 0; i < n_draw; i++)
    {
      const double v = src[i];
      const double vc = (v < -1.0) ? -1.0 : ((v > 1.0) ? 1.0 : v);
      const int    iy = (int)floor(mid - vc * mid + 0.5);
      const int    cl_y = (iy < 0) ? 0 : ((iy >= h_px) ? (h_px - 1) : iy);
      const int    x = x_off + i;
      if (prev_y >= 0 && (cl_y - prev_y > 1 || prev_y - cl_y > 1))
      {
        const int step = (cl_y > prev_y) ? 1 : -1;
        for (int sy = prev_y + step; sy != cl_y; sy += step)
        {
          rr_plot_dot(x, sy, w_px, h_px, w_cells, k, bits, kind);
        }
      }
      rr_plot_dot(x, cl_y, w_px, h_px, w_cells, k, bits, kind);
      prev_y = cl_y;
    }
    if (prev_y >= 0 && c == 3)
    {
      rr_plot_dot(w_px - 1, prev_y, w_px, h_px, w_cells, 6u, bits, kind);
    }
  }
}
