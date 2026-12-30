/** raster_retro_scopes.c - Braille C11 rasterisers for VU, MAGI Sync, and P31 quaternion scopes. */
#include <math.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

/* The VU's dial (retro_meters.py _vu_at, vu_py): its pivot's depth under the box, dots; its radii, shares of the box's
 * width and height; its sweep either side of upright, rad; its scale's steps; where a tick's two dots and the needle's
 * tip stand, shares of the radius. */
#define RV_PIVOT_DOWN  0.6
#define RV_RADIUS_X    0.46
#define RV_RADIUS_Y    0.88
#define RV_SWEEP_RAD   1.26
#define RV_SCALE_STEPS 40
#define RV_TICK_FROM   0.82
#define RV_TICK_STEP   0.14
#define RV_NEEDLE_LONG 0.92
/* The sync waves (retro_sync.py SYNC_WARN, SYNC_SWING, SYNC_CRIT_OF): the difference warned of where none is asked, a
 * wave's swing, a share of the rows but one, and how many times the warned difference is a critical one. */
#define RV_SYNC_WARN    0.34
#define RV_SYNC_SWING   0.46
#define RV_SYNC_CRIT_OF 1.65
/* The quaternion's sphere (quat_panel.py RIM_Y, TILT_Z, TILT_Y, AXIS_LONG, TURN_LONG, TURN_LEAST): its rim's dots, its
 * room over and under, dots; how an axis is seen, the share of z it stands up by and of y it stands down by - a
 * circle's flattening too -; an axis's length and the rotation's, shares of the rim; the least turn an axis is drawn
 * for, its half angle's sine. */
#define RQ_RIM_DOTS   36
#define RQ_LAST       3             /* the last of the four channels a trace is plotted of */
#define RQ_RIM_Y      1.2
#define RQ_TILT_Z     0.94
#define RQ_TILT_Y     0.30
#define RQ_AXIS_LONG  0.72
#define RQ_TURN_LONG  0.96
#define RQ_TURN_LEAST 0.02

/** Whether a scope's cells and its history are ones the kernels draw: a picture within their rows, a sample at
    least. */
static inline bool rr_scope_sized(int w_cells, int h_cells, int n_hist)
{
  return (w_cells >= 4) && (h_cells >= 2) && (w_cells <= 4096) && (h_cells <= 4096) && (n_hist > 0);
}

/* The library's entries, as tools.cores.raster_retro calls them. */
void rs_vu_needle(int w_cells, int h_cells, double frac, double redline,
                  uint8_t *restrict bits, uint8_t *restrict kind);
void rs_sync_waves(int w_cells, int h_cells, const double *restrict left_w,
                   const double *restrict right_w, int n_hist, double warn_thr,
                   uint8_t *restrict bits, uint8_t *restrict kind);
void rs_quat_sphere(int w_cells, int h_cells, double qi, double qj, double qk, double qw,
                    const double *restrict wake_x, const double *restrict wake_y, int n_wake,
                    uint8_t *restrict bits, uint8_t *restrict kind);
void rs_quat_waves(int w_cells, int h_cells, const double *restrict qi_h,
                   const double *restrict qj_h, const double *restrict qk_h,
                   const double *restrict qw_h, int n_hist,
                   uint8_t *restrict bits, uint8_t *restrict kind);

static inline double rr_scope_clamp01(double v)
{
  double cl = 0.0;
  if ((isfinite(v) != 0) && (v > 0.0))
  {
    cl = (v < 1.0) ? v : 1.0;
  }
  return cl;
}

static inline double rr_scope_clamp_unit(double v)
{
  double cl = 0.0;
  if (isfinite(v) != 0)
  {
    cl = (v < -1.0) ? -1.0 : ((v > 1.0) ? 1.0 : v);
  }
  return cl;
}

static inline void rr_plot_dot(int ix, int iy, int w_px, int h_px, int w_cells, uint8_t k,
                               uint8_t *restrict bits, uint8_t *restrict kind)
{
  static const uint8_t BBIT[2][4] = {{0x01u, 0x02u, 0x04u, 0x40u}, {0x08u, 0x10u, 0x20u, 0x80u}};
  if ((ix >= 0) && (ix < w_px) && (iy >= 0) && (iy < h_px))
  {
    const uint32_t uy = (uint32_t)iy >> 2u;
    const uint32_t ux = (uint32_t)ix >> 1u;
    const size_t   rr = (size_t)uy;
    const size_t   cc = (size_t)ux;
    const size_t idx = (rr * (size_t)w_cells) + cc;
    bits[idx] |= BBIT[(uint32_t)ix & 1u][(uint32_t)iy & 3u];
    kind[idx] = (k >= kind[idx]) ? k : kind[idx];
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
    const int    ix = (int)floor((x0 + ((x1 - x0) * u)) + 0.5);
    const int    iy = (int)floor((y0 + ((y1 - y0) * u)) + 0.5);
    rr_plot_dot(ix, iy, w_px, h_px, w_cells, k, bits, kind);
  }
}

static void rv_arc_ticks(int w_px, int h_px, int w_cells, double cx, double cy, double rx, double ry,
                         double red_cl, uint8_t *restrict bits, uint8_t *restrict kind)
{
  const double a_lo = -RV_SWEEP_RAD;
  const double a_hi = RV_SWEEP_RAD;
  for (int s = 0; s <= RV_SCALE_STEPS; s++)
  {
    const double  u = (double)s / (double)RV_SCALE_STEPS;
    const double  ang = a_lo + ((a_hi - a_lo) * u);
    const uint8_t k = (u >= red_cl) ? 3u : 1u;
    rr_plot_dot((int)floor((cx + (rx * sin(ang))) + 0.5), (int)floor((cy - (ry * cos(ang))) + 0.5),
                w_px, h_px, w_cells, k, bits, kind);
  }
  for (int t = 0; t <= 4; t++)
  {
    const double  u = (double)t * 0.25;
    const double  ang = a_lo + ((a_hi - a_lo) * u);
    const double  sa = sin(ang);
    const double  ca = cos(ang);
    const uint8_t k = (u >= red_cl) ? 3u : 2u;
    for (int d = 0; d < 2; d++)
    {
      const double sc = RV_TICK_FROM + (RV_TICK_STEP * (double)d);
      rr_plot_dot((int)floor((cx + ((rx * sc) * sa)) + 0.5), (int)floor((cy - ((ry * sc) * ca)) + 0.5),
                  w_px, h_px, w_cells, k, bits, kind);
    }
  }
}

/** Analog Weston/Simpson mechanical VU needle meter rasterised into Braille cells. */
void rs_vu_needle(int w_cells, int h_cells, double frac, double redline,
                  uint8_t *restrict bits, uint8_t *restrict kind)
{
  if ((w_cells >= 4) && (h_cells >= 2) && (w_cells <= 4096) && (h_cells <= 4096))
  {
    const int n_cells = w_cells * h_cells;
    for (int i = 0; i < n_cells; i++)
    {
      bits[i] = 0u;
      kind[i] = 0u;
    }
    const int     w_px = w_cells * 2;
    const int     h_px = h_cells * 4;
    const double  cx = ((double)w_px - 1.0) * 0.5;
    const double  cy = ((double)h_px - 1.0) + RV_PIVOT_DOWN;
    const double  rx = (double)w_px * RV_RADIUS_X;
    const double  ry = (double)h_px * RV_RADIUS_Y;
    const double  f_cl = rr_scope_clamp01(frac);
    const double  red_cl = rr_scope_clamp01(redline);
    rv_arc_ticks(w_px, h_px, w_cells, cx, cy, rx, ry, red_cl, bits, kind);
    const double  n_ang = -RV_SWEEP_RAD + ((2.0 * RV_SWEEP_RAD) * f_cl);
    const double  n_sa = sin(n_ang);
    const double  n_ca = cos(n_ang);
    const uint8_t nk = (f_cl >= red_cl) ? 5u : 4u;
    const int     n_seg = (h_px > w_px) ? h_px : w_px;
    for (int s = 1; s <= n_seg; s++)
    {
      const double u = ((double)s / (double)n_seg) * RV_NEEDLE_LONG;
      rr_plot_dot((int)floor((cx + ((rx * u) * n_sa)) + 0.5),
                  (int)floor((cy - ((ry * u) * n_ca)) + 0.5), w_px, h_px, w_cells, nk, bits, kind);
    }
    const int pcx = (int)floor(cx + 0.5);
    rr_plot_dot(pcx, h_px - 1, w_px, h_px, w_cells, 6u, bits, kind);
    rr_plot_dot(pcx - 1, h_px - 1, w_px, h_px, w_cells, 6u, bits, kind);
    rr_plot_dot(pcx + 1, h_px - 1, w_px, h_px, w_cells, 6u, bits, kind);
  }
}

/** Evangelion / MAGI dual-phase Sync-Ratio Braille waveform rasteriser in C11. */
void rs_sync_waves(int w_cells, int h_cells, const double *restrict left_w,
                   const double *restrict right_w, int n_hist, double warn_thr,
                   uint8_t *restrict bits, uint8_t *restrict kind)
{
  if (rr_scope_sized(w_cells, h_cells, n_hist))
  {
    const double thr = ((isfinite(warn_thr) != 0) && (warn_thr > 0.0)) ? warn_thr : RV_SYNC_WARN;
    const int    n_cells = w_cells * h_cells;
    for (int i = 0; i < n_cells; i++)
    {
      bits[i] = 0u;
      kind[i] = 0u;
    }
    const int    w_px = w_cells * 2;
    const int    h_px = h_cells * 4;
    const double mid = ((double)h_px - 1.0) * 0.5;
    const double amp = ((double)h_px - 2.0) * RV_SYNC_SWING;
    const int    mid_i = (int)floor(mid + 0.5);
    for (int x = 0; x < w_px; x += 2)
    {
      rr_plot_dot(x, mid_i, w_px, h_px, w_cells, 1u, bits, kind);
    }
    const int n_draw = (n_hist < w_px) ? n_hist : w_px;
    const int x_off = w_px - n_draw;
    for (int i = 0; i < n_draw; i++)
    {
      const double  lc = rr_scope_clamp_unit(left_w[i]);
      const double  rc = rr_scope_clamp_unit(right_w[i]);
      const int     x = x_off + i;
      const int     yl = (int)floor((mid - (lc * amp)) + 0.5);
      const int     yr = (int)floor((mid - (rc * amp)) + 0.5);
      const double  diff = (lc >= rc) ? (lc - rc) : (rc - lc);
      const uint8_t dk = (diff >= (thr * RV_SYNC_CRIT_OF)) ? 5u : ((diff >= thr) ? 4u : 0u);
      const int     y_lo = (yl < yr) ? yl : yr;
      const int     y_hi = (yl > yr) ? yl : yr;
      /* the two apart: all between them plotted */
      for (int y = y_lo; (dk > 0u) && (y <= y_hi); y++)
      {
        rr_plot_dot(x, y, w_px, h_px, w_cells, dk, bits, kind);
      }
      rr_plot_dot(x, yl, w_px, h_px, w_cells, (dk > 0u) ? dk : 2u, bits, kind);
      rr_plot_dot(x, yr, w_px, h_px, w_cells, (dk > 0u) ? dk : 3u, bits, kind);
    }
  }
}

static void rq_sphere_grid(int w_px, int h_px, int w_cells, double cx, double cy, double rx, double ry,
                           const double *restrict wake_x, const double *restrict wake_y, int n_wake,
                           uint8_t *restrict bits, uint8_t *restrict kind)
{
  const double tau = 6.28318530717958647692;
  for (int s = 0; s < RQ_RIM_DOTS; s++)
  {
    const double a = (double)s * (tau / (double)RQ_RIM_DOTS);
    const double ca = cos(a);
    const double sa = sin(a);
    rr_plot_dot((int)floor((cx + (rx * ca)) + 0.5), (int)floor((cy + (ry * sa)) + 0.5),
                w_px, h_px, w_cells, 1u, bits, kind);
    if (((uint32_t)s & 1u) == 0u)
    {
      rr_plot_dot((int)floor((cx + (rx * ca)) + 0.5), (int)floor((cy + ((ry * RQ_TILT_Y) * sa)) + 0.5),
                  w_px, h_px, w_cells, 2u, bits, kind);
      rr_plot_dot((int)floor((cx + ((rx * RQ_TILT_Y) * ca)) + 0.5), (int)floor((cy + (ry * sa)) + 0.5),
                  w_px, h_px, w_cells, 2u, bits, kind);
    }
  }
  const int nw = (n_wake > 16) ? 16 : n_wake;
  for (int i = 0; i < nw; i++)
  {
    if ((isfinite(wake_x[i] + wake_y[i]) != 0) && (fabs(wake_x[i]) <= 4.0) && (fabs(wake_y[i]) <= 4.0))
    {
      rr_plot_dot((int)floor((cx + (rx * wake_x[i])) + 0.5), (int)floor((cy - (ry * wake_y[i])) + 0.5),
                  w_px, h_px, w_cells, 3u, bits, kind);
    }
  }
}

/* The turn's own axis plotted from the middle, a dot at its end; the middle's dot alone where it is hardly a turn. */
static void rq_turn_plotted(double w, double x, double y, double z, double cx, double rx, double cy, double ry,
                            int w_px, int h_px, int w_cells, uint8_t *restrict bits, uint8_t *restrict kind)
{
  const double sgn = (w >= 0.0) ? 1.0 : -1.0;
  const double vx = sgn * x;
  const double vy = sgn * y;
  const double vz = sgn * z;
  if (sqrt(((vx * vx) + (vy * vy)) + (vz * vz)) >= RQ_TURN_LEAST)
  {
    const double tx = cx + (rx * (vx * RQ_TURN_LONG));
    const double ty = cy - (ry * (((vz * RQ_TILT_Z) - (vy * RQ_TILT_Y)) * RQ_TURN_LONG));
    rr_plot_seg(cx, cy, tx, ty, 8, w_px, h_px, w_cells, 7u, bits, kind);
    rr_plot_dot((int)floor(tx + 0.5), (int)floor(ty + 0.5), w_px, h_px, w_cells, 8u, bits, kind);
  }
  else
  {
    rr_plot_dot((int)floor(cx + 0.5), (int)floor(cy + 0.5), w_px, h_px, w_cells, 8u, bits, kind);
  }
}

/** Tektronix P31 spherical quaternion FDAI / S3 vector CRT rasteriser in C11. */
void rs_quat_sphere(int w_cells, int h_cells, double qi, double qj, double qk, double qw,
                    const double *restrict wake_x, const double *restrict wake_y, int n_wake,
                    uint8_t *restrict bits, uint8_t *restrict kind)
{
  if ((w_cells >= 4) && (h_cells >= 2) && (w_cells <= 4096) && (h_cells <= 4096))
  {
    const int n_cells = w_cells * h_cells;
    for (int i = 0; i < n_cells; i++)
    {
      bits[i] = 0u;
      kind[i] = 0u;
    }
    const int    w_px = w_cells * 2;
    const int    h_px = h_cells * 4;
    const double cx = ((double)w_px - 1.0) * 0.5;
    const double cy = ((double)h_px - 1.0) * 0.5;
    const double rx = cx - 1.5;
    const double ry = cy - RQ_RIM_Y;
    rq_sphere_grid(w_px, h_px, w_cells, cx, cy, rx, ry, wake_x, wake_y, n_wake, bits, kind);
    const double norm = (isfinite(((qi + qj) + qk) + qw) != 0)
                          ? sqrt((((qi * qi) + (qj * qj)) + (qk * qk)) + (qw * qw))
                          : 0.0;
    const double inv_n = ((isfinite(norm) != 0) && (norm > 1e-9)) ? (1.0 / norm) : 0.0;
    const double x = (inv_n > 0.0) ? (qi * inv_n) : 0.0;
    const double y = (inv_n > 0.0) ? (qj * inv_n) : 0.0;
    const double z = (inv_n > 0.0) ? (qk * inv_n) : 0.0;
    const double w = (inv_n > 0.0) ? (qw * inv_n) : 1.0;
    const double ax_v[3][3] = {
      {1.0 - (2.0 * ((y * y) + (z * z))), 2.0 * ((x * y) + (z * w)), 2.0 * ((x * z) - (y * w))},
      {2.0 * ((x * y) - (z * w)), 1.0 - (2.0 * ((x * x) + (z * z))), 2.0 * ((y * z) + (x * w))},
      {2.0 * ((x * z) + (y * w)), 2.0 * ((y * z) - (x * w)), 1.0 - (2.0 * ((x * x) + (y * y)))},
    };
    const uint8_t ax_k[3] = {5u, 4u, 6u};
    for (int a = 0; a < 3; a++)
    {
      const double px = ax_v[a][0] * RQ_AXIS_LONG;
      const double py = ((ax_v[a][2] * RQ_TILT_Z) - (ax_v[a][1] * RQ_TILT_Y)) * RQ_AXIS_LONG;
      rr_plot_seg(cx, cy, cx + (rx * px), cy - (ry * py), 6, w_px, h_px, w_cells, ax_k[a], bits, kind);
    }
    rq_turn_plotted(w, x, y, z, cx, rx, cy, ry, w_px, h_px, w_cells, bits, kind);
  }
}

/* The dots of column `x` between a trace's last row `prev_y`, under 0 for none, and the row `y` it goes on at. */
static inline void rr_plot_rise(int x, int prev_y, int y, int w_px, int h_px, int w_cells, uint8_t k,
                                uint8_t *restrict bits, uint8_t *restrict kind)
{
  if ((prev_y >= 0) && (((y - prev_y) > 1) || ((prev_y - y) > 1)))
  {
    const int step = (y > prev_y) ? 1 : -1;
    for (int sy = prev_y + step; sy != y; sy += step)
    {
      rr_plot_dot(x, sy, w_px, h_px, w_cells, k, bits, kind);
    }
  }
}

/* Channel `c`'s trace plotted, the last's end marked. */
static void rq_wave_plotted(const double *ch[4], int c, const uint8_t ck[4], int n_draw, double mid, int h_px,
                            int x_off, int w_px, int w_cells, uint8_t *restrict bits, uint8_t *restrict kind)
{
  const double *src = ch[c];
  const uint8_t k = ck[c];
  int           prev_y = -1;
  for (int i = 0; i < n_draw; i++)
  {
    const double vc = rr_scope_clamp_unit(src[i]);
    const int    iy = (int)floor((mid - (vc * mid)) + 0.5);
    const int    cl_y = (iy < 0) ? 0 : ((iy >= h_px) ? (h_px - 1) : iy);
    const int    x = x_off + i;
    rr_plot_rise(x, prev_y, cl_y, w_px, h_px, w_cells, k, bits, kind);
    rr_plot_dot(x, cl_y, w_px, h_px, w_cells, k, bits, kind);
    prev_y = cl_y;
  }
  if ((prev_y >= 0) && (c == RQ_LAST))
  {
    rr_plot_dot(w_px - 1, prev_y, w_px, h_px, w_cells, 6u, bits, kind);
  }
}

/** Tektronix P31 4-channel bipolar quaternion oscilloscope (qi, qj, qk, qw) in C11. */
void rs_quat_waves(int w_cells, int h_cells, const double *restrict qi_h,
                   const double *restrict qj_h, const double *restrict qk_h,
                   const double *restrict qw_h, int n_hist,
                   uint8_t *restrict bits, uint8_t *restrict kind)
{
  if (rr_scope_sized(w_cells, h_cells, n_hist))
  {
    const int n_cells = w_cells * h_cells;
    for (int i = 0; i < n_cells; i++)
    {
      bits[i] = 0u;
      kind[i] = 0u;
    }
    const int    w_px = w_cells * 2;
    const int    h_px = h_cells * 4;
    const double mid = ((double)h_px - 1.0) * 0.5;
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
      rq_wave_plotted(ch, c, ck, n_draw, mid, h_px, x_off, w_px, w_cells, bits, kind);
    }
  }
}
