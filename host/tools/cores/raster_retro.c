/** raster_retro.c - SIMD C11 kernels for FLIR grading, CRT degauss, P7 radar trail, and RF tear. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* The thermal camera's grade (craft_view.py FLIR_SPAN_C, WARM_RB..., HEAT...): the heat over the room's at which it is
 * at its hottest, C; a colour's warmth by its red over its blue and over its green; a pixel's heat: every one's, its
 * light's share and what that gains at the hottest, its warmth's and what that gains. */
#define RR_FLIR_SPAN_C    65.0f
#define RR_WARM_RB        0.95f
#define RR_WARM_RG        0.35f
#define RR_HEAT           0.14f
#define RR_HEAT_LIGHT     0.36f
#define RR_HEAT_LIGHT_HOT 0.16f
#define RR_HEAT_WARM      0.65f
#define RR_HEAT_WARM_HOT  0.55f
/* The palette's four stretches of that heat (FLIR_AT1..., FLIR_LONG...): where the second to the fourth start and how
 * long each is, the first as the second. */
#define RR_FLIR_AT1   0.28f
#define RR_FLIR_AT2   0.56f
#define RR_FLIR_AT3   0.82f
#define RR_FLIR_LONG  0.28f
#define RR_FLIR_LONG2 0.26f
#define RR_FLIR_LONG3 0.18f
/* A channel's byte at the coldest and what each stretch takes it up or down by (RED_COLD..., GREEN..., BLUE...). */
#define RR_RED_COLD   12.0f
#define RR_RED0       48.0f
#define RR_RED1       136.0f
#define RR_RED2       54.0f
#define RR_RED3       5.0f
#define RR_GREEN_COLD 14.0f
#define RR_GREEN0     10.0f
#define RR_GREEN1     18.0f
#define RR_GREEN2     128.0f
#define RR_GREEN3     80.0f
#define RR_BLUE_COLD  52.0f
#define RR_BLUE0      78.0f
#define RR_BLUE1      38.0f
#define RR_BLUE2      68.0f
#define RR_BLUE3      206.0f

/* The degauss wave (crt_coil.py WAVE...): its band's share of the height and least rows, the cells it shears by, its
 * turn a row and through the sweep, rad. */
#define RR_WAVE_BAND    0.28
#define RR_WAVE_ROWS    2.5
#define RR_WAVE_CELLS   3.2
#define RR_WAVE_ROW_RAD 1.35
#define RR_WAVE_RAD     24.0
/* The mains' hum (HUM...): its turn a row, rad, the cells it shears by at full brownout, the brownout it starts at. */
#define RR_HUM_ROW_RAD   0.42
#define RR_HUM_CELLS     1.15
#define RR_HUM_SHEAR_MIN 0.68
/* The sync's slide (SYNC...): the cells it shears by, its turn down the screen and as it settles, rad, and the least of
 * it that shows. */
#define RR_SYNC_CELLS    4.5
#define RR_SYNC_DOWN_RAD 9.0
#define RR_SYNC_RAD      14.0
#define RR_SYNC_QUIET    0.02
/* The sag's pinch, cells (BROWN_PINCH, PINCH..., CREST...): the brownout it starts at, its gain by that, its share
 * mid-screen and what the edges add, what the hum's crest adds past its own level and brownout, and the lift before it
 * is cut to whole cells. */
#define RR_BROWN_PINCH 0.08
#define RR_PINCH_CELLS 2.2
#define RR_PINCH_MID   0.45
#define RR_PINCH_EDGE  0.55
#define RR_PINCH_UP    0.2
#define RR_CREST_CELLS 0.65
#define RR_CREST_HUM   0.65
#define RR_CREST_BROWN 0.25
/* The hum's chroma at full brownout, of a byte, and the brownout and the hum it needs (HUM_CHROMA, CHROMA...). */
#define RR_HUM_CHROMA   120.0
#define RR_CHROMA_BROWN 0.30
#define RR_CHROMA_HUM   0.55

/* How far out on the radar a crumb still shows, a share of the range, and what its age is spread over, just short of
 * the ramp's four levels (avionics.py SHOWN_OF_RANGE, CRUMB_LEVELS). */
#define RR_SHOWN_OF_RANGE 0.90
#define RR_CRUMB_LEVELS   3.99

/* The gimbal's glitch by its intensity: the least that breaks the picture (onboard.py RF_SHOWN), the one that tears it
 * in two bands, the one that makes a band three dots high; the dots a tear shifts by past one, the snow's share of a
 * row's dots past two; and a torn cell's share of the glitch's ink, the least and what intensity adds. */
#define RR_RF_SHOWN   0.04
#define RR_TORN_TWICE 0.55
#define RR_TORN_DEEP  0.65
#define RR_TORN_DOTS  2.4
#define RR_SNOW       0.22
#define RR_TORN_INK   0.25
#define RR_TORN_MORE  0.35
/* ... and that ink, a tear's to the right, icy, and to the left, amber: red, green and blue, bytes. */
#define RR_ICE_R   168.0
#define RR_ICE_G   232.0
#define RR_ICE_B   236.0
#define RR_AMBER_R 235.0
#define RR_AMBER_G 178.0
#define RR_AMBER_B 96.0

/** A trail's `cap` dots set in their cells' Braille bits, each cell keeping its brightest dot's decay level: a dot
    of level 0 or off the picture is none. */
static void rr_trail_put(int cap, const int32_t *px_buf, const int32_t *py_buf, const uint8_t *lv_buf, int w_cells,
                         int h_cells, uint8_t *bits, uint8_t *decay_lvl)
{
  static const uint8_t BBIT[2][4] = {{0x01u, 0x02u, 0x04u, 0x40u}, {0x08u, 0x10u, 0x20u, 0x80u}};
  const int            w_px = w_cells * 2;
  const int            h_px = h_cells * 4;
  for (int i = 0; i < cap; i++)
  {
    const uint8_t lv = lv_buf[i];
    const int     ix = px_buf[i];
    const int     iy = py_buf[i];
    if ((lv > 0u) && (ix >= 0) && (ix < w_px) && (iy >= 0) && (iy < h_px))
    {
      const uint32_t uy = (uint32_t)iy >> 2u;
      const uint32_t ux = (uint32_t)ix >> 1u;
      const size_t   rr = (size_t)uy;
      const size_t   cc = (size_t)ux;
      const size_t idx = (rr * (size_t)w_cells) + cc;
      bits[idx] |= BBIT[(uint32_t)ix & 1u][(uint32_t)iy & 3u];
      if (lv > decay_lvl[idx])
      {
        decay_lvl[idx] = lv;
      }
    }
  }
}

/* The library's entries, as tools.cores.raster_retro calls them. */
void rs_flir_grade(const double *restrict depth, uint8_t *restrict rgba, int n_px,
                   double peak_c, double ambient_c);
void rs_crt_degauss_grid(int height, int width, double u, double env, double brownout,
                         double hum_phase, double hsync_u, int32_t *restrict shift_row,
                         uint8_t *restrict pinch_cols, uint8_t *restrict chroma_row);
void rs_radar_p7_trail(const double *restrict pts_x, const double *restrict pts_z,
                       const double *restrict ages, int n_pts, double ax, double az,
                       double fx, double fz, double rx, double rz, double range_m,
                       double cx, double cy, double lim_x, double lim_y, double max_age,
                       int w_cells, int h_cells, uint8_t *restrict bits, uint8_t *restrict decay_lvl);
void rs_gimbal_rf_glitch(uint8_t *restrict dots, double *restrict ink, const double *restrict ground,
                         int h_cells, int w_cells, uint64_t seed, double intensity);

/** The next 64 bits of the stream at `state`: known(SplitMix64). */
static inline uint64_t rr_next_u64(uint64_t *state)
{
  *state += 0x9E3779B97F4A7C15ULL;
  uint64_t z = *state;
  z = (z ^ (z >> 30u)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27u)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31u);
}

/** Fast branchless vectorisable sine approximation (max error ~0.0011, zero libm calls). */
static inline double rr_fast_sin(double x)
{
  const double inv_tau = 0.15915494309189533577;
  const double tau = 6.28318530717958647692;
  const double pi = 3.14159265358979323846;
  const double k = floor((x * inv_tau) + 0.5);
  const double y = x - (k * tau);
  const double ay = (y < 0.0) ? -y : y;
  const double raw = ((4.0 / pi) * y) - (((4.0 / (pi * pi)) * y) * ay);
  const double araw = (raw < 0.0) ? -raw : raw;
  return (0.225 * ((raw * araw) - raw)) + raw; /* known(the parabola's sine: its correction's weight) */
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

/** `v` held to `lo`..`hi` ahead of a cast, branchless: `lo` where it is no number. */
static inline double rr_clamp(double v, double lo, double hi)
{
  const double low = (v > lo) ? v : lo;
  return (low < hi) ? low : hi;
}

static inline void rr_flir_out(int base, int n, const double *restrict depth, const float *r_out,
                               const float *g_out, const float *b_out, uint8_t *restrict rgba)
{
  for (int j = 0; j < n; j++)
  {
    if (depth[base + j] > 0.0)
    {
      const size_t o = ((size_t)base + (size_t)j) * 4u;
      const float  fr = r_out[j] + 0.5f;
      const float  fg = g_out[j] + 0.5f;
      const float  fb = b_out[j] + 0.5f;
      rgba[o] = (uint8_t)fr;
      rgba[o + 1u] = (uint8_t)fg;
      rgba[o + 2u] = (uint8_t)fb;
    }
  }
}

/** Branchless unit-stride SoA SIMD FLIR ironbow grading directly on raster depth + RGBA buffer. */
void rs_flir_grade(const double *restrict depth, uint8_t *restrict rgba, int n_px,
                   double peak_c, double ambient_c)
{
  if (n_px > 0)
  {
    const double span_d = ((peak_c - ambient_c) > 1.0) ? (peak_c - ambient_c) : 1.0;
    const float  hot_boost = rr_clamp01f((float)span_d * (1.0f / RR_FLIR_SPAN_C));
    const float  warm_k = RR_HEAT_WARM + (RR_HEAT_WARM_HOT * hot_boost);
    const float  lum_k = RR_HEAT_LIGHT + (RR_HEAT_LIGHT_HOT * hot_boost);
    float        r_in[64];
    float        g_in[64];
    float        b_in[64];
    float        r_out[64];
    float        g_out[64];
    float        b_out[64];
    for (int base = 0; base < n_px; base += 64)
    {
      const int n = ((n_px - base) < 64) ? (n_px - base) : 64;
      int       any = 0;
      for (int j = 0; j < n; j++)
      {
        any |= (depth[base + j] > 0.0) ? 1 : 0;
      }
      if (any == 0)
      {
        continue;
      }
      for (int j = 0; j < n; j++)
      {
        const size_t o = ((size_t)base + (size_t)j) * 4u;
        r_in[j] = (float)rgba[o] * (1.0f / 255.0f);
        g_in[j] = (float)rgba[o + 1u] * (1.0f / 255.0f);
        b_in[j] = (float)rgba[o + 2u] * (1.0f / 255.0f);
      }
      for (int j = 0; j < n; j++)
      {
        const float lum = ((0.299f * r_in[j]) + (0.587f * g_in[j])) + (0.114f * b_in[j]);
        const float warm_raw = ((r_in[j] - b_in[j]) * RR_WARM_RB) + ((r_in[j] - g_in[j]) * RR_WARM_RG);
        const float warm = (warm_raw > 0.0f) ? warm_raw : 0.0f;
        const float heat = rr_clamp01f((RR_HEAT + (lum_k * lum)) + (warm * warm_k));
        const float t0 = rr_clamp01f(heat * (1.0f / RR_FLIR_LONG));
        const float t1 = rr_clamp01f((heat - RR_FLIR_AT1) * (1.0f / RR_FLIR_LONG));
        const float t2 = rr_clamp01f((heat - RR_FLIR_AT2) * (1.0f / RR_FLIR_LONG2));
        const float t3 = rr_clamp01f((heat - RR_FLIR_AT3) * (1.0f / RR_FLIR_LONG3));
        const float fr = (((RR_RED_COLD + (RR_RED0 * t0)) + (RR_RED1 * t1)) + (RR_RED2 * t2)) + (RR_RED3 * t3);
        const float fg = (((RR_GREEN_COLD + (RR_GREEN0 * t0)) + (RR_GREEN1 * t1)) + (RR_GREEN2 * t2))
                         + (RR_GREEN3 * t3);
        const float fb = (((RR_BLUE_COLD + (RR_BLUE0 * t0)) - (RR_BLUE1 * t1)) - (RR_BLUE2 * t2)) + (RR_BLUE3 * t3);
        r_out[j] = (fr < 0.0f) ? 0.0f : ((fr > 255.0f) ? 255.0f : fr);
        g_out[j] = (fg < 0.0f) ? 0.0f : ((fg > 255.0f) ? 255.0f : fg);
        b_out[j] = (fb < 0.0f) ? 0.0f : ((fb > 255.0f) ? 255.0f : fb);
      }
      rr_flir_out(base, n, depth, r_out, g_out, b_out, rgba);
    }
  }
}

/** A row's shear `tot` in dots, rounded away from zero and held within six either way. */
static inline int32_t rr_shift(double tot)
{
  const int ish = (int)rr_clamp((tot >= 0.0) ? (tot + 0.5) : (tot - 0.5), -7.0, 7.0);

  return (int32_t)((ish < -6) ? -6 : ((ish > 6) ? 6 : ish));
}

/** Branchless SIMD per-row CRT degauss shear, HV brownout pinch, and H-sync lock-in solver. */
void rs_crt_degauss_grid(int height, int width, double u, double env, double brownout,
                         double hum_phase, double hsync_u, int32_t *restrict shift_row,
                         uint8_t *restrict pinch_cols, uint8_t *restrict chroma_row)
{
  if ((height > 0) && (width > 0))
  {
    const int    hm1 = (height > 1) ? (height - 1) : 1;
    const double inv_h = 1.0 / (double)hm1;
    const double y_wave = u * ((double)height - 1.0);
    const double hband = (double)height * RR_WAVE_BAND;
    const double inv_band = 1.0 / ((hband > RR_WAVE_ROWS) ? hband : RR_WAVE_ROWS);
    const double pinch_base = (brownout > RR_BROWN_PINCH) ? (brownout * RR_PINCH_CELLS) : 0.0;
    for (int r = 0; r < height; r++)
    {
      const double dr = (double)r - y_wave;
      const double adr = (dr < 0.0) ? -dr : dr;
      const double dist = adr * inv_band;
      const double loc_raw = (1.0 - dist) * env;
      const double loc = (loc_raw > 0.0) ? loc_raw : 0.0;
      const double phase = (dr * RR_WAVE_ROW_RAD) + (u * RR_WAVE_RAD);
      const double dg_sh = (loc * RR_WAVE_CELLS) * rr_fast_sin(phase);
      /* Creeping 50/60 Hz AC hum wobble reserved for critical HV brownout. */
      const double hum_w = rr_fast_sin(((double)r * RR_HUM_ROW_RAD) - hum_phase);
      const double hum_sh = (brownout > RR_HUM_SHEAR_MIN) ? ((brownout * RR_HUM_CELLS) * hum_w) : 0.0;
      /* Crisp H-sync lock-in exponential slide on page/mode cut. */
      const double ny = (double)r * inv_h;
      const double hs_sh = (hsync_u > RR_SYNC_QUIET)
                             ? (((hsync_u * hsync_u) * RR_SYNC_CELLS)
                                * rr_fast_sin((ny * RR_SYNC_DOWN_RAD) + (hsync_u * RR_SYNC_RAD)))
                             : 0.0;
      const double tot = (dg_sh + hum_sh) + hs_sh;
      shift_row[r] = rr_shift(tot);
      /* Outer edge pinch strengthens near screen top/bottom corners under HV sag. */
      const double yc = (ny * 2.0) - 1.0;
      const double pinch_f = (pinch_base * (RR_PINCH_MID + ((RR_PINCH_EDGE * yc) * yc))) +
                             (((hum_w > RR_CREST_HUM) && (brownout > RR_CREST_BROWN)) ? RR_CREST_CELLS : 0.0);
      /* Each held to its cell's range ahead of its cast, once: a second hold on the cast's integer gave GCC 13's
         if-conversion a choice of five ways, and the loop no vectors. */
      pinch_cols[r] = (uint8_t)rr_clamp(pinch_f + RR_PINCH_UP, 0.0, 3.0);
      const bool   hum_lit = (brownout > RR_CHROMA_BROWN) && (hum_w > RR_CHROMA_HUM);
      const double ch_f = (loc * 255.0) + (hum_lit ? (brownout * RR_HUM_CHROMA) : 0.0);
      chroma_row[r] = (uint8_t)rr_clamp(ch_f + 0.5, 0.0, 255.0);
    }
  }
}

/** Vectorised world-to-radar projection + P7 long-persistence phosphor Braille trail stamper. */
void rs_radar_p7_trail(const double *restrict pts_x, const double *restrict pts_z,
                       const double *restrict ages, int n_pts, double ax, double az,
                       double fx, double fz, double rx, double rz, double range_m,
                       double cx, double cy, double lim_x, double lim_y, double max_age,
                       int w_cells, int h_cells, uint8_t *restrict bits, uint8_t *restrict decay_lvl)
{
  if ((n_pts > 0) && (w_cells > 0) && (h_cells > 0) && (w_cells <= 4096) && (h_cells <= 4096) &&
      (range_m > 1e-6) && (max_age > 1e-6) &&
      (isfinite(((((((((((ax + az) + fx) + fz) + rx) + rz) + range_m) + cx) + cy) + lim_x) + lim_y) + max_age) != 0))
  {
    const int    cap = (n_pts > 128) ? 128 : n_pts;
    int32_t      px_buf[128];
    int32_t      py_buf[128];
    uint8_t      lv_buf[128];
    const double inv_r = 1.0 / range_m;
    const double inv_age = 1.0 / max_age;
    const double r_cut = range_m * RR_SHOWN_OF_RANGE;
    for (int i = 0; i < cap; i++)
    {
      const double dx = pts_x[i] - ax;
      const double dz = pts_z[i] - az;
      const double fwd = (dx * fx) + (dz * fz);
      const double side = (dx * rx) + (dz * rz);
      const double d = sqrt((side * side) + (fwd * fwd));
      const double d_safe = (d > 1e-6) ? d : 1e-6;
      const double frac = ((d * inv_r) < 1.0) ? (d * inv_r) : 1.0;
      const double sc = frac / d_safe;
      const double sx = cx + ((side * sc) * lim_x);
      const double sy = cy - ((fwd * sc) * lim_y);
      const double u_age = rr_clamp01(1.0 - (ages[i] * inv_age));
      const double dec = u_age * u_age;
      const int    lvl = (int)(dec * RR_CRUMB_LEVELS) + 1;
      const bool   ok = (d <= r_cut) & (ages[i] >= 0.0) & (ages[i] < max_age);
      const double sx_c = (sx > -1e7) ? ((sx < 1e7) ? sx : 1e7) : -1e7;
      const double sy_c = (sy > -1e7) ? ((sy < 1e7) ? sy : 1e7) : -1e7;
      const int    cl_l = (lvl < 1) ? 1 : ((lvl > 4) ? 4 : lvl);
      px_buf[i] = (int32_t)floor(sx_c + 0.5);
      py_buf[i] = (int32_t)floor(sy_c + 0.5);
      lv_buf[i] = ok ? (uint8_t)cl_l : 0u;
    }
    rr_trail_put(cap, px_buf, py_buf, lv_buf, w_cells, h_cells, bits, decay_lvl);
  }
}

/** Whether a glitch is asked on a picture the kernel holds: an intensity told, the cells within its rows. */
static inline bool rr_glitch_asked(double intensity, int h_cells, int w_cells)
{
  return (intensity > RR_RF_SHOWN) && (isfinite(intensity) != 0) && (h_cells >= 4) && (w_cells >= 8)
         && (h_cells <= 4096) && (w_cells <= 4096);
}

/** Gimbal RF-multipath / VHS horizontal tracking tear + sparse snow injection in C11. */
void rs_gimbal_rf_glitch(uint8_t *restrict dots, double *restrict ink, const double *restrict ground,
                         int h_cells, int w_cells, uint64_t seed, double intensity)
{
  if (rr_glitch_asked(intensity, h_cells, w_cells))
  {
    const double cl_int = (intensity > 1.0) ? 1.0 : intensity;
    const int    h_px = h_cells * 4;
    const int    w_px = w_cells * 2;
    uint64_t     rng = seed ^ 0x51A7F3C92D8B4E11ULL;
    const int    n_bands = (cl_int > RR_TORN_TWICE) ? 2 : 1;
    uint8_t      tmp_row[256];
    const int    rw = (w_px <= 256) ? w_px : 256;
    for (int b = 0; b < n_bands; b++)
    {
      const uint64_t mod_y = rr_next_u64(&rng) % ((uint64_t)h_px - 4u);
      const int      y0 = 2 + (int)mod_y;
      const int bh = (cl_int > RR_TORN_DEEP) ? 3 : 2;
      const int dir = ((rr_next_u64(&rng) & 1u) != 0u) ? 1 : -1;
      const int sh = dir * (1 + (int)(cl_int * RR_TORN_DOTS));
      for (int dy = 0; (dy < bh) && ((y0 + dy) < h_px); dy++)
      {
        uint8_t *row = &dots[((size_t)y0 + (size_t)dy) * (size_t)w_px];
        (void)memcpy(tmp_row, row, (size_t)rw);
        for (int x = 0; x < rw; x++)
        {
          const int src = x - sh;
          row[x] = ((src >= 0) && (src < rw)) ? tmp_row[src] : 0u;
        }
        const double sp_f = (cl_int * (double)rw) * RR_SNOW;
        const int    n_sp = 2 + (int)sp_f;
        for (int s = 0; s < n_sp; s++)
        {
          const uint64_t mod_s = rr_next_u64(&rng) % (uint64_t)rw;
          row[(size_t)mod_s] = 1u;
        }
        const uint32_t u_row = ((uint32_t)y0 + (uint32_t)dy) >> 2u;
        const size_t   rr = (size_t)u_row;
        const double k = RR_TORN_INK + (RR_TORN_MORE * cl_int);
        const double tr = (dir > 0) ? RR_ICE_R : RR_AMBER_R;
        const double tg = (dir > 0) ? RR_ICE_G : RR_AMBER_G;
        const double tb = (dir > 0) ? RR_ICE_B : RR_AMBER_B;
        for (int cc = 0; cc < w_cells; cc++)
        {
          const size_t ci = ((rr * (size_t)w_cells) + (size_t)cc) * 3u;
          ink[ci] = ground[ci] + ((tr - ground[ci]) * k);
          ink[ci + 1u] = ground[ci + 1u] + ((tg - ground[ci + 1u]) * k);
          ink[ci + 2u] = ground[ci + 2u] + ((tb - ground[ci + 2u]) * k);
        }
      }
    }
  }
}
