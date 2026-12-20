/** raster_crt.c - SIMD C11 CRT free-mask, 3x3 clear map, CRT scanline/snow/wake, and Braille overlay stamp. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* The beam's hairline, chrome.py's own, by one roll a cell (0 to 1): under RC_HAIR the cell draws its dot pair, under
 * RC_HAIR_HOT in the hot ink, under RC_HAIR_GHOST with its ghost's dots too; up to RC_HAIR_DOT one dot, else none. */
#define RC_HAIR_GHOST 0.14
#define RC_HAIR_HOT 0.56
#define RC_HAIR 0.72
#define RC_HAIR_DOT 0.90
/* How many of the ghost row's free cells draw. */
#define RC_GHOST 0.55
/* Snow: the pulse from which a flake may be two dots, the share that are at a full pulse, and the cells of the field a
 * full jolt snows on besides. */
#define RC_SNOW_PAIRS_FROM 0.35
#define RC_SNOW_PAIRS 0.14
#define RC_SNOW_JOLT 0.03
/* The wake: the level of a row from which its sparkles may be dot pairs, and the share that are. */
#define RC_WAKE_PAIRS_FROM 0.65
#define RC_WAKE_PAIRS 0.28

/* A scanline's Braille dot pair in each quarter of a cell's height. */
static const uint8_t SCAN_PAIR[4] = {0x09u, 0x12u, 0x24u, 0xC0u};

/* The library's entries, as tools.cores.raster_braille calls them. */
void rs_crt_mark_row(const uint32_t *restrict u32, const uint8_t *restrict bg, int width,
                     uint8_t *restrict free_row);
void rs_crt_clear_grid(const uint8_t *restrict free_grid, int width, int height,
                       uint8_t *restrict clear_out);
int  rs_crt_field(uint8_t *restrict free_grid, int width, int height, uint64_t seed,
                  double pulse_eff, double jolt_amp, double beam_dot, double decay_rows,
                  double noise_base, double noise_swell, double band_density,
                  int32_t *restrict out_r, int32_t *restrict out_c, uint8_t *restrict out_bits,
                  uint8_t *restrict out_kind, int cap);
int  rs_braille_stamp_ov(const uint8_t *restrict cells, uint32_t *restrict raw, int width,
                         int height, int n_ov, const int32_t *restrict ov_r,
                         const int32_t *restrict ov_c, const uint32_t *restrict ov_ch);

/* The next 64 bits of the stream at `state`: known(SplitMix64). */
static inline uint64_t rc_next_u64(uint64_t *state)
{
  *state += 0x9E3779B97F4A7C15ULL;
  uint64_t z = *state;
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31);
}

/* A uniform draw on [0, 1) off the stream at `state`: known(the top 53 bits of 64, a double's significand). */
static inline double rc_rand01(uint64_t *state)
{
  const uint64_t top53 = rc_next_u64(state) >> 11;
  return (double)top53 * (1.0 / 9007199254740992.0);
}

static inline bool rc_clear_at(const uint8_t *restrict f, int r, int c, int stride)
{
  const int    below = r + 1;
  const size_t o = ((size_t)below * (size_t)stride) + (size_t)c;
  const size_t s = (size_t)stride;
  return (f[o] & f[o + 1u] & f[o + 2u] & f[o - s] & f[o - s + 1u] & f[o - s + 2u] &
          f[o + s] & f[o + s + 1u] & f[o + s + 2u]) != 0u;
}

/* Cell `r`, `c` taken out of the padded free grid `f`. */
static inline void rc_take(uint8_t *restrict f, int r, int c, int stride)
{
  const int below = r + 1;
  const int right = c + 1;
  f[((size_t)below * (size_t)stride) + (size_t)right] = 0u;
}

/** Branchless SIMD mark of one terminal row's blank/unbacked cells into padded `free_row`. */
void rs_crt_mark_row(const uint32_t *restrict u32, const uint8_t *restrict bg, int width,
                     uint8_t *restrict free_row)
{
  if (width > 0)
  {
    for (int c = 0; c < width; c++)
    {
      const uint32_t ch = u32[c];
      const bool     blank = (ch == 32u) | (ch == 0x2800u);
      const bool     no_bg = bg[c] == 0u;
      free_row[c] = (blank & no_bg) ? 1u : 0u;
    }
  }
}

/** Branchless SIMD 3x3 neighborhood clear mask from padded `(height+2)x(width+2)` `free_grid`. */
void rs_crt_clear_grid(const uint8_t *restrict free_grid, int width, int height,
                       uint8_t *restrict clear_out)
{
  if ((width > 0) && (height > 0))
  {
    const int    padded = width + 2;
    const size_t s = (size_t)padded;
    for (int r = 0; r < height; r++)
    {
      const uint8_t *restrict above = &free_grid[(size_t)r * s];
      const uint8_t *restrict mid = &above[s];
      const uint8_t *restrict below = &mid[s];
      uint8_t *restrict dst = &clear_out[(size_t)r * (size_t)width];
      for (int c = 0; c < width; c++)
      {
        const uint8_t a = (uint8_t)(above[c] & above[c + 1] & above[c + 2]);
        const uint8_t m = (uint8_t)(mid[c] & mid[c + 1] & mid[c + 2]);
        const uint8_t b = (uint8_t)(below[c] & below[c + 1] & below[c + 2]);
        dst[c] = (uint8_t)(a & m & b);
      }
    }
  }
}

/* The ghost row above `lead_i`, laid into `out_*` while under `cap`. */
static int rc_scan_ghost(uint8_t *restrict free_grid, int width, int height, int lead_i, int lead_r, uint64_t *rng,
                         int32_t *restrict out_r, int32_t *restrict out_c, uint8_t *restrict out_bits,
                         uint8_t *restrict out_kind, int n0, int cap)
{
  const int stride = width + 2;
  const int gi = lead_i - 1;
  const int ghost_r = (gi >= 0) ? (gi / 4) : ((gi - 3) / 4);
  const int ghost_sub = gi - (ghost_r * 4);
  int       n = n0;
  if ((ghost_r != lead_r) && (ghost_r >= 0) && (ghost_r < height))
  {
    const uint8_t g_pair = SCAN_PAIR[ghost_sub];
    for (int c = 0; (c < width) && (n < cap); c++)
    {
      if (rc_clear_at(free_grid, ghost_r, c, stride) && (rc_rand01(rng) < RC_GHOST))
      {
        out_r[n] = (int32_t)ghost_r;
        out_c[n] = (int32_t)c;
        out_bits[n] = g_pair;
        out_kind[n] = 1u;
        n++;
      }
    }
  }
  return n;
}

/* The beam's scanline on dot row `lead_i` (a cell row, a quarter of it) and its ghost a dot row above, laid from
 * cell 0 while under `cap`: each free cell drawn (`rng`) a pair, a pair and its ghost, or one dot; laid cells taken. */
static int rc_scan(uint8_t *restrict free_grid, int width, int height, int lead_i, uint64_t *rng,
                   int32_t *restrict out_r, int32_t *restrict out_c, uint8_t *restrict out_bits,
                   uint8_t *restrict out_kind, int cap)
{
  static const uint8_t SCAN_S0[4] = {0x01u, 0x02u, 0x04u, 0x40u};
  static const uint8_t SCAN_S1[4] = {0x08u, 0x10u, 0x20u, 0x80u};
  const int            stride = width + 2;
  int                  n = 0;
  const int            lead_r = (lead_i >= 0) ? (lead_i / 4) : ((lead_i - 3) / 4);
  const int            lead_sub = lead_i - (lead_r * 4);
  if ((lead_r >= 0) && (lead_r < height))
  {
    const uint8_t pair_bit = SCAN_PAIR[lead_sub];
    const uint8_t ghost_bit = (lead_sub > 0) ? SCAN_PAIR[lead_sub - 1] : 0u;
    for (int c = 0; (c < width) && (n < cap); c++)
    {
      if (rc_clear_at(free_grid, lead_r, c, stride))
      {
        const double roll = rc_rand01(rng);
        if (roll < RC_HAIR)
        {
          out_r[n] = (int32_t)lead_r;
          out_c[n] = (int32_t)c;
          out_bits[n] = (uint8_t)(pair_bit | ((roll < RC_HAIR_GHOST) ? ghost_bit : 0u));
          out_kind[n] = (uint8_t)((roll < RC_HAIR_HOT) ? 0u : 1u);
          n++;
        }
        else if (roll < RC_HAIR_DOT)
        {
          out_r[n] = (int32_t)lead_r;
          out_c[n] = (int32_t)c;
          out_bits[n] = (((uint32_t)c & 1u) != 0u) ? SCAN_S1[lead_sub] : SCAN_S0[lead_sub];
          out_kind[n] = 1u;
          n++;
        }
        else
        {
          /* The beam skips this cell. */
        }
      }
    }
  }
  n = rc_scan_ghost(free_grid, width, height, lead_i, lead_r, rng, out_r, out_c, out_bits, out_kind, n, cap);
  for (int i = 0; i < n; i++)
  {
    rc_take(free_grid, out_r[i], out_c[i], stride);
  }
  return n;
}

/* Snow: `snow_f` cells drawn (`rng`) at random over the field, 4 a cell of `cap` at the most, each a free one laid
 * from `n` with a dot or two (two the likelier with `pulse_eff`) and a hot or cold tint, and taken. */
static int rc_snow(uint8_t *restrict free_grid, int width, int height, double snow_f, double pulse_eff, uint64_t *rng,
                   int32_t *restrict out_r, int32_t *restrict out_c, uint8_t *restrict out_bits,
                   uint8_t *restrict out_kind, int n0, int cap)
{
  const int stride = width + 2;
  const int n_snow = ((isfinite(snow_f) != 0) && (snow_f > 0.0))
                       ? ((snow_f > ((double)cap * 4.0)) ? (cap * 4) : (int)snow_f)
                       : 0;
  int       n = n0;
  for (int i = 0; (i < n_snow) && (n < cap); i++)
  {
    const uint64_t r_draw = rc_next_u64(rng) % (uint64_t)height;
    const uint64_t c_draw = rc_next_u64(rng) % (uint64_t)width;
    const int      r = (int)r_draw;
    const int      c = (int)c_draw;
    if (rc_clear_at(free_grid, r, c, stride))
    {
      uint8_t bits = (uint8_t)(1u << (rc_next_u64(rng) & 7u));
      if (pulse_eff > RC_SNOW_PAIRS_FROM)
      {
        if (rc_rand01(rng) < (RC_SNOW_PAIRS * pulse_eff))
        {
          bits = (uint8_t)(bits | (1u << (rc_next_u64(rng) & 7u)));
        }
      }
      const uint8_t hi = (rc_rand01(rng) < pulse_eff) ? 1u : 0u;
      const uint8_t idx = (uint8_t)(rc_next_u64(rng) % 3u);
      out_r[n] = (int32_t)r;
      out_c[n] = (int32_t)c;
      out_bits[n] = bits;
      out_kind[n] = (uint8_t)(((hi != 0u) ? 5u : 2u) + idx);
      n++;
      rc_take(free_grid, r, c, stride);
    }
  }
  return n;
}

/* The phosphor's wake behind the beam at `beam_dot` (dot rows), `decay_rows` deep: on each row a density of cells
 * that falls with the row's level drawn (`rng`) and laid from `n` as kind 8 and up, the brighter rows' some pairs. */
static int rc_wake(uint8_t *restrict free_grid, int width, int height, double beam_dot, double decay_rows,
                   double pulse_eff, double band_density, uint64_t *rng, int32_t *restrict out_r,
                   int32_t *restrict out_c, uint8_t *restrict out_bits, uint8_t *restrict out_kind, int n0, int cap)
{
  const int    stride = width + 2;
  const double beam = beam_dot * 0.25;
  const double band_gain = 0.75 + (0.50 * pulse_eff);
  const double r_lo_f = beam - decay_rows;
  const double r_hi_f = beam + 1.0;
  const int    r_lo = (r_lo_f <= 0.0) ? 0 : ((r_lo_f >= (double)height) ? height : (int)r_lo_f);
  const int    r_hi = (r_hi_f <= 0.0) ? 0 : ((r_hi_f >= (double)height) ? height : (int)r_hi_f);
  int          n = n0;
  for (int r = r_lo; (r < r_hi) && (n < cap); r++)
  {
    const double level = 1.0 - ((beam - (double)r) / decay_rows);
    if (!(level > 0.0))
    {
      continue;
    }
    /* Held to the wake's levels ahead of its cast: a level that is no number (a NaN pulse) the dimmest. */
    const double lvl = level * (0.75 + (0.25 * pulse_eff)) * 8.0;
    int          idx = (int)((lvl > 0.0) ? ((lvl < 7.0) ? lvl : 7.0) : 0.0);
    if (idx < 0)
    {
      idx = 0;
    }
    if (idx > 7)
    {
      idx = 7;
    }
    const double cnt_f = band_density * band_gain * level * level * (double)width;
    const int    cnt = ((isfinite(cnt_f) != 0) && (cnt_f > 0.0))
                         ? ((cnt_f > ((double)width * 4.0)) ? (width * 4) : (int)cnt_f)
                         : 0;
    for (int k = 0; (k < cnt) && (n < cap); k++)
    {
      const uint64_t c_draw = rc_next_u64(rng) % (uint64_t)width;
      const int      c = (int)c_draw;
      if (rc_clear_at(free_grid, r, c, stride))
      {
        bool paired = false;
        if (level > RC_WAKE_PAIRS_FROM)
        {
          paired = rc_rand01(rng) < RC_WAKE_PAIRS;
        }
        const uint8_t bits = paired ? SCAN_PAIR[rc_next_u64(rng) & 3u] : (uint8_t)(1u << (rc_next_u64(rng) & 7u));
        out_r[n] = (int32_t)r;
        out_c[n] = (int32_t)c;
        out_bits[n] = bits;
        out_kind[n] = (uint8_t)(8u + (uint32_t)idx);
        n++;
        rc_take(free_grid, r, c, stride);
      }
    }
  }
  return n;
}

/** Fused C11 CRT scanline hairline, ambient snow, and decaying phosphor wake emitter. */
int rs_crt_field(uint8_t *restrict free_grid, int width, int height, uint64_t seed,
                 double pulse_eff, double jolt_amp, double beam_dot, double decay_rows,
                 double noise_base, double noise_swell, double band_density,
                 int32_t *restrict out_r, int32_t *restrict out_c, uint8_t *restrict out_bits,
                 uint8_t *restrict out_kind, int cap)
{
  int n = 0;
  if ((width > 0) && (height > 0) && (cap > 0))
  {
    uint64_t     rng = seed ^ 0xA5A55A5A12345678ULL;
    const double beam_f = (isfinite(beam_dot) != 0) ? floor(beam_dot) : -16.0;
    const int    lead_i = (beam_f < -1e7) ? -10000000 : ((beam_f > 1e7) ? 10000000 : (int)beam_f);
    const double snow_f = (noise_base + (noise_swell * pulse_eff) + (RC_SNOW_JOLT * jolt_amp)) *
                          (double)width * (double)height;
    n = rc_scan(free_grid, width, height, lead_i, &rng, out_r, out_c, out_bits, out_kind, cap);
    n = rc_snow(free_grid, width, height, snow_f, pulse_eff, &rng, out_r, out_c, out_bits, out_kind, n, cap);
    if ((decay_rows > 0.0) && (isfinite(decay_rows) != 0) && (isfinite(beam_dot) != 0))
    {
      n = rc_wake(free_grid, width, height, beam_dot, decay_rows, pulse_eff, band_density, &rng, out_r, out_c,
                  out_bits, out_kind, n, cap);
    }
  }
  return n;
}

/** Branchless SIMD Braille cell-to-UTF32 map plus overlay codepoint stamp; returns 1 if all single-cell. */
int rs_braille_stamp_ov(const uint8_t *restrict cells, uint32_t *restrict raw, int width,
                        int height, int n_ov, const int32_t *restrict ov_r,
                        const int32_t *restrict ov_c, const uint32_t *restrict ov_ch)
{
  uint32_t single = 1u;
  if ((width > 0) && (height > 0))
  {
    const size_t n = (size_t)width * (size_t)height;
    for (size_t i = 0u; i < n; i++)
    {
      const uint32_t c = (uint32_t)cells[i];
      raw[i] = (c != 0u) ? (0x2800u + c) : 32u;
    }
    for (int j = 0; j < n_ov; j++)
    {
      const int32_t  rr = ov_r[j];
      const int32_t  cc = ov_c[j];
      const uint32_t ch = ov_ch[j];
      if ((rr >= 0) && (rr < height) && (cc >= 0) && (cc < width))
      {
        raw[((size_t)rr * (size_t)width) + (size_t)cc] = ch;
      }
      single &= ((ch < 0x1100u) || ((ch >= 0x2800u) && (ch <= 0x28FFu))) ? 1u : 0u;
    }
  }
  return (int)single;
}
