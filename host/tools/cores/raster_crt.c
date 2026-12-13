/** raster_crt.c - SIMD C11 CRT free-mask, 3x3 clear map, CRT scanline/snow/wake, and Braille overlay stamp. */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static inline uint64_t rc_next_u64(uint64_t *state)
{
  uint64_t z = (*state += 0x9E3779B97F4A7C15ULL);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31);
}

static inline double rc_rand01(uint64_t *state)
{
  return (double)(rc_next_u64(state) >> 11) * (1.0 / 9007199254740992.0);
}

static inline int rc_clear_at(const uint8_t *restrict f, int r, int c, int stride)
{
  const size_t o = (size_t)(r + 1) * (size_t)stride + (size_t)c;
  const size_t s = (size_t)stride;
  return (int)(f[o] & f[o + 1u] & f[o + 2u] & f[o - s] & f[o - s + 1u] & f[o - s + 2u] &
               f[o + s] & f[o + s + 1u] & f[o + s + 2u]);
}

/** Branchless SIMD mark of one terminal row's blank/unbacked cells into padded `free_row`. */
void rs_crt_mark_row(const uint32_t *restrict u32, const uint8_t *restrict bg, int width,
                     uint8_t *restrict free_row)
{
  if (width <= 0)
  {
    return;
  }
  for (int c = 0; c < width; c++)
  {
    const uint32_t ch = u32[c];
    const uint8_t  blank = (uint8_t)((ch == 32u) | (ch == 0x2800u));
    const uint8_t  no_bg = (uint8_t)(bg[c] == 0u);
    free_row[c] = (uint8_t)(blank & no_bg);
  }
}

/** Branchless SIMD 3x3 neighborhood clear mask from padded `(height+2)x(width+2)` `free_grid`. */
void rs_crt_clear_grid(const uint8_t *restrict free_grid, int width, int height,
                       uint8_t *restrict clear_out)
{
  if (width <= 0 || height <= 0)
  {
    return;
  }
  const size_t s = (size_t)(width + 2);
  for (int r = 0; r < height; r++)
  {
    const uint8_t *restrict above = free_grid + (size_t)r * s;
    const uint8_t *restrict mid = above + s;
    const uint8_t *restrict below = mid + s;
    uint8_t *restrict dst = clear_out + (size_t)r * (size_t)width;
    for (int c = 0; c < width; c++)
    {
      const uint8_t a = (uint8_t)(above[c] & above[c + 1] & above[c + 2]);
      const uint8_t m = (uint8_t)(mid[c] & mid[c + 1] & mid[c + 2]);
      const uint8_t b = (uint8_t)(below[c] & below[c + 1] & below[c + 2]);
      dst[c] = (uint8_t)(a & m & b);
    }
  }
}

/** Fused C11 CRT scanline hairline, ambient snow, and decaying phosphor wake emitter. */
int rs_crt_field(uint8_t *restrict free_grid, int width, int height, uint64_t seed,
                 double pulse_eff, double jolt_amp, double beam_dot, double decay_rows,
                 double noise_base, double noise_swell, double band_density,
                 int32_t *restrict out_r, int32_t *restrict out_c, uint8_t *restrict out_bits,
                 uint8_t *restrict out_kind, int cap)
{
  if (width <= 0 || height <= 0 || cap <= 0)
  {
    return 0;
  }
  static const uint8_t SCAN_PAIR[4] = {0x09u, 0x12u, 0x24u, 0xC0u};
  static const uint8_t SCAN_S0[4] = {0x01u, 0x02u, 0x04u, 0x40u};
  static const uint8_t SCAN_S1[4] = {0x08u, 0x10u, 0x20u, 0x80u};
  const int            stride = width + 2;
  uint64_t             rng = seed ^ 0xA5A55A5A12345678ULL;
  int                  n = 0;

  const double beam_f = isfinite(beam_dot) ? floor(beam_dot) : -16.0;
  const int    lead_i = (beam_f < -1e7) ? -10000000 : ((beam_f > 1e7) ? 10000000 : (int)beam_f);
  const int lead_r = (lead_i >= 0) ? (lead_i / 4) : ((lead_i - 3) / 4);
  const int lead_sub = lead_i - lead_r * 4;
  const int lead_start = n;
  if (lead_r >= 0 && lead_r < height)
  {
    const uint8_t pair_bit = SCAN_PAIR[lead_sub];
    const uint8_t ghost_bit = (lead_sub > 0) ? SCAN_PAIR[lead_sub - 1] : 0u;
    for (int c = 0; c < width && n < cap; c++)
    {
      if (rc_clear_at(free_grid, lead_r, c, stride))
      {
        const double roll = rc_rand01(&rng);
        if (roll < 0.72)
        {
          out_r[n] = (int32_t)lead_r;
          out_c[n] = (int32_t)c;
          out_bits[n] = (uint8_t)(pair_bit | ((roll < 0.14) ? ghost_bit : 0u));
          out_kind[n] = (uint8_t)((roll < 0.56) ? 0u : 1u);
          n++;
        }
        else if (roll < 0.90)
        {
          out_r[n] = (int32_t)lead_r;
          out_c[n] = (int32_t)c;
          out_bits[n] = (c & 1) ? SCAN_S1[lead_sub] : SCAN_S0[lead_sub];
          out_kind[n] = 1u;
          n++;
        }
      }
    }
  }
  const int gi = lead_i - 1;
  const int ghost_r = (gi >= 0) ? (gi / 4) : ((gi - 3) / 4);
  const int ghost_sub = gi - ghost_r * 4;
  if (ghost_r != lead_r && ghost_r >= 0 && ghost_r < height)
  {
    const uint8_t g_pair = SCAN_PAIR[ghost_sub];
    for (int c = 0; c < width && n < cap; c++)
    {
      if (rc_clear_at(free_grid, ghost_r, c, stride) && rc_rand01(&rng) < 0.55)
      {
        out_r[n] = (int32_t)ghost_r;
        out_c[n] = (int32_t)c;
        out_bits[n] = g_pair;
        out_kind[n] = 1u;
        n++;
      }
    }
  }
  for (int i = lead_start; i < n; i++)
  {
    free_grid[(size_t)(out_r[i] + 1) * (size_t)stride + (size_t)(out_c[i] + 1)] = 0u;
  }

  const double snow_f = (noise_base + noise_swell * pulse_eff + 0.03 * jolt_amp) *
                        (double)width * (double)height;
  const int    n_snow = (isfinite(snow_f) && snow_f > 0.0)
                          ? ((snow_f > (double)cap * 4.0) ? (cap * 4) : (int)snow_f)
                          : 0;
  for (int i = 0; i < n_snow && n < cap; i++)
  {
    const int r = (int)(rc_next_u64(&rng) % (uint64_t)height);
    const int c = (int)(rc_next_u64(&rng) % (uint64_t)width);
    if (rc_clear_at(free_grid, r, c, stride))
    {
      uint8_t bits = (uint8_t)(1u << (rc_next_u64(&rng) & 7u));
      if (pulse_eff > 0.35 && rc_rand01(&rng) < 0.14 * pulse_eff)
      {
        bits = (uint8_t)(bits | (1u << (rc_next_u64(&rng) & 7u)));
      }
      const uint8_t hi = (rc_rand01(&rng) < pulse_eff) ? 1u : 0u;
      const uint8_t idx = (uint8_t)(rc_next_u64(&rng) % 3u);
      out_r[n] = (int32_t)r;
      out_c[n] = (int32_t)c;
      out_bits[n] = bits;
      out_kind[n] = (uint8_t)((hi ? 5u : 2u) + idx);
      n++;
      free_grid[(size_t)(r + 1) * (size_t)stride + (size_t)(c + 1)] = 0u;
    }
  }

  if (!(decay_rows > 0.0) || !isfinite(decay_rows) || !isfinite(beam_dot))
  {
    return n;
  }
  const double beam = beam_dot * 0.25;
  const double band_gain = 0.75 + 0.50 * pulse_eff;
  const double r_lo_f = beam - decay_rows;
  const double r_hi_f = beam + 1.0;
  int          r_lo = (r_lo_f <= 0.0) ? 0 : ((r_lo_f >= (double)height) ? height : (int)r_lo_f);
  int          r_hi = (r_hi_f <= 0.0) ? 0 : ((r_hi_f >= (double)height) ? height : (int)r_hi_f);
  for (int r = r_lo; r < r_hi && n < cap; r++)
  {
    const double level = 1.0 - (beam - (double)r) / decay_rows;
    if (!(level > 0.0))
    {
      continue;
    }
    /* Held to the wake's levels ahead of its cast: a level that is no number (a NaN pulse) the dimmest. */
    const double lvl = level * (0.75 + 0.25 * pulse_eff) * 8.0;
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
    const int    cnt = (isfinite(cnt_f) && cnt_f > 0.0)
                         ? ((cnt_f > (double)width * 4.0) ? (width * 4) : (int)cnt_f)
                         : 0;
    for (int k = 0; k < cnt && n < cap; k++)
    {
      const int c = (int)(rc_next_u64(&rng) % (uint64_t)width);
      if (rc_clear_at(free_grid, r, c, stride))
      {
        const uint8_t bits = (level > 0.65 && rc_rand01(&rng) < 0.28)
                               ? SCAN_PAIR[rc_next_u64(&rng) & 3u]
                               : (uint8_t)(1u << (rc_next_u64(&rng) & 7u));
        out_r[n] = (int32_t)r;
        out_c[n] = (int32_t)c;
        out_bits[n] = bits;
        out_kind[n] = (uint8_t)(8 + idx);
        n++;
        free_grid[(size_t)(r + 1) * (size_t)stride + (size_t)(c + 1)] = 0u;
      }
    }
  }
  return n;
}

/** Branchless SIMD Braille cell-to-UTF32 map plus overlay codepoint stamp; returns 1 if all single-cell. */
int rs_braille_stamp_ov(const uint8_t *restrict cells, uint32_t *restrict raw, int width,
                        int height, int n_ov, const int32_t *restrict ov_r,
                        const int32_t *restrict ov_c, const uint32_t *restrict ov_ch)
{
  if (width <= 0 || height <= 0)
  {
    return 1;
  }
  const size_t n = (size_t)width * (size_t)height;
  for (size_t i = 0u; i < n; i++)
  {
    const uint32_t c = (uint32_t)cells[i];
    raw[i] = (c != 0u) ? (0x2800u + c) : 32u;
  }
  int single = 1;
  for (int j = 0; j < n_ov; j++)
  {
    const int32_t  rr = ov_r[j], cc = ov_c[j];
    const uint32_t ch = ov_ch[j];
    if (rr >= 0 && rr < height && cc >= 0 && cc < width)
    {
      raw[(size_t)rr * (size_t)width + (size_t)cc] = ch;
    }
    single &= (ch < 0x1100u) || (ch >= 0x2800u && ch <= 0x28FFu);
  }
  return single;
}
