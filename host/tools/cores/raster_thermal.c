/** raster_thermal.c - SIMD C11 L2-optimal Braille quantizer and 16x-FSAA thermalmap kernel. */
#include <stddef.h>
#include <stdint.h>

/* The share of a cell's dots lit at the ramp's cold end (thermalmap.DENSITY_COLD), and what its hot end adds. */
#define RT_SPARSE 0.40
#define RT_FULL 0.60
/* The instrument's teal, its bytes of red, green and blue (thermalmap.MARK_INK): the rim, the edges, the labels. */
#define RT_MARK_R 60u
#define RT_MARK_G 175u
#define RT_MARK_B 185u

void rs_l2_cell(const uint8_t cov[8], int *out_bits, int *out_alpha);
void rs_thermal_braille(int down, int cells, const double *restrict dot_temps,
                        const uint8_t *restrict fmask, const uint8_t *restrict rim_cov,
                        const uint8_t *restrict in_cov, const uint16_t *restrict noise,
                        const double *restrict stops_c, const int32_t *restrict stops_rgb,
                        int n_stops, int32_t *restrict out_codes, int32_t *restrict out_rgb);

static void rt_l2_fringe(const uint8_t cov[8], const uint8_t bflat[8], int *out_bits, int *out_alpha)
{
  static const int RT_L2_MUL[9] = {0, 840, 420, 280, 210, 168, 140, 120, 105};
  int              ord[8] = {0, 1, 2, 3, 4, 5, 6, 7};
  for (int i = 1; i < 8; i++)
  {
    const int key = ord[i];
    const int kv = (int)cov[key];
    int       j = i - 1;
    while ((j >= 0) && (((int)cov[ord[j]] < kv) || (((int)cov[ord[j]] == kv) && (ord[j] > key))))
    {
      ord[j + 1] = ord[j];
      j--;
    }
    ord[j + 1] = key;
  }
  int     best_n = 0;
  int     best_s = 0;
  int     run_s = 0;
  int64_t best_sc = -1;
  for (int n = 1; n <= 8; n++)
  {
    const int v = (int)cov[ord[n - 1]];
    if (v <= 0)
    {
      break;
    }
    run_s += v;
    const int64_t sc = ((int64_t)run_s * (int64_t)run_s) * (int64_t)RT_L2_MUL[n];
    if (sc > best_sc)
    {
      best_sc = sc;
      best_n = n;
      best_s = run_s;
    }
  }
  int bits = 0;
  for (int k = 0; k < best_n; k++)
  {
    bits |= (int)bflat[ord[k]];
  }
  const int denom = best_n * 16;
  int       alpha = ((best_s * 255) + (denom / 2)) / denom;
  alpha = (alpha > 255) ? 255 : ((alpha < 1) ? 1 : alpha);
  *out_bits = bits;
  *out_alpha = alpha;
}

/** Crisp-core (`>= 6`) with L2-optimal fringe `(bits, alpha_255)` for 8 coverages in `0..16`. */
void rs_l2_cell(const uint8_t cov[8], int *out_bits, int *out_alpha)
{
  static const uint8_t RT_BFLAT[8] = {0x01u, 0x02u, 0x04u, 0x40u, 0x08u, 0x10u, 0x20u, 0x80u};
  int                  total = 0;
  int                  cbits = 0;
  int                  slit = 0;
  int                  nlit = 0;
  for (int k = 0; k < 8; k++)
  {
    const int v = (int)cov[k];
    total += v;
    if (v >= 6)
    {
      cbits |= (int)RT_BFLAT[k];
      slit += v;
      nlit++;
    }
  }
  if (total < 8)
  {
    *out_bits = 0;
    *out_alpha = 0;
  }
  else if (nlit > 0)
  {
    const int denom = nlit * 16;
    int       alpha = ((slit * 255) + (denom / 2)) / denom;
    alpha = (alpha > 255) ? 255 : ((alpha < 1) ? 1 : alpha);
    *out_bits = cbits;
    *out_alpha = alpha;
  }
  else
  {
    rt_l2_fringe(cov, RT_BFLAT, out_bits, out_alpha);
  }
}

/* The colour past the first stop: between the two it lies in, or the last's. */
static int32_t rt_thermal_past(int n_stops, double celsius, const double *stops_c, const int32_t *stops_rgb)
{
  /* The first stop at or over `celsius`, `n_stops` where none is: the least index of every stop that is, taken
     without an exit from the loop, which a compiler without early-exit vectorisation (GCC 13) vectorises. */
  int     above = n_stops;
  int32_t rgb;
  for (int k = 1; k < n_stops; k++)
  {
    const int at = (celsius <= stops_c[k]) ? k : n_stops;
    above = (at < above) ? at : above;
  }
  if (above < n_stops)
  {
    const int      i = above - 1;
    const double   f = (celsius - stops_c[i]) / (stops_c[i + 1] - stops_c[i]);
    const double   dr = (double)stops_rgb[(i + 1) * 3] - (double)stops_rgb[i * 3];
    const double   dg = (double)stops_rgb[((i + 1) * 3) + 1] - (double)stops_rgb[(i * 3) + 1];
    const double   db = (double)stops_rgb[((i + 1) * 3) + 2] - (double)stops_rgb[(i * 3) + 2];
    const double   vr = ((double)stops_rgb[i * 3] + (dr * f)) + 0.5;
    const double   vg = ((double)stops_rgb[(i * 3) + 1] + (dg * f)) + 0.5;
    const double   vb = ((double)stops_rgb[(i * 3) + 2] + (db * f)) + 0.5;
    const int32_t  ir = (int32_t)vr;
    const int32_t  ig = (int32_t)vg;
    const int32_t  ib = (int32_t)vb;
    const uint32_t pk = (((uint32_t)ir & 0xFFu) << 16u) | (((uint32_t)ig & 0xFFu) << 8u) | ((uint32_t)ib & 0xFFu);
    rgb = (int32_t)pk;
  }
  else
  {
    const int      last = (n_stops - 1) * 3;
    const uint32_t pkl = (((uint32_t)stops_rgb[last] & 0xFFu) << 16u) |
                         (((uint32_t)stops_rgb[last + 1] & 0xFFu) << 8u) |
                         ((uint32_t)stops_rgb[last + 2] & 0xFFu);
    rgb = (int32_t)pkl;
  }
  return rgb;
}

static int32_t rt_thermal_rgb(double celsius, const double *stops_c, const int32_t *stops_rgb,
                              int n_stops)
{
  const uint32_t pk0 = (((uint32_t)stops_rgb[0] & 0xFFu) << 16u) |
                       (((uint32_t)stops_rgb[1] & 0xFFu) << 8u) |
                       ((uint32_t)stops_rgb[2] & 0xFFu);
  int32_t rgb = (int32_t)pk0;
  if (celsius > stops_c[0])
  {
    rgb = rt_thermal_past(n_stops, celsius, stops_c, stops_rgb);
  }
  return rgb;
}

static int rt_cell_marks(int ybase, int xbase, int wide, const uint8_t *restrict fmask, const uint8_t bbits[2][4])
{
  int marks_b = 0;
  for (int lane = 0; lane < 2; lane++)
  {
    const int i = xbase + lane;
    for (int y = 0; y < 4; y++)
    {
      if (fmask[((ybase + y) * wide) + i] != 0u)
      {
        marks_b |= (int)bbits[lane][y];
      }
    }
  }
  return marks_b;
}

static void rt_cell_rim_rgb(const uint8_t rim8[8], int32_t mark_rgb, int32_t *out_code, int32_t *out_rgb)
{
  static const uint8_t RT_GAMMA[256] = {
      0u,  21u,  28u,  34u,  39u,  43u,  46u,  50u,  53u,  56u,  59u,  61u,  64u,  66u,  68u,  70u,
     72u,  74u,  76u,  78u,  80u,  82u,  84u,  85u,  87u,  89u,  90u,  92u,  93u,  95u,  96u,  98u,
     99u, 101u, 102u, 103u, 105u, 106u, 107u, 109u, 110u, 111u, 112u, 114u, 115u, 116u, 117u, 118u,
    119u, 120u, 122u, 123u, 124u, 125u, 126u, 127u, 128u, 129u, 130u, 131u, 132u, 133u, 134u, 135u,
    136u, 137u, 138u, 139u, 140u, 141u, 142u, 143u, 144u, 144u, 145u, 146u, 147u, 148u, 149u, 150u,
    151u, 151u, 152u, 153u, 154u, 155u, 156u, 156u, 157u, 158u, 159u, 160u, 160u, 161u, 162u, 163u,
    164u, 164u, 165u, 166u, 167u, 167u, 168u, 169u, 170u, 170u, 171u, 172u, 173u, 173u, 174u, 175u,
    175u, 176u, 177u, 178u, 178u, 179u, 180u, 180u, 181u, 182u, 182u, 183u, 184u, 184u, 185u, 186u,
    186u, 187u, 188u, 188u, 189u, 190u, 190u, 191u, 192u, 192u, 193u, 194u, 194u, 195u, 195u, 196u,
    197u, 197u, 198u, 199u, 199u, 200u, 200u, 201u, 202u, 202u, 203u, 203u, 204u, 205u, 205u, 206u,
    206u, 207u, 207u, 208u, 209u, 209u, 210u, 210u, 211u, 212u, 212u, 213u, 213u, 214u, 214u, 215u,
    215u, 216u, 217u, 217u, 218u, 218u, 219u, 219u, 220u, 220u, 221u, 221u, 222u, 223u, 223u, 224u,
    224u, 225u, 225u, 226u, 226u, 227u, 227u, 228u, 228u, 229u, 229u, 230u, 230u, 231u, 231u, 232u,
    232u, 233u, 233u, 234u, 234u, 235u, 235u, 236u, 236u, 237u, 237u, 238u, 238u, 239u, 239u, 240u,
    240u, 241u, 241u, 242u, 242u, 243u, 243u, 244u, 244u, 245u, 245u, 246u, 246u, 247u, 247u, 248u,
    248u, 249u, 249u, 249u, 250u, 250u, 251u, 251u, 252u, 252u, 253u, 253u, 254u, 254u, 255u, 255u,
  };
  int bits = 0;
  int alpha = 0;
  rs_l2_cell(rim8, &bits, &alpha);
  *out_code = 0x2800 + bits;
  if (alpha >= 255)
  {
    *out_rgb = mark_rgb;
  }
  else
  {
    const uint32_t g = (uint32_t)RT_GAMMA[(alpha < 0) ? 0 : alpha];
    const uint32_t sr = ((RT_MARK_R * g) + 127u) / 255u;
    const uint32_t sg = ((RT_MARK_G * g) + 127u) / 255u;
    const uint32_t sb = ((RT_MARK_B * g) + 127u) / 255u;
    const uint32_t sr_pk = (sr << 16u) | (sg << 8u) | sb;
    *out_rgb = (int32_t)sr_pk;
  }
}

static void rt_cell_halftone(int ybase, int xbase, int wide, const uint8_t rim8[8], const uint8_t in8[8],
                             const uint8_t bbits[2][4], const double *restrict dot_temps,
                             const uint16_t *restrict noise, double t_min, double t_span,
                             const double *restrict stops_c, const int32_t *restrict stops_rgb, int n_stops,
                             int32_t *out_code, int32_t *out_rgb)
{
  int    dots_b = 0;
  int    w_sum = 0;
  double t_sum = 0.0;
  for (int lane = 0; lane < 2; lane++)
  {
    const int      i = xbase + lane;
    const uint32_t ui = (uint32_t)i & 63u;
    const int      ni = (int)ui;
    for (int y = 0; y < 4; y++)
    {
      const int cov = (int)rim8[(lane * 4) + y] + (int)in8[(lane * 4) + y];
      if (cov == 0)
      {
        continue;
      }
      const double t_dot = dot_temps[((ybase + y) * wide) + i];
      t_sum += t_dot * (double)cov;
      w_sum += cov;
      double f = (t_dot - t_min) / t_span;
      f = (f < 0.0) ? 0.0 : ((f > 1.0) ? 1.0 : f);
      const double   share = ((RT_SPARSE + (RT_FULL * f)) * ((double)cov * 0.0625)) * 4096.0;
      const uint32_t uyn = ((uint32_t)ybase + (uint32_t)y) & 63u;
      const int      ny = (int)uyn;
      if (share > ((double)noise[(ny * 64) + ni] + 0.5))
      {
        dots_b |= (int)bbits[lane][y];
      }
    }
  }
  if ((dots_b != 0) && (w_sum > 0))
  {
    *out_code = 0x2800 + dots_b;
    *out_rgb = rt_thermal_rgb(t_sum / (double)w_sum, stops_c, stops_rgb, n_stops);
  }
  else
  {
    *out_code = 0x20;
    *out_rgb = -1;
  }
}

/* A cell of no marks: the rim's where most of its cover is that, blank, or the heat's halftone. */
static void rt_thermal_dots(int xbase, const uint8_t *restrict rim_cov, int ybase, int wide,
                            const uint8_t *restrict in_cov, int32_t mark_rgb, int32_t *out_code, int32_t *out_rgb,
                            const uint8_t bbits[2][4], const double *restrict dot_temps, const uint16_t *restrict noise,
                            double t_min, double t_span, const double *restrict stops_c,
                            const int32_t *restrict stops_rgb, int n_stops)
{
  uint8_t rim8[8];
  uint8_t in8[8];
  int     max_rim = 0;
  int     sum_rim = 0;
  int     sum_in = 0;
  for (int lane = 0; lane < 2; lane++)
  {
    const int i = xbase + lane;
    for (int y = 0; y < 4; y++)
    {
      const int     k = (lane * 4) + y;
      const uint8_t rv = rim_cov[((ybase + y) * wide) + i];
      const uint8_t iv = in_cov[((ybase + y) * wide) + i];
      rim8[k] = rv;
      in8[k] = iv;
      max_rim = ((int)rv > max_rim) ? (int)rv : max_rim;
      sum_rim += (int)rv;
      sum_in += (int)iv;
    }
  }
  if ((sum_rim >= 8) && ((sum_in == 0) || (max_rim >= 10) || (sum_rim >= sum_in)))
  {
    rt_cell_rim_rgb(rim8, mark_rgb, out_code, out_rgb);
  }
  else if (sum_in == 0)
  {
    *out_code = 0x20;
    *out_rgb = -1;
  }
  else
  {
    rt_cell_halftone(ybase, xbase, wide, rim8, in8, bbits, dot_temps, noise, t_min, t_span, stops_c, stops_rgb,
                     n_stops, out_code, out_rgb);
  }
}

static void rt_thermal_cell(int ybase, int xbase, int wide, const uint8_t bbits[2][4],
                            const double *restrict dot_temps, const uint8_t *restrict fmask,
                            const uint8_t *restrict rim_cov, const uint8_t *restrict in_cov,
                            const uint16_t *restrict noise, double t_min, double t_span,
                            const double *restrict stops_c, const int32_t *restrict stops_rgb, int n_stops,
                            int32_t *out_code, int32_t *out_rgb)
{
  const int32_t mark_rgb = 0x003CAFB9;
  const int     marks_b = rt_cell_marks(ybase, xbase, wide, fmask, bbits);
  if (marks_b != 0)
  {
    *out_code = 0x2800 + marks_b;
    *out_rgb = mark_rgb;
  }
  else
  {
    rt_thermal_dots(xbase, rim_cov, ybase, wide, in_cov, mark_rgb, out_code, out_rgb, bbits, dot_temps, noise, t_min,
                    t_span, stops_c, stops_rgb, n_stops);
  }
}

/** Rasterise `thermalmap._braille_rows` 16x-FSAA rim and per-dot halftone in C. */
void rs_thermal_braille(int down, int cells, const double *restrict dot_temps,
                        const uint8_t *restrict fmask, const uint8_t *restrict rim_cov,
                        const uint8_t *restrict in_cov, const uint16_t *restrict noise,
                        const double *restrict stops_c, const int32_t *restrict stops_rgb,
                        int n_stops, int32_t *restrict out_codes, int32_t *restrict out_rgb)
{
  static const uint8_t RT_BBITS[2][4] = {{0x01u, 0x02u, 0x04u, 0x40u}, {0x08u, 0x10u, 0x20u, 0x80u}};
  if ((n_stops >= 2) && (stops_c[n_stops - 1] > stops_c[0]))
  {
    const int    rows = down / 2;
    const int    wide = 2 * cells;
    const double t_min = stops_c[0];
    const double t_span = stops_c[n_stops - 1] - t_min;
    for (int r = 0; r < rows; r++)
    {
      const int ybase = 4 * r;
      for (int c = 0; c < cells; c++)
      {
        const int at = (r * cells) + c;
        rt_thermal_cell(ybase, 2 * c, wide, RT_BBITS, dot_temps, fmask, rim_cov, in_cov, noise, t_min, t_span,
                        stops_c, stops_rgb, n_stops, &out_codes[at], &out_rgb[at]);
      }
    }
  }
}
