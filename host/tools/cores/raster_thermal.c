/* SIMD C11 L2-optimal Braille quantizer and 16x-FSAA thermalmap kernel. */
#include <stddef.h>
#include <stdint.h>

static const uint8_t RT_BBITS[2][4] = {{0x01u, 0x02u, 0x04u, 0x40u},
                                       {0x08u, 0x10u, 0x20u, 0x80u}};

static const uint8_t RT_BFLAT[8] = {0x01u, 0x02u, 0x04u, 0x40u, 0x08u, 0x10u, 0x20u, 0x80u};

static const int RT_L2_MUL[9] = {0, 840, 420, 280, 210, 168, 140, 120, 105};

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

void rs_l2_cell(const uint8_t cov[8], int *out_bits, int *out_alpha);

/** Crisp-core (`>= 6`) with L2-optimal fringe `(bits, alpha_255)` for 8 coverages in `0..16`. */
void rs_l2_cell(const uint8_t cov[8], int *out_bits, int *out_alpha)
{
  int total = 0, cbits = 0, slit = 0, nlit = 0;
  int ord[8] = {0, 1, 2, 3, 4, 5, 6, 7};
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
    return;
  }
  if (nlit > 0)
  {
    const int denom = nlit * 16;
    int       alpha = (slit * 255 + denom / 2) / denom;
    if (alpha > 255)
    {
      alpha = 255;
    }
    else if (alpha < 1)
    {
      alpha = 1;
    }
    *out_bits = cbits;
    *out_alpha = alpha;
    return;
  }
  for (int i = 1; i < 8; i++)
  {
    const int key = ord[i];
    const int kv = (int)cov[key];
    int       j = i - 1;
    while (j >= 0 && ((int)cov[ord[j]] < kv || ((int)cov[ord[j]] == kv && ord[j] > key)))
    {
      ord[j + 1] = ord[j];
      j--;
    }
    ord[j + 1] = key;
  }
  int     best_n = 0, best_s = 0, run_s = 0;
  int64_t best_sc = -1;
  for (int n = 1; n <= 8; n++)
  {
    const int v = (int)cov[ord[n - 1]];
    if (v <= 0)
    {
      break;
    }
    run_s += v;
    const int64_t sc = (int64_t)run_s * (int64_t)run_s * (int64_t)RT_L2_MUL[n];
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
    bits |= (int)RT_BFLAT[ord[k]];
  }
  const int denom = best_n * 16;
  int       alpha = (best_s * 255 + denom / 2) / denom;
  if (alpha > 255)
  {
    alpha = 255;
  }
  else if (alpha < 1)
  {
    alpha = 1;
  }
  *out_bits = bits;
  *out_alpha = alpha;
}

static int32_t rt_thermal_rgb(double celsius, const double *stops_c, const int32_t *stops_rgb,
                              int n_stops)
{
  if (celsius <= stops_c[0])
  {
    return (stops_rgb[0] << 16) | (stops_rgb[1] << 8) | stops_rgb[2];
  }
  for (int i = 0; i < n_stops - 1; i++)
  {
    if (celsius <= stops_c[i + 1])
    {
      const double  f = (celsius - stops_c[i]) / (stops_c[i + 1] - stops_c[i]);
      const int32_t r = (int32_t)((double)stops_rgb[i * 3]
                                  + (double)(stops_rgb[(i + 1) * 3] - stops_rgb[i * 3]) * f + 0.5);
      const int32_t g = (int32_t)((double)stops_rgb[i * 3 + 1]
                                  + (double)(stops_rgb[(i + 1) * 3 + 1] - stops_rgb[i * 3 + 1]) * f
                                  + 0.5);
      const int32_t b = (int32_t)((double)stops_rgb[i * 3 + 2]
                                  + (double)(stops_rgb[(i + 1) * 3 + 2] - stops_rgb[i * 3 + 2]) * f
                                  + 0.5);
      return (r << 16) | (g << 8) | b;
    }
  }
  const int last = (n_stops - 1) * 3;
  return (stops_rgb[last] << 16) | (stops_rgb[last + 1] << 8) | stops_rgb[last + 2];
}

/** Rasterise `thermalmap._braille_rows` 16x-FSAA rim and per-dot halftone in C. */
void rs_thermal_braille(int down, int cells, const double *restrict dot_temps,
                        const uint8_t *restrict fmask, const uint8_t *restrict rim_cov,
                        const uint8_t *restrict in_cov, const uint16_t *restrict noise,
                        const double *restrict stops_c, const int32_t *restrict stops_rgb,
                        int n_stops, int32_t *restrict out_codes, int32_t *restrict out_rgb)
{
  const int rows = down / 2, wide = 2 * cells;
  if (n_stops < 2 || stops_c[n_stops - 1] <= stops_c[0])
  {
    return;
  }
  const double  t_min = stops_c[0], t_span = stops_c[n_stops - 1] - t_min;
  const int32_t mark_rgb = (60 << 16) | (175 << 8) | 185;

  for (int r = 0; r < rows; r++)
  {
    const int ybase = 4 * r;
    for (int c = 0; c < cells; c++)
    {
      const int at = r * cells + c;
      const int xbase = 2 * c;
      int       marks_b = 0;
      for (int lane = 0; lane < 2; lane++)
      {
        const int i = xbase + lane;
        for (int y = 0; y < 4; y++)
        {
          if (fmask[(ybase + y) * wide + i] != 0u)
          {
            marks_b |= (int)RT_BBITS[lane][y];
          }
        }
      }
      if (marks_b != 0)
      {
        out_codes[at] = 0x2800 + marks_b;
        out_rgb[at] = mark_rgb;
        continue;
      }
      uint8_t rim8[8], in8[8];
      int     max_rim = 0, sum_rim = 0, sum_in = 0;
      for (int lane = 0; lane < 2; lane++)
      {
        const int i = xbase + lane;
        for (int y = 0; y < 4; y++)
        {
          const int     k = lane * 4 + y;
          const uint8_t rv = rim_cov[(ybase + y) * wide + i];
          const uint8_t iv = in_cov[(ybase + y) * wide + i];
          rim8[k] = rv;
          in8[k] = iv;
          if ((int)rv > max_rim)
          {
            max_rim = (int)rv;
          }
          sum_rim += (int)rv;
          sum_in += (int)iv;
        }
      }
      if (sum_rim >= 8 && (sum_in == 0 || max_rim >= 10 || sum_rim >= sum_in))
      {
        int bits = 0, alpha = 0;
        rs_l2_cell(rim8, &bits, &alpha);
        out_codes[at] = 0x2800 + bits;
        if (alpha >= 255)
        {
          out_rgb[at] = mark_rgb;
        }
        else
        {
          const int32_t g = (int32_t)RT_GAMMA[(alpha < 0) ? 0 : alpha];
          const int32_t sr = (60 * g + 127) / 255;
          const int32_t sg = (175 * g + 127) / 255;
          const int32_t sb = (185 * g + 127) / 255;
          out_rgb[at] = (sr << 16) | (sg << 8) | sb;
        }
        continue;
      }
      if (sum_in == 0)
      {
        out_codes[at] = 0x20;
        out_rgb[at] = -1;
        continue;
      }
      int    dots_b = 0, w_sum = 0;
      double t_sum = 0.0;
      for (int lane = 0; lane < 2; lane++)
      {
        const int i = xbase + lane;
        const int ni = i & 63;
        for (int y = 0; y < 4; y++)
        {
          const int cov = (int)rim8[lane * 4 + y] + (int)in8[lane * 4 + y];
          if (cov == 0)
          {
            continue;
          }
          const double t_dot = dot_temps[(ybase + y) * wide + i];
          t_sum += t_dot * (double)cov;
          w_sum += cov;
          double f = (t_dot - t_min) / t_span;
          f = (f < 0.0) ? 0.0 : ((f > 1.0) ? 1.0 : f);
          const double share = (0.40 + 0.60 * f) * ((double)cov * 0.0625) * 4096.0;
          if (share > (double)noise[((ybase + y) & 63) * 64 + ni] + 0.5)
          {
            dots_b |= (int)RT_BBITS[lane][y];
          }
        }
      }
      if (dots_b != 0 && w_sum > 0)
      {
        out_codes[at] = 0x2800 + dots_b;
        out_rgb[at] = rt_thermal_rgb(t_sum / (double)w_sum, stops_c, stops_rgb, n_stops);
      }
      else
      {
        out_codes[at] = 0x20;
        out_rgb[at] = -1;
      }
    }
  }
}
