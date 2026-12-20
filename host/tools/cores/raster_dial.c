/** raster_dial.c - SIMD C11 2D instrument kernels for dial (16x Super-RGSS + L2). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_rook.h"

extern void rs_l2_cell(const uint8_t cov[8], int *out_bits, int *out_alpha);

/* The library's entries, as tools.cores.raster_draw calls them. */
void rs_dial_arrays(int width, int height, const double *restrict pars12,
                    int64_t *restrict out_dot, double *restrict out_dx, double *restrict out_dy,
                    double *restrict out_phi, int64_t *restrict out_base,
                    uint8_t *restrict out_needle, uint8_t *restrict out_sweep,
                    int64_t *restrict out_seg, int64_t *restrict out_cell,
                    int64_t *restrict out_didx, int64_t *restrict out_counts);
void rs_dial_frame(int n_samples, int n_dots, int n_cells, const int64_t *restrict dot,
                   const double *restrict dx, const double *restrict dy,
                   const double *restrict phi, const int64_t *restrict base,
                   const uint8_t *restrict needle_ok, const uint8_t *restrict sweep_ok,
                   const int64_t *restrict seg, const int64_t *restrict cell,
                   const int64_t *restrict didx, int has_needle, double nc, double ns_v,
                   double needle_len, int has_span, double span, double sweep_fade, double tau,
                   const double *restrict glow, const int64_t *restrict seg_lut,
                   int32_t *restrict dot_cnt, int64_t *restrict dot_top,
                   uint8_t *restrict cell_cov, int64_t *restrict cell_own,
                   int64_t *restrict out_bits, int64_t *restrict out_owners,
                   int32_t *restrict out_alpha);

static int ri_dial_sub_fixed(double sx, double sy, double r, const double *notch2, double rad2deg,
                             double deg2rad, int which)
{
  const double sr = hypot(sx, sy);
  int          code = -2;
  if (sr > (r + 2.5))
  {
    code = -10;
  }
  else
  {
    const double turned = ri_mod_pos(225.0 - (atan2(sy, sx) * rad2deg), 360.0);
    if ((sr >= (r - 3.0)) && (turned <= 270.0))
    {
      if (sr > r)
      {
        for (int b = 0; b < 2; b++)
        {
          const double off = fabs(turned - notch2[b]) * deg2rad;
          if (((off * sr) <= 0.6) && (sr >= (r + 1.0)))
          {
            code = 7;
            break;
          }
        }
      }
      else
      {
        int k = (int)(turned / 11.25);
        if (k > 23)
        {
          k = 23;
        }
        code = ((turned - ((double)k * 11.25)) <= (0.68 * 11.25)) ? (100 + (which * 24) + k) : -2;
      }
    }
  }
  return code;
}

static int ri_dial_tick_code(double radius, double phi, double rim, double line, bool has_micro,
                             double p30, double p6, double p3)
{
  const double t_p[3] = {p30, p6, p3};
  const double t_d[3] = {6.0, 2.5, 1.2};
  const double t_w[3] = {1.2, 0.0, 0.0};
  const int    t_c[3] = {5, 4, 3};
  const int    nt = has_micro ? 3 : 2;
  int          fcode = -10;
  for (int ti = 0; ti < nt; ti++)
  {
    const double pitch = t_p[ti];
    const double off = fabs(ri_mod_pos(phi + (pitch / 2.0), pitch) - (pitch / 2.0));
    const double hw = ((t_w[ti] > line) ? t_w[ti] : line) / 2.0;
    if (((off * radius) <= hw) && ((rim - t_d[ti]) <= radius) && (radius <= rim))
    {
      fcode = t_c[ti];
      break;
    }
  }
  if (fcode == -10)
  {
    if (fabs(radius - rim) <= line)
    {
      fcode = 2;
    }
    else if (fabs((radius - rim) - 3.0) <= (line * 0.6))
    {
      fcode = 1;
    }
    else if (((rim - 11.0) <= radius) && (radius <= (rim - 9.0)))
    {
      fcode = -3;
    }
    else
    {
      /* Outer ring clear: inspect sub-dials and cardinal spokes next. */
    }
  }
  return fcode;
}

static int ri_dial_fcode(double radius, double phi, const double *restrict pars12)
{
  static const double NOTCHES[2][2] = {{270.0 * 0.25, 270.0 * (1000.0 / 1200.0)},
                                       {270.0 * (55.0 / 190.0), 270.0 * (105.0 / 190.0)}};
  const double        rim = pars12[2];
  const double        line = pars12[3];
  const bool          has_subs = rim >= 30.0;
  const bool          has_micro = rim >= 60.0;
  int                 fcode = -10;
  if (radius <= 2.6)
  {
    fcode = (radius >= (2.6 - 0.7)) ? 21 : -10;
  }
  else
  {
    fcode = ri_dial_tick_code(radius, phi, rim, line, has_micro, pars12[8], pars12[9], pars12[10]);
    if (fcode == -10)
    {
      const double dxp = radius * cos(phi);
      const double dyp = radius * sin(phi);
      const double sub_r = rim * 0.27;
      const double sub_off = rim * 0.44;
      if (has_subs)
      {
        for (int w = 0; w < 2; w++)
        {
          const double oy = (w == 0) ? sub_off : -sub_off;
          const int    sc = ri_dial_sub_fixed(dxp, dyp - oy, sub_r, NOTCHES[w], pars12[6],
                                              pars12[7], w);
          if (sc != -10)
          {
            fcode = sc;
            break;
          }
        }
      }
      if ((fcode == -10) && ((2.6 + 2.0) < radius) && (radius < ((rim - 11.0) - 2.0))
          && ((((int)radius) % 3) == 0))
      {
        if ((fabs(dyp) <= 0.5) || ((!has_subs) && (fabs(dxp) <= 0.5)))
        {
          fcode = 0;
        }
      }
    }
  }
  return fcode;
}

static void ri_dial_store_dot(int x, int y, int width, int height, int64_t nd,
                              int64_t *restrict out_cell, int64_t *restrict out_didx)
{
  const int col = x / 2;
  const int row = y / 4;
  out_cell[nd] = ((row >= 0) && (row < height) && (col >= 0) && (col < width))
                   ? (((int64_t)row * (int64_t)width) + (int64_t)col)
                   : -1;
  const uint32_t ux = (uint32_t)x & 1u;
  const uint32_t uy = (uint32_t)y & 3u;
  out_didx[nd] = ((int64_t)ux * 4) + (int64_t)uy;
}

/** Build `dial._arrayed` 16x sample and dot arrays in C, returning `[n_dots, n_samples]`. */
void rs_dial_arrays(int width, int height, const double *restrict pars12,
                    int64_t *restrict out_dot, double *restrict out_dx, double *restrict out_dy,
                    double *restrict out_phi, int64_t *restrict out_base,
                    uint8_t *restrict out_needle, uint8_t *restrict out_sweep,
                    int64_t *restrict out_seg, int64_t *restrict out_cell,
                    int64_t *restrict out_didx, int64_t *restrict out_counts)
{
  const double cx = pars12[0];
  const double cy = pars12[1];
  const double rim = pars12[2];
  const double line = pars12[3];
  const double stretch = pars12[4];
  const double tau = pars12[5];
  const int    dot_h = height * 4;
  const int    dot_w = width * 2;
  int64_t      nd = 0;
  int64_t      ns = 0;
  for (int y = 0; y < dot_h; y++)
  {
    for (int x = 0; x < dot_w; x++)
    {
      bool dot_has = false;
      for (int s = 0; s < 16; s++)
      {
        const double dx = ((double)x + ri_rook_x(s)) - cx;
        const double dy = ((cy - (double)y) - ri_rook_y(s)) * stretch;
        const double radius = hypot(dx, dy);
        if (radius > (((rim + 3.0) + line) + 1.0))
        {
          continue;
        }
        dot_has = true;
        const double  phi = ri_mod_pos(atan2(dy, dx), tau);
        const int     fcode = ri_dial_fcode(radius, phi, pars12);
        const int64_t seg = (fcode >= 100) ? ((int64_t)fcode - 100) : -1;
        const bool    plain = !((seg >= 0) || (fcode == -2) || (fcode == -3) || (fcode == -10));
        const bool    is_n = (seg < 0) && (fcode != -2) && (fcode != 21) && (fcode != 7);
        out_dot[ns] = nd;
        out_dx[ns] = dx;
        out_dy[ns] = dy;
        out_phi[ns] = phi;
        out_seg[ns] = seg;
        out_base[ns] = plain ? (int64_t)fcode : -1;
        out_needle[ns] = is_n ? 1u : 0u;
        out_sweep[ns] = (fcode == -3) ? 1u : 0u;
        ns++;
      }
      if (dot_has)
      {
        ri_dial_store_dot(x, y, width, height, nd, out_cell, out_didx);
        nd++;
      }
    }
  }
  out_counts[0] = nd;
  out_counts[1] = ns;
}

/* Whether a dot `along` the needle and `across` it lies on it: within its length, under its taper's half width. */
static inline bool ri_on_needle(double along, double across, double needle_len, double inv_len)
{
  return (0.0 <= along) && (along <= needle_len) && (across <= (0.75 + ((0.35 - 0.75) * (along * inv_len))));
}

static inline int64_t ri_dial_sample_c(double dx_i, double dy_i, double phi_i, int64_t base_i,
                                       uint8_t needle_i, uint8_t sweep_i, int64_t seg_i,
                                       int has_needle, double nc, double ns_v, double needle_len,
                                       double inv_len, int has_span, double span,
                                       double sweep_fade, double tau, const double *restrict glow,
                                       const int64_t *restrict seg_lut)
{
  int64_t c = base_i;
  bool    hit = false;
  if ((has_needle != 0) && (needle_i != 0u))
  {
    const double along = (dx_i * nc) + (dy_i * ns_v);
    const double across = fabs((-dx_i * ns_v) + (dy_i * nc));
    if (ri_on_needle(along, across, needle_len, inv_len))
    {
      hit = true;
      c = 16;
    }
  }
  if ((has_span != 0) && (sweep_i != 0u) && (!hit))
  {
    if (glow == NULL)
    {
      if ((0.0 < phi_i) && (phi_i <= span) && ((span - phi_i) < sweep_fade))
      {
        const double bright = 1.0 - ((span - phi_i) / sweep_fade);
        const double q = (bright * 7.0) + 0.5;
        c = 8 + (int64_t)q;
      }
    }
    else if ((isfinite(phi_i) != 0) && (tau > 0.0))
    {
      const double bin_f = (phi_i / tau) * 720.0;
      int          bin = ((int)bin_f) % 720;
      if (bin < 0)
      {
        bin += 720;
      }
      const double g = glow[bin];
      if (g > 0.0)
      {
        const double gc = (g > 1.0) ? 1.0 : g;
        const double q = (gc * 7.0) + 0.5;
        c = 8 + (int64_t)q;
      }
    }
    else
    {
      /* Non-finite phase or zero tau leaves background code. */
    }
  }
  if ((seg_i >= 0) && (seg_i < 48) && (seg_lut != NULL))
  {
    c = seg_lut[seg_i];
  }
  return c;
}

static void ri_dial_resolve(int n_cells, const uint8_t *restrict cell_cov,
                            const int64_t *restrict cell_own, int64_t *restrict out_bits,
                            int64_t *restrict out_owners, int32_t *restrict out_alpha)
{
  static const uint8_t RD_BFLAT[8] = {0x01u, 0x02u, 0x04u, 0x40u, 0x08u, 0x10u, 0x20u, 0x80u};
  for (int cl = 0; cl < n_cells; cl++)
  {
    int bits = 0;
    int alpha = 0;
    rs_l2_cell(&cell_cov[(size_t)cl * 8u], &bits, &alpha);
    if (bits != 0)
    {
      out_bits[cl] = (int64_t)bits;
      out_alpha[cl] = alpha;
      int64_t best = -1;
      for (int k = 0; k < 8; k++)
      {
        const size_t slot = ((size_t)cl * 8u) + (size_t)k;
        if (((bits & (int)RD_BFLAT[k]) != 0) && (cell_own[slot] > best))
        {
          best = cell_own[slot];
        }
      }
      out_owners[cl] = best;
    }
  }
}

/** Classify `dial` 16x samples and resolve L2 Braille `(out_bits, out_owners, out_alpha)` in C. */
void rs_dial_frame(int n_samples, int n_dots, int n_cells, const int64_t *restrict dot,
                   const double *restrict dx, const double *restrict dy,
                   const double *restrict phi, const int64_t *restrict base,
                   const uint8_t *restrict needle_ok, const uint8_t *restrict sweep_ok,
                   const int64_t *restrict seg, const int64_t *restrict cell,
                   const int64_t *restrict didx, int has_needle, double nc, double ns_v,
                   double needle_len, int has_span, double span, double sweep_fade, double tau,
                   const double *restrict glow, const int64_t *restrict seg_lut,
                   int32_t *restrict dot_cnt, int64_t *restrict dot_top,
                   uint8_t *restrict cell_cov, int64_t *restrict cell_own,
                   int64_t *restrict out_bits, int64_t *restrict out_owners,
                   int32_t *restrict out_alpha)
{
  (void)memset(dot_cnt, 0, (size_t)n_dots * sizeof(int32_t));
  (void)memset(cell_cov, 0, (size_t)n_cells * 8u);
  (void)memset(out_bits, 0, (size_t)n_cells * sizeof(int64_t));
  (void)memset(out_alpha, 0, (size_t)n_cells * sizeof(int32_t));
  for (int i = 0; i < n_dots; i++)
  {
    dot_top[i] = -1;
  }
  for (int i = 0; i < (n_cells * 8); i++)
  {
    cell_own[i] = -1;
  }
  for (int i = 0; i < n_cells; i++)
  {
    out_owners[i] = -1;
  }
  const double inv_len = 1.0 / ((needle_len > 1e-6) ? needle_len : 1e-6);
  for (int i = 0; i < n_samples; i++)
  {
    const int64_t c = ri_dial_sample_c(dx[i], dy[i], phi[i], base[i], needle_ok[i], sweep_ok[i],
                                       seg[i], has_needle, nc, ns_v, needle_len, inv_len, has_span,
                                       span, sweep_fade, tau, glow, seg_lut);
    if (c >= 0)
    {
      const int d = (int)dot[i];
      dot_cnt[d] += 1;
      if (c > dot_top[d])
      {
        dot_top[d] = c;
      }
    }
  }
  for (int d = 0; d < n_dots; d++)
  {
    const int64_t cl = cell[d];
    if ((dot_cnt[d] > 0) && (cl >= 0))
    {
      const int slot = ((int)cl * 8) + (int)didx[d];
      cell_cov[slot] = (uint8_t)((dot_cnt[d] > 16) ? 16 : dot_cnt[d]);
      cell_own[slot] = dot_top[d];
    }
  }
  ri_dial_resolve(n_cells, cell_cov, cell_own, out_bits, out_owners, out_alpha);
}
