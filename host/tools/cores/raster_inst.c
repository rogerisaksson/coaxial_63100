/* SIMD C11 2D instrument kernels for cross_section, dial, and thermalmap (16x Super-RGSS + L2). */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static const uint8_t RI_BFLAT[8] = {0x01u, 0x02u, 0x04u, 0x40u, 0x08u, 0x10u, 0x20u, 0x80u};

extern void rs_l2_cell(const uint8_t cov[8], int *out_bits, int *out_alpha);

static const double RI_ROOK_X[16] = {
  -15.0 / 32.0, -13.0 / 32.0, -11.0 / 32.0, -9.0 / 32.0,
  -7.0 / 32.0,  -5.0 / 32.0,  -3.0 / 32.0,  -1.0 / 32.0,
  1.0 / 32.0,   3.0 / 32.0,   5.0 / 32.0,   7.0 / 32.0,
  9.0 / 32.0,   11.0 / 32.0,  13.0 / 32.0,  15.0 / 32.0,
};

static const double RI_ROOK_Y[16] = {
  -9.0 / 32.0,  -1.0 / 32.0,  7.0 / 32.0,   15.0 / 32.0,
  -11.0 / 32.0, -3.0 / 32.0,  5.0 / 32.0,   13.0 / 32.0,
  -13.0 / 32.0, -5.0 / 32.0,  3.0 / 32.0,   11.0 / 32.0,
  -15.0 / 32.0, -7.0 / 32.0,  1.0 / 32.0,   9.0 / 32.0,
};

static const int RI_BAYER[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};

static inline double ri_mod_pos(double x, double y)
{
  double r = fmod(x, y);
  if (r == 0.0)
  {
    return 0.0;
  }
  if (r < 0.0)
  {
    r += y;
  }
  return r;
}

/** Build `cross_section._seat_arrayed` 16x sample tables in C, returning `n_dots`. */
int rs_csec_seat(int width, int height, const double *restrict g11, int8_t *restrict out_kind,
                 double *restrict out_a, double *restrict out_b, int32_t *restrict out_x,
                 int32_t *restrict out_y)
{
  const double cx = g11[0], cy = g11[1], stretch = g11[2], can = g11[3];
  const double mag_out = g11[4], mag_in = g11[5], tooth_out = g11[6], tooth_in = g11[7];
  const double bore = g11[8], can_in = g11[9], line = g11[10];
  /* A dot is counted and placed in an `int`: a frame of more dots than one counts is refused, its sides widened
   * before they are multiplied. */
  const int fits = ((width > 0) && (height > 0)
                    && ((((int64_t)width * 2) * ((int64_t)height * 4)) <= (int64_t)INT32_MAX)) ? 1 : 0;
  const int dot_h = (fits != 0) ? (height * 4) : 0;
  const int dot_w = (fits != 0) ? (width * 2) : 0;
  int       m = 0;

  for (int y = 0; y < dot_h; y++)
  {
    for (int x = 0; x < dot_w; x++)
    {
      int8_t k16[16];
      double a16[16], b16[16];
      int    cnt = 0;
      for (int s = 0; s < 16; s++)
      {
        const double dx = (double)x + RI_ROOK_X[s] - cx;
        const double dy = (cy - (double)y - RI_ROOK_Y[s]) * stretch;
        const double radius = hypot(dx, dy);
        const double phi = atan2(dy, dx);
        if (fabs(radius - bore) <= line)
        {
          k16[cnt] = 0;
          a16[cnt] = 1.0;
          b16[cnt] = 1.0;
          cnt++;
        }
        else if (fabs(radius - tooth_in) <= line)
        {
          k16[cnt] = 0;
          a16[cnt] = 2.0;
          b16[cnt] = 1.0;
          cnt++;
        }
        else if (radius <= tooth_out)
        {
          if (tooth_in <= radius)
          {
            k16[cnt] = 1;
            a16[cnt] = radius;
            b16[cnt] = phi;
            cnt++;
          }
        }
        else if (mag_in <= radius && radius <= mag_out)
        {
          k16[cnt] = 2;
          a16[cnt] = radius;
          b16[cnt] = phi;
          cnt++;
        }
        else if (fabs(radius - can) <= line || fabs(radius - can_in) <= line)
        {
          k16[cnt] = 0;
          a16[cnt] = 8.0;
          b16[cnt] = 1.0;
          cnt++;
        }
      }
      if (cnt > 0)
      {
        const size_t off = (size_t)m * 16u;
        for (int j = 0; j < cnt; j++)
        {
          out_kind[off + (size_t)j] = k16[j];
          out_a[off + (size_t)j] = a16[j];
          out_b[off + (size_t)j] = b16[j];
        }
        for (int j = cnt; j < 16; j++)
        {
          out_kind[off + (size_t)j] = -1;
          out_a[off + (size_t)j] = 0.0;
          out_b[off + (size_t)j] = 0.0;
        }
        out_x[m] = (int32_t)x;
        out_y[m] = (int32_t)y;
        m++;
      }
    }
  }
  return m;
}

static inline double ri_exposed(double place, double blur, int pole)
{
  const double width = 0.9 - 0.1;
  if (fabs(blur) < 1e-9)
  {
    const double x = place - (double)pole;
    const double at = x - 2.0 * floor(x / 2.0);
    return (0.1 <= at && at < 0.9) ? 1.0 : 0.0;
  }
  const double x1 = (place + blur) - (double)pole, k1 = floor(x1 / 2.0);
  double       c1 = x1 - 2.0 * k1 - 0.1;
  c1 = (c1 < 0.0) ? 0.0 : ((c1 > width) ? width : c1);
  const double x0 = place - (double)pole, k0 = floor(x0 / 2.0);
  double       c0 = x0 - 2.0 * k0 - 0.1;
  c0 = (c0 < 0.0) ? 0.0 : ((c0 > width) ? width : c0);
  return ((k1 * width + c1) - (k0 * width + c0)) / blur;
}

/** A dot's 16 samples' vote (`cross_section._body`): how many are of each class - one told (`kind` 0), a tooth's of
    its slot (1), a magnet's north or its rim (2) -, the owner the class most of them are, the higher on a tie
    (`*owner`, -1 none); how many voted. */
static int ri_vote(const int8_t *restrict kind, const double *restrict a, const double *restrict b,
                   const double *restrict pars8, double thresh, double slot_step, double pole_step, double mag_mid,
                   int coast, int *owner)
{
  const double tooth_in = pars8[0], tooth_out = pars8[1], line = pars8[4], rotor = pars8[5], blur = pars8[6];
  const double tau = pars8[7];
  int          cnt[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  for (int j = 0; j < 16; j++)
  {
    const int kj = (int)kind[j];
    if (kj < 0)
    {
      break;
    }
    const double aj = a[j], bj = b[j];
    int          cj = -1;
    if (kj == 0)
    {
      cj = (int)aj;
    }
    else if (kj == 1)
    {
      const double place = ri_mod_pos(bj, tau) / slot_step;
      if (!isfinite(place))
      {
        continue;
      }
      const double whole = floor(place);
      if ((!coast) && (tooth_in <= aj) && (aj <= tooth_out) && !((place - whole) > 0.5))
      {
        const int mod3 = ((int)whole) % 3;
        cj = 3 + ((mod3 < 0) ? (mod3 + 3) : mod3);
      }
    }
    else if (kj == 2)
    {
      const double place = ri_mod_pos(bj - rotor, tau) / pole_step;
      if (!isfinite(place))
      {
        continue;
      }
      const int    is_n = ri_exposed(place, blur, 0) > thresh;
      if (is_n)
      {
        cj = 7;
      }
      else if (fabs(aj - mag_mid) <= line && ri_exposed(place, blur, 1) > thresh)
      {
        cj = 6;
      }
    }
    if (cj >= 0 && cj < 9)
    {
      cnt[cj] += 1;
    }
  }
  int total = 0, best = -1, own = -1;
  for (int c = 0; c < 9; c++)
  {
    total += cnt[c];
    if (cnt[c] > 0 && (cnt[c] > best || (cnt[c] == best && c > own)))
    {
      best = cnt[c];
      own = c;
    }
  }
  *owner = own;
  return total;
}

/** Cell `cell`'s L2 Braille (rs_l2_cell): its area's dots where one is a tooth's or a magnet's, else its track's
    beside them; lit, its dots, their alpha and its owner laid - the line class most of its lit dots are, else the
    class most are, the higher on a tie -; a cell lit by none left as it was. */
static void ri_cell(int cell, const uint8_t *restrict cell_cov, const int32_t *restrict cell_own,
                    const uint8_t *restrict track_cov, int32_t *restrict tally9, int32_t *restrict out_dots,
                    int32_t *restrict out_owner, int32_t *restrict out_alpha)
{
  uint8_t cov8[8];
  int32_t own8[8];
  int     has_area = 0;
  for (int k = 0; k < 8; k++)
  {
    cov8[k] = cell_cov[cell * 8 + k];
    own8[k] = cell_own[cell * 8 + k];
    if (cov8[k] > 0u && own8[k] >= 3 && own8[k] <= 7)
    {
      has_area = 1;
    }
  }
  if (!has_area)
  {
    for (int k = 0; k < 8; k++)
    {
      if (cov8[k] == 0u && track_cov[cell * 8 + k] > 0u)
      {
        cov8[k] = track_cov[cell * 8 + k];
        own8[k] = 0;
      }
    }
  }
  int bits = 0, alpha = 0;
  rs_l2_cell(cov8, &bits, &alpha);
  if (bits != 0)
  {
    out_dots[cell] = bits;
    out_alpha[cell] = alpha;
    int32_t *t9 = tally9 + cell * 9;
    for (int k = 0; k < 8; k++)
    {
      if ((bits & (int)RI_BFLAT[k]) != 0 && own8[k] >= 0)
      {
        t9[own8[k]] += 1;
      }
    }
    int best_line = -1, best_cnt = -1, best_c = -1;
    for (int c = 0; c < 9; c++)
    {
      if (t9[c] <= 0)
      {
        continue;
      }
      const int is_line = (c == 1 || c == 2 || c == 8) ? 1 : 0;
      if (is_line > best_line || (is_line == best_line && (t9[c] > best_cnt
                                                           || (t9[c] == best_cnt && c > best_c))))
      {
        best_line = is_line;
        best_cnt = (int)t9[c];
        best_c = c;
      }
    }
    out_owner[cell] = (int32_t)best_c;
  }
}

/** Run `cross_section._body` 16x vote reduction (`ri_vote`), hollow north outline, and L2 Braille (`ri_cell`) in C. */
void rs_csec_body(int n_dots, const int8_t *restrict kind, const double *restrict a,
                  const double *restrict b, const int32_t *restrict xs, const int32_t *restrict ys,
                  int width, int height, const double *restrict pars8, int slots, int poles,
                  int coast, uint8_t *restrict north_grid, int32_t *restrict north_idx,
                  uint8_t *restrict north_cov, uint8_t *restrict cell_cov,
                  int32_t *restrict cell_own, uint8_t *restrict track_cov,
                  int32_t *restrict tally9, int32_t *restrict out_dots,
                  int32_t *restrict out_owner, int32_t *restrict out_alpha)
{
  /* A cell's eight dots are placed in an `int`: a frame of more cells than an eighth of what one
   * counts is refused. */
  if (width <= 0 || height <= 0 || slots <= 0 || poles <= 0
      || (int64_t)width * (int64_t)height > (int64_t)(INT32_MAX / 8))
  {
    return;
  }
  const double mag_in = pars8[2], mag_out = pars8[3], tau = pars8[7];
  if (!(tau > 0.0))
  {
    return;
  }
  const double slot_step = tau / (double)slots, pole_step = tau / (double)poles;
  const double mag_mid = (mag_in + mag_out) / 2.0;
  const int    dot_w = width * 2, dot_h = height * 4, ncells = width * height;
  int          n_north = 0;

  memset(north_grid, 0, (size_t)dot_w * (size_t)dot_h);
  memset(cell_cov, 0, (size_t)ncells * 8u);
  memset(track_cov, 0, (size_t)ncells * 8u);
  memset(tally9, 0, (size_t)ncells * 9u * sizeof(int32_t));
  memset(out_dots, 0, (size_t)ncells * sizeof(int32_t));
  for (int i = 0; i < ncells * 8; i++)
  {
    cell_own[i] = -1;
  }
  for (int i = 0; i < ncells; i++)
  {
    out_owner[i] = -1;
    out_alpha[i] = 255;
  }

  for (int i = 0; i < n_dots; i++)
  {
    const size_t base = (size_t)i * 16u;
    const int    x = (int)xs[i], y = (int)ys[i];
    const double thresh = ((double)RI_BAYER[(y & 3) * 4 + (x & 3)] + 0.5) / 16.0;
    int          owner = -1;
    const int    total = ri_vote(&kind[base], &a[base], &b[base], pars8, thresh, slot_step, pole_step, mag_mid, coast,
                                 &owner);
    if (owner < 0 || total <= 0)
    {
      continue;
    }
    const uint8_t tc = (uint8_t)((total > 16) ? 16 : total);
    if (owner == 7)
    {
      if (total >= 8 && (unsigned)x < (unsigned)dot_w && (unsigned)y < (unsigned)dot_h)
      {
        north_grid[y * dot_w + x] = 1u;
      }
      north_idx[n_north] = i;
      north_cov[n_north] = tc;
      n_north++;
    }
    else if (owner == 0)
    {
      const int col = x / 2, row = y / 4;
      if (row >= 0 && row < height && col >= 0 && col < width)
      {
        track_cov[(row * width + col) * 8 + (x & 1) * 4 + (y & 3)] = tc;
      }
    }
    else
    {
      const int col = x / 2, row = y / 4;
      if (row >= 0 && row < height && col >= 0 && col < width)
      {
        const int slot = (row * width + col) * 8 + (x & 1) * 4 + (y & 3);
        cell_cov[slot] = tc;
        cell_own[slot] = owner;
      }
    }
  }
  for (int k = 0; k < n_north; k++)
  {
    const int i = north_idx[k];
    const int x = (int)xs[i], y = (int)ys[i];
    if (x <= 0 || x + 1 >= dot_w || y <= 0 || y + 1 >= dot_h
        || !north_grid[y * dot_w + x + 1] || !north_grid[y * dot_w + x - 1]
        || !north_grid[(y + 1) * dot_w + x] || !north_grid[(y - 1) * dot_w + x])
    {
      const int col = x / 2, row = y / 4;
      if (row >= 0 && row < height && col >= 0 && col < width)
      {
        const int slot = (row * width + col) * 8 + (x & 1) * 4 + (y & 3);
        cell_cov[slot] = north_cov[k];
        cell_own[slot] = 7;
      }
    }
  }
  for (int cell = 0; cell < ncells; cell++)
  {
    ri_cell(cell, cell_cov, cell_own, track_cov, tally9, out_dots, out_owner, out_alpha);
  }
}

static int ri_dial_sub_fixed(double sx, double sy, double r, const double *notch2, double rad2deg,
                             double deg2rad, int which)
{
  const double sr = hypot(sx, sy);
  if (sr > r + 2.5)
  {
    return -10;
  }
  const double turned = ri_mod_pos(225.0 - atan2(sy, sx) * rad2deg, 360.0);
  if (sr < r - 3.0 || turned > 270.0)
  {
    return -2;
  }
  if (sr > r)
  {
    for (int b = 0; b < 2; b++)
    {
      const double off = fabs(turned - notch2[b]) * deg2rad;
      if (off * sr <= 0.6 && sr >= r + 1.0)
      {
        return 7;
      }
    }
    return -2;
  }
  int k = (int)(turned / 11.25);
  if (k > 23)
  {
    k = 23;
  }
  return (turned - (double)k * 11.25 <= 0.68 * 11.25) ? (100 + which * 24 + k) : -2;
}

/** Build `dial._arrayed` 16x sample and dot arrays in C, returning `[n_dots, n_samples]`. */
void rs_dial_arrays(int width, int height, const double *restrict pars12,
                    int64_t *restrict out_dot, double *restrict out_dx, double *restrict out_dy,
                    double *restrict out_phi, int64_t *restrict out_base,
                    uint8_t *restrict out_needle, uint8_t *restrict out_sweep,
                    int64_t *restrict out_seg, int64_t *restrict out_cell,
                    int64_t *restrict out_didx, int64_t *restrict out_counts)
{
  const double cx = pars12[0], cy = pars12[1], rim = pars12[2], line = pars12[3];
  const double stretch = pars12[4], tau = pars12[5], rad2deg = pars12[6], deg2rad = pars12[7];
  const double p30 = pars12[8], p6 = pars12[9], p3 = pars12[10];
  const double notches[2][2] = {{270.0 * 0.25, 270.0 * (1000.0 / 1200.0)},
                                {270.0 * (55.0 / 190.0), 270.0 * (105.0 / 190.0)}};
  const int    has_subs = rim >= 30.0, has_micro = rim >= 60.0;
  const double sub_r = rim * 0.27, sub_off = rim * 0.44;
  const int    dot_h = height * 4, dot_w = width * 2;
  int64_t      nd = 0, ns = 0;

  for (int y = 0; y < dot_h; y++)
  {
    for (int x = 0; x < dot_w; x++)
    {
      int dot_has = 0;
      for (int s = 0; s < 16; s++)
      {
        const double dx = (double)x + RI_ROOK_X[s] - cx;
        const double dy = (cy - (double)y - RI_ROOK_Y[s]) * stretch;
        const double radius = hypot(dx, dy);
        if (radius > rim + 3.0 + line + 1.0)
        {
          continue;
        }
        dot_has = 1;
        const double phi = ri_mod_pos(atan2(dy, dx), tau);
        int          fcode = -10;
        if (radius <= 2.6)
        {
          fcode = (radius >= 2.6 - 0.7) ? 21 : -10;
        }
        else
        {
          const double t_p[3] = {p30, p6, p3};
          const double t_d[3] = {6.0, 2.5, 1.2};
          const double t_w[3] = {1.2, 0.0, 0.0};
          const int    t_c[3] = {5, 4, 3};
          const int    nt = has_micro ? 3 : 2;
          for (int ti = 0; ti < nt; ti++)
          {
            const double pitch = t_p[ti];
            const double off = fabs(ri_mod_pos(phi + pitch / 2.0, pitch) - pitch / 2.0);
            const double hw = ((t_w[ti] > line) ? t_w[ti] : line) / 2.0;
            if (off * radius <= hw && (rim - t_d[ti]) <= radius && radius <= rim)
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
            else if (fabs(radius - rim - 3.0) <= line * 0.6)
            {
              fcode = 1;
            }
            else if (rim - 11.0 <= radius && radius <= rim - 9.0)
            {
              fcode = -3;
            }
            else
            {
              const double dxp = radius * cos(phi), dyp = radius * sin(phi);
              if (has_subs)
              {
                for (int w = 0; w < 2; w++)
                {
                  const double oy = (w == 0) ? sub_off : -sub_off;
                  const int    sc = ri_dial_sub_fixed(dxp, dyp - oy, sub_r, notches[w], rad2deg,
                                                      deg2rad, w);
                  if (sc != -10)
                  {
                    fcode = sc;
                    break;
                  }
                }
              }
              if (fcode == -10 && (2.6 + 2.0) < radius && radius < (rim - 11.0 - 2.0)
                  && (((int)radius) % 3 == 0))
              {
                if (fabs(dyp) <= 0.5 || (!has_subs && fabs(dxp) <= 0.5))
                {
                  fcode = 0;
                }
              }
            }
          }
        }
        const int64_t seg = (fcode >= 100) ? (int64_t)(fcode - 100) : -1;
        const int     plain = !(seg >= 0 || fcode == -2 || fcode == -3 || fcode == -10);
        out_dot[ns] = nd;
        out_dx[ns] = dx;
        out_dy[ns] = dy;
        out_phi[ns] = phi;
        out_seg[ns] = seg;
        out_base[ns] = plain ? (int64_t)fcode : -1;
        out_needle[ns] = (uint8_t)(seg < 0 && fcode != -2 && fcode != 21 && fcode != 7);
        out_sweep[ns] = (uint8_t)(fcode == -3);
        ns++;
      }
      if (dot_has)
      {
        const int col = x / 2, row = y / 4;
        out_cell[nd] = (row >= 0 && row < height && col >= 0 && col < width)
                         ? (int64_t)(row * width + col)
                         : -1;
        out_didx[nd] = (int64_t)((x & 1) * 4 + (y & 3));
        nd++;
      }
    }
  }
  out_counts[0] = nd;
  out_counts[1] = ns;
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
  memset(dot_cnt, 0, (size_t)n_dots * sizeof(int32_t));
  memset(cell_cov, 0, (size_t)n_cells * 8u);
  memset(out_bits, 0, (size_t)n_cells * sizeof(int64_t));
  memset(out_alpha, 0, (size_t)n_cells * sizeof(int32_t));
  for (int i = 0; i < n_dots; i++)
  {
    dot_top[i] = -1;
  }
  for (int i = 0; i < n_cells * 8; i++)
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
    int64_t c = base[i];
    int     hit = 0;
    if (has_needle && needle_ok[i])
    {
      const double along = dx[i] * nc + dy[i] * ns_v;
      const double across = fabs(-dx[i] * ns_v + dy[i] * nc);
      if (0.0 <= along && along <= needle_len
          && across <= 0.75 + (0.35 - 0.75) * (along * inv_len))
      {
        hit = 1;
        c = 16;
      }
    }
    if (has_span && sweep_ok[i] && !hit)
    {
      const double p = phi[i];
      if (glow == NULL)
      {
        if (0.0 < p && p <= span && (span - p) < sweep_fade)
        {
          const double bright = 1.0 - (span - p) / sweep_fade;
          c = 8 + (int64_t)(bright * 7.0 + 0.5);
        }
      }
      else if (isfinite(p) && tau > 0.0)
      {
        int bin = ((int)(p / tau * 720.0)) % 720;
        if (bin < 0)
        {
          bin += 720;
        }
        const double g = glow[bin];
        if (g > 0.0)
        {
          const double gc = (g > 1.0) ? 1.0 : g;
          c = 8 + (int64_t)(gc * 7.0 + 0.5);
        }
      }
    }
    if (seg[i] >= 0 && seg[i] < 48 && seg_lut != NULL)
    {
      c = seg_lut[seg[i]];
    }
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
    if (dot_cnt[d] > 0 && cl >= 0)
    {
      const int slot = (int)cl * 8 + (int)didx[d];
      cell_cov[slot] = (uint8_t)((dot_cnt[d] > 16) ? 16 : dot_cnt[d]);
      cell_own[slot] = dot_top[d];
    }
  }
  for (int cl = 0; cl < n_cells; cl++)
  {
    int bits = 0, alpha = 0;
    rs_l2_cell(cell_cov + cl * 8, &bits, &alpha);
    if (bits != 0)
    {
      out_bits[cl] = (int64_t)bits;
      out_alpha[cl] = alpha;
      int64_t best = -1;
      for (int k = 0; k < 8; k++)
      {
        if ((bits & (int)RI_BFLAT[k]) != 0 && cell_own[cl * 8 + k] > best)
        {
          best = cell_own[cl * 8 + k];
        }
      }
      out_owners[cl] = best;
    }
  }
}
