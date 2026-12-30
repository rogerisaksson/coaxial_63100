/** raster_dial.c - SIMD C11 2D instrument kernels for dial (16x Super-RGSS + L2). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_rook.h"

/* The dial's face, dots from its rim as dial_face.py names them: the graduations' depths, major, minor and micro, and
 * the major's width; the bezel's ring outside the rim, half its width a share of the face's line; the sweep's band; the
 * hub's radius and its ring; the crosshair's pitch; the rims from which the micro ticks and the sub-dials stand. */
#define RI_MAJOR_TICK  6.0
#define RI_MINOR_TICK  2.5
#define RI_MICRO_TICK  1.2
#define RI_MAJOR_WIDE  1.2
#define RI_BEZEL_GAP   3.0
#define RI_BEZEL_HALF  0.6
#define RI_SWEEP_OUT   9.0
#define RI_SWEEP_IN    11.0
#define RI_HUB_R       2.6
#define RI_RING        0.7
#define RI_CROSS_PITCH 3
#define RI_MICRO_RIM   60.0
#define RI_SUB_RIM     30.0
/* A sub-dial (dial_face.py SUB_R...): its radius and its centre off the hub, shares of the rim; its scale's arc,
 * degrees clockwise from its lower left, of so many segments, their depth, dots, and the share of their pitch that is
 * lit; its band edges' notches: their end outside the arc, the gap of a dot and NOTCH, and half their width, dots. */
#define RI_SUB_R      0.27
#define RI_SUB_OFF    0.44
#define RI_SUB_ARC    270.0
#define RI_SUB_FROM   (90.0 + (RI_SUB_ARC / 2.0))
#define RI_SEGMENTS   24
#define RI_SEG_PITCH  (RI_SUB_ARC / (double)RI_SEGMENTS)
#define RI_SEG_DEPTH  3.0
#define RI_SEG_FILL   0.68
#define RI_NOTCH_END  2.5
#define RI_NOTCH_HALF 0.6
/* The needle's half width, dots, at the hub and at the tip (NEEDLE_ROOT, NEEDLE_TIP); the phosphor's bins round the
 * dial (TRAIL_BINS). */
#define RI_NEEDLE_ROOT 0.75
#define RI_NEEDLE_TIP  0.35
#define RI_TRAIL_BINS  720
/* What a sample of the dial is on, dial_face.py's classes: the crosshair, the bezel's ring, the rim's line and its ticks;
 * and the two the needle never takes, a notch's and the hub's (NOTCH_MARK, HUB). */
#define RI_CROSS      0
#define RI_BEZEL      1
#define RI_FACE       2
#define RI_MICRO      3
#define RI_MINOR      4
#define RI_MAJOR      5
#define RI_NOTCH_MARK 7
#define RI_HUB        21
/* ... or on none of those: nothing drawn, a sub-dial's ground, the sweep's band; a sub-dial's segments from RI_SEG_FROM
 * on, the second dial's after the first's. */
#define RI_NOTHING    (-10)
#define RI_SUB_GROUND (-2)
#define RI_SWEEP_BAND (-3)
#define RI_SEG_FROM   100
/* The crosshair's gap to the hub and to the sweep, and half its line's width, dots. */
#define RI_CROSS_GAP  2.0
#define RI_CROSS_HALF 0.5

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

/* Whether a sample `turned` degrees along a sub-dial's scale and `sr` off its centre, past its arc `r`, is on a notch
 * at one of its two band edges. */
static inline bool ri_dial_notched(double turned, double sr, double r, const double *notch2, double deg2rad)
{
  bool on = false;
  for (int b = 0; (b < 2) && (!on); b++)
  {
    const double off = fabs(turned - notch2[b]) * deg2rad;
    on = ((off * sr) <= RI_NOTCH_HALF) && (sr >= (r + 1.0));
  }
  return on;
}

/* A sub-dial's code at `sr` from its middle, within its notches: its ground, a notch or a segment. */
static int ri_dial_sub_arc(double sy, double sx, double rad2deg, double sr, double r, const double *notch2,
                           double deg2rad, int which)
{
  const double turned = ri_mod_pos(RI_SUB_FROM - (atan2(sy, sx) * rad2deg), 360.0);
  int          code = RI_SUB_GROUND;
  if (!((sr >= (r - RI_SEG_DEPTH)) && (turned <= RI_SUB_ARC)))
  {
    /* Off the sub-dial's arc. */
  }
  else if (sr > r)
  {
    code = ri_dial_notched(turned, sr, r, notch2, deg2rad) ? RI_NOTCH_MARK : RI_SUB_GROUND;
  }
  else
  {
    int k = (int)(turned / RI_SEG_PITCH);
    k = (k > (RI_SEGMENTS - 1)) ? (RI_SEGMENTS - 1) : k;
    code = ((turned - ((double)k * RI_SEG_PITCH)) <= (RI_SEG_FILL * RI_SEG_PITCH))
             ? (RI_SEG_FROM + (which * RI_SEGMENTS) + k)
             : RI_SUB_GROUND;
  }
  return code;
}

static int ri_dial_sub_fixed(double sx, double sy, double r, const double *notch2, double rad2deg,
                             double deg2rad, int which)
{
  const double sr = hypot(sx, sy);
  int          code = RI_SUB_GROUND;
  if (sr > (r + RI_NOTCH_END))
  {
    code = RI_NOTHING;
  }
  else
  {
    code = ri_dial_sub_arc(sy, sx, rad2deg, sr, r, notch2, deg2rad, which);
  }
  return code;
}

static int ri_dial_tick_code(double radius, double phi, double rim, double line, bool has_micro,
                             double p30, double p6, double p3)
{
  const double t_p[3] = {p30, p6, p3};
  const double t_d[3] = {RI_MAJOR_TICK, RI_MINOR_TICK, RI_MICRO_TICK};
  const double t_w[3] = {RI_MAJOR_WIDE, 0.0, 0.0};
  const int    t_c[3] = {RI_MAJOR, RI_MINOR, RI_MICRO};
  const int    nt = has_micro ? 3 : 2;
  int          fcode = RI_NOTHING;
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
  if (fcode != RI_NOTHING)
  {
    /* Laid already. */
  }
  else if (fabs(radius - rim) <= line)
  {
    fcode = RI_FACE;
  }
  else if (fabs((radius - rim) - RI_BEZEL_GAP) <= (line * RI_BEZEL_HALF))
  {
    fcode = RI_BEZEL;
  }
  else if (((rim - RI_SWEEP_IN) <= radius) && (radius <= (rim - RI_SWEEP_OUT)))
  {
    fcode = RI_SWEEP_BAND;
  }
  else
  {
    /* Outer ring clear: inspect sub-dials and cardinal spokes next. */
  }
  return fcode;
}

/* What the two sub-dials put at (`dxp`, `dyp`) off the hub, the field's in the upper half, the die's in the lower:
 * RI_NOTHING off both. */
static inline int ri_dial_subs(double dxp, double dyp, const double *restrict pars12)
{
  static const double NOTCHES[2][2] = {{RI_SUB_ARC * 0.25, RI_SUB_ARC * (1000.0 / 1200.0)},
                                       {RI_SUB_ARC * (55.0 / 190.0), RI_SUB_ARC * (105.0 / 190.0)}};
  const double        sub_r = pars12[2] * RI_SUB_R;
  const double        sub_off = pars12[2] * RI_SUB_OFF;
  int                 sc = RI_NOTHING;
  for (int w = 0; (w < 2) && (sc == RI_NOTHING); w++)
  {
    const double oy = (w == 0) ? sub_off : -sub_off;
    sc = ri_dial_sub_fixed(dxp, dyp - oy, sub_r, NOTCHES[w], pars12[6], pars12[7], w);
  }
  return sc;
}

/* The dial's code off its ticks: a sub-dial's, a dot of its cross, or nothing. */
static int ri_dial_plain(double radius, double phi, bool has_subs, const double *restrict pars12, double rim)
{
  const double dxp = radius * cos(phi);
  const double dyp = radius * sin(phi);
  const int    sub = has_subs ? ri_dial_subs(dxp, dyp, pars12) : RI_NOTHING;
  const bool between = ((RI_HUB_R + RI_CROSS_GAP) < radius) && (radius < ((rim - RI_SWEEP_IN) - RI_CROSS_GAP));
  const bool dotted = (((int)radius) % RI_CROSS_PITCH) == 0;
  const bool on_line = (fabs(dyp) <= RI_CROSS_HALF) || ((!has_subs) && (fabs(dxp) <= RI_CROSS_HALF));
  return ((sub == RI_NOTHING) && between && dotted && on_line) ? RI_CROSS : sub;
}

/* The dial's code outside its hub: a tick's, else what stands off them. */
static int ri_dial_face(double radius, double phi, double rim, double line, bool has_micro,
                        const double *restrict pars12, bool has_subs)
{
  int fcode = ri_dial_tick_code(radius, phi, rim, line, has_micro, pars12[8], pars12[9], pars12[10]);

  if (fcode == RI_NOTHING)
  {
    fcode = ri_dial_plain(radius, phi, has_subs, pars12, rim);
  }
  return fcode;
}

static int ri_dial_fcode(double radius, double phi, const double *restrict pars12)
{
  const double rim = pars12[2];
  const double line = pars12[3];
  const bool   has_subs = rim >= RI_SUB_RIM;
  const bool   has_micro = rim >= RI_MICRO_RIM;
  int          fcode = RI_NOTHING;
  if (radius <= RI_HUB_R)
  {
    fcode = (radius >= (RI_HUB_R - RI_RING)) ? RI_HUB : RI_NOTHING;
  }
  else
  {
    fcode = ri_dial_face(radius, phi, rim, line, has_micro, pars12, has_subs);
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
        if (radius > (((rim + RI_BEZEL_GAP) + line) + 1.0))
        {
          continue;
        }
        dot_has = true;
        const double  phi = ri_mod_pos(atan2(dy, dx), tau);
        const int     fcode = ri_dial_fcode(radius, phi, pars12);
        const int64_t seg = (fcode >= RI_SEG_FROM) ? ((int64_t)fcode - RI_SEG_FROM) : -1;
        const bool    plain = (fcode >= 0) && (seg < 0);
        const bool    is_n = (seg < 0) && (fcode != RI_SUB_GROUND) && (fcode != RI_HUB) && (fcode != RI_NOTCH_MARK);
        out_dot[ns] = nd;
        out_dx[ns] = dx;
        out_dy[ns] = dy;
        out_phi[ns] = phi;
        out_seg[ns] = seg;
        out_base[ns] = plain ? (int64_t)fcode : -1;
        out_needle[ns] = is_n ? 1u : 0u;
        out_sweep[ns] = (fcode == RI_SWEEP_BAND) ? 1u : 0u;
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
  return (0.0 <= along) && (along <= needle_len)
         && (across <= (RI_NEEDLE_ROOT + ((RI_NEEDLE_TIP - RI_NEEDLE_ROOT) * (along * inv_len))));
}

/* The codes a sample of the dial takes over its ground: the needle, and the sweep's trail from its dimmest to its brightest. */
#define RI_NEEDLE_CODE 16
#define RI_TRAIL_FROM  8
#define RI_TRAIL_STEPS 7.0

/* Whether the needle, its axis (`nc`, `ns_v`), covers a sample. */
static inline bool ri_needle_over(double dx_i, double dy_i, double nc, double ns_v, double needle_len, double inv_len)
{
  const double along = (dx_i * nc) + (dy_i * ns_v);
  const double across = fabs((-dx_i * ns_v) + (dy_i * nc));

  return ri_on_needle(along, across, needle_len, inv_len);
}

/* How bright the sweep's trail is at `phi_i`, 0 to 1: by how far behind the needle, or by the `glow` kept of it; under 0
   where there is none. */
static inline double ri_trail(double phi_i, double span, double sweep_fade, double tau, const double *restrict glow)
{
  double bright = -1.0;

  if (glow == NULL)
  {
    const bool behind = (0.0 < phi_i) && (phi_i <= span) && ((span - phi_i) < sweep_fade);

    bright = behind ? (1.0 - ((span - phi_i) / sweep_fade)) : -1.0;
  }
  else if ((isfinite(phi_i) != 0) && (tau > 0.0))
  {
    const double bin_f = (phi_i / tau) * (double)RI_TRAIL_BINS;
    const int    bin = ((int)bin_f) % RI_TRAIL_BINS;
    const double g = glow[(bin < 0) ? (bin + RI_TRAIL_BINS) : bin];

    bright = (g > 0.0) ? ((g > 1.0) ? 1.0 : g) : -1.0;
  }
  else
  {
    /* Non-finite phase or zero tau leaves background code. */
  }
  return bright;
}

static inline int64_t ri_dial_sample_c(double dx_i, double dy_i, double phi_i, int64_t base_i,
                                       uint8_t needle_i, uint8_t sweep_i, int64_t seg_i,
                                       int has_needle, double nc, double ns_v, double needle_len,
                                       double inv_len, int has_span, double span,
                                       double sweep_fade, double tau, const double *restrict glow,
                                       const int64_t *restrict seg_lut)
{
  const bool   hit = (has_needle != 0) && (needle_i != 0u)
                   && ri_needle_over(dx_i, dy_i, nc, ns_v, needle_len, inv_len);
  const double bright = ((has_span != 0) && (sweep_i != 0u) && !hit) ? ri_trail(phi_i, span, sweep_fade, tau, glow) : -1.0;
  const double q = (bright * RI_TRAIL_STEPS) + 0.5;
  const int64_t c = hit ? RI_NEEDLE_CODE : ((bright >= 0.0) ? (RI_TRAIL_FROM + (int64_t)q) : base_i);
  const bool   segment = (seg_i >= 0) && (seg_i < (2 * RI_SEGMENTS)) && (seg_lut != NULL);

  return segment ? seg_lut[seg_i] : c;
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
    if (bits == 0)
    {
      continue;
    }
    out_bits[cl] = (int64_t)bits;
    out_alpha[cl] = alpha;
    int64_t best = -1;
    for (int k = 0; k < 8; k++)
    {
      const size_t slot = ((size_t)cl * 8u) + (size_t)k;

      best = (((bits & (int)RD_BFLAT[k]) != 0) && (cell_own[slot] > best)) ? cell_own[slot] : best;
    }
    out_owners[cl] = best;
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
      dot_top[d] = (c > dot_top[d]) ? c : dot_top[d];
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
