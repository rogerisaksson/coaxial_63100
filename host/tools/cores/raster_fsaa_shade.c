/** raster_fsaa_shade.c - C11 16x Super-RGSS FSAA sample shading and pixel resolve kernels. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_fsaa.h"

/* How near the nearest sample's depth (an order, 1 / m) another stands and is the same surface's: a share of it, as
 * coaxial.graphics.lit folds a cell. */
#define RF_SAME_SURFACE 0.96f
/* The alpha byte from which up a pixel is a plain surface's: it falls by the samples missed, a hand's below rises. */
#define RF_PLAIN_ALPHA 240u

/* The highlight of half-vector lobe `lobe`: its 40th power, or a twill's 160th beside a softer 28th. */
static inline double rf_spec(double lobe, bool twill)
{
  const double l2 = lobe * lobe;
  const double l4 = l2 * l2;
  const double l8 = l4 * l4;
  const double l16 = l8 * l8;
  const double l32 = l16 * l16;
  const double l64 = l32 * l32;
  const double l128 = l64 * l64;
  return twill ? ((l128 * l32) + ((RL_SHEEN / RL_SHINE_TWILL) * ((l16 * l8) * l4))) : (l32 * l8);
}

/* Material `mat`'s base colour into `b`: its own RGB where painted (24 bits and up), else the palette's; the
 * default one (0) darkened along a 22 x 30 seam grid at `u`, `v`, a worn cloth's as pale as `v` tells. */
static void rf_base(uint32_t mat, double u, double v, const double *restrict pal12, double *b)
{
  if (mat >= ((uint32_t)1u << 24u))
  {
    const uint32_t r8 = (mat >> 16) & 255u;
    const uint32_t g8 = (mat >> 8) & 255u;
    const uint32_t b8 = mat & 255u;
    b[0] = (double)r8 / 255.0;
    b[1] = (double)g8 / 255.0;
    b[2] = (double)b8 / 255.0;
  }
  else
  {
    const uint32_t pi = (mat < 3u) ? mat : 3u;
    b[0] = pal12[pi * 3u];
    b[1] = pal12[(pi * 3u) + 1u];
    b[2] = pal12[(pi * 3u) + 2u];
  }
  if ((mat & RL_WORN) != 0u)
  {
    rl_worn(v, b);
  }
  if (mat == 0u)
  {
    double ip0;
    double ip1;
    double fu = modf(u * RL_SEAMS_U, &ip0);
    double fv = modf(v * RL_SEAMS_V, &ip1);
    fu = (fu < 0.0) ? (fu + 1.0) : fu;
    fv = (fv < 0.0) ? (fv + 1.0) : fv;
    const double g0 = fabs(fu - 0.5);
    const double g1 = fabs(fv - 0.5);
    const double gm = (g0 > g1) ? g0 : g1;
    double       st = (gm - RL_SEAM_FROM) * 10.0;
    st = (st < 0.0) ? 0.0 : ((st > 1.0) ? 1.0 : st);
    const double att = 1.0 - (0.5 * (st * st * (3.0 - (2.0 * st))));
    b[0] *= att;
    b[1] *= att;
    b[2] *= att;
  }
}

static inline void rf_shade_mix(uint32_t mat, double lam, double fil, double rim, double spec,
                                const double *b, double *c0, double *c1, double *c2)
{
  const bool painted = mat >= RL_PAINTED;
  const bool woven = (mat & RL_WOVEN) != 0u;
  const bool twill = (mat & RL_TWILL) != 0u;
  const bool hard = (mat & RL_HARD) != 0u;
  if ((mat == RL_CORE) || ((mat & RL_GLOW) != 0u))
  {
    const double cf = 0.75 + (0.25 * lam);
    *c0 = b[0] * cf;
    *c1 = b[1] * cf;
    *c2 = b[2] * cf;
  }
  else
  {
    const double base_sh = painted ? RL_SHINE_PAINTED : RL_SHINE_BARE;
    const double shine = (mat == 1u) ? RL_SHINE_SKIN : (woven ? 0.0 : (twill ? RL_SHINE_TWILL : base_sh));
    const double df = 0.10 + (RL_KEY * lam) + fil;
    const double sp = spec * shine;
    const double rf = rim * (woven ? RL_RIM_WOVEN : (hard ? RL_RIM_HARD : RL_RIM));
    *c0 = (b[0] * df) + sp + (rf * RL_RIM_RED);
    *c1 = (b[1] * df) + sp + (rf * 0.75);
    *c2 = (b[2] * df) + sp + (rf * 1.0);
  }
}

static void rf_shade_sample(double nx, double ny, double nz, double u, double v, uint32_t mat,
                            const double *restrict key3, const double *restrict fill3,
                            const double *restrict half3, const double *restrict pal12,
                            uint8_t *restrict rgba4)
{
  double nlen = sqrt(((nx * nx) + (ny * ny)) + (nz * nz));
  if (nlen < 1e-9)
  {
    nlen = 1e-9;
  }
  double sx = nx / nlen;
  double sy = ny / nlen;
  double sz = nz / nlen;
  if (sz < 0.0)
  {
    sx = -sx;
    sy = -sy;
    sz = -sz;
  }
  double lam = ((sx * key3[0]) + (sy * key3[1])) + (sz * key3[2]);
  lam = (lam < 0.0) ? 0.0 : lam;
  double fd = ((sx * fill3[0]) + (sy * fill3[1])) + (sz * fill3[2]);
  fd = (fd < 0.0) ? 0.0 : fd;
  const double cz = (sz < 0.0) ? 0.0 : ((sz > 1.0) ? 1.0 : sz);
  const double rim = (1.0 - cz) * (1.0 - cz) * (1.0 - cz);
  double       lobe = ((sx * half3[0]) + (sy * half3[1])) + (sz * half3[2]);
  lobe = (lobe < 0.0) ? 0.0 : lobe;
  const bool   twill = (mat & RL_TWILL) != 0u;
  const bool   hard = (mat & RL_HARD) != 0u;
  double       b[3];
  rf_base(mat, u, v, pal12, b);
  double c0 = 0.0;
  double c1 = 0.0;
  double c2 = 0.0;
  rf_shade_mix(mat, lam, RL_FILL * fd, rim, rf_spec(lobe, twill), b, &c0, &c1, &c2);
  /* Held to 0..1 ahead of the casts, a colour that is none (a NaN normal's, a NaN uv's) black. */
  c0 = (c0 > 0.0) ? ((c0 < 1.0) ? c0 : 1.0) : 0.0;
  c1 = (c1 > 0.0) ? ((c1 < 1.0) ? c1 : 1.0) : 0.0;
  c2 = (c2 > 0.0) ? ((c2 < 1.0) ? c2 : 1.0) : 0.0;
  const double q0 = (c0 * 255.0) + 0.5;
  const double q1 = (c1 * 255.0) + 0.5;
  const double q2 = (c2 * 255.0) + 0.5;
  rgba4[0] = (uint8_t)q0;
  rgba4[1] = (uint8_t)q1;
  rgba4[2] = (uint8_t)q2;
  rgba4[3] = twill ? (uint8_t)(((sx > 0.0) ? 0u : 128u) + (hard ? 64u : 0u)) : (hard ? RL_HARD_ALPHA : 255u);
}

/* Whether pixel `base`'s samples are all empty: its 16, or its one. */
static bool rf_bare(const int32_t *restrict tbuf, size_t base, int ns)
{
  bool bare;
  if (ns == 16)
  {
    int32_t all_neg = -1;
    for (int s = 0; s < 16; s++)
    {
      all_neg &= tbuf[base + (size_t)s];
    }
    bare = all_neg < 0;
  }
  else
  {
    bare = tbuf[base] < 0;
  }
  return bare;
}

/* A triangle's corners as its samples read them: their normals and uvs, and the first corner's material. */
typedef struct
{
  double   nx[3];
  double   ny[3];
  double   nz[3];
  double   u[3];
  double   v[3];
  uint32_t mat;
} rf_corners_t;

/* Triangle `tid`'s corners into `c`: its index shifted left, the low bit set where its corners b and c swapped. */
static void rf_corners(int32_t tid, const int32_t *restrict idx, const uint32_t *restrict materials,
                       const double *restrict uv, const double *restrict vbuf, size_t nv, rf_corners_t *c)
{
  const double  *vnx = &vbuf[nv * 4u];
  const double  *vny = &vbuf[nv * 5u];
  const double  *vnz = &vbuf[nv * 6u];
  const uint32_t raw = (uint32_t)tid;
  const bool     swapped = (raw & 1u) != 0u;
  const uint32_t tri = raw >> 1u;
  const size_t   to = (size_t)tri * 3u;
  const int      ia = (int)idx[to];
  const int      ib = (int)idx[to + (swapped ? 2u : 1u)];
  const int      ic = (int)idx[to + (swapped ? 1u : 2u)];
  c->nx[0] = vnx[ia];
  c->ny[0] = vny[ia];
  c->nz[0] = vnz[ia];
  c->nx[1] = vnx[ib];
  c->ny[1] = vny[ib];
  c->nz[1] = vnz[ib];
  c->nx[2] = vnx[ic];
  c->ny[2] = vny[ic];
  c->nz[2] = vnz[ic];
  c->u[0] = uv[(size_t)ia * 2u];
  c->v[0] = uv[((size_t)ia * 2u) + 1u];
  c->u[1] = uv[(size_t)ib * 2u];
  c->v[1] = uv[((size_t)ib * 2u) + 1u];
  c->u[2] = uv[(size_t)ic * 2u];
  c->v[2] = uv[((size_t)ic * 2u) + 1u];
  c->mat = materials[ia];
}

/* The nearest sample of the surface behind the near one, where that holds under a third of the pixel's hits; else
   `best_s`. */
static int rf_rep_behind(int best_s, int ns, size_t base, const int32_t *restrict tbuf, const float *restrict obuf,
                         float cut, int any_hits)
{
  int   fg_hits = 0;
  int   bg_s = best_s;
  float bg_o = 0.0f;
  for (int s = 0; s < ns; s++)
  {
    const size_t si = base + (size_t)s;
    if (tbuf[si] < 0)
    {
      continue;
    }
    const float oo = obuf[si];
    if (oo >= cut)
    {
      fg_hits++;
    }
    else if (oo > bg_o)
    {
      bg_o = oo;
      bg_s = s;
    }
    else
    {
      /* A farther sample behind the farther surface's nearest: not it. */
    }
  }
  return (((fg_hits * 3) < any_hits) && (any_hits > fg_hits)) ? bg_s : best_s;
}

/* The sample pixel `base`'s depth and hand are told by: its nearest (`best_s`), or the farther surface's nearest
 * where the near one (within 4 % of `best_o`) holds under a third of its `any_hits` hits. */
static int rf_rep_sample(const int32_t *restrict tbuf, const float *restrict obuf, size_t base, int ns,
                         int any_hits, int best_s, float best_o, float min_o)
{
  int         rep_s = best_s;
  const float cut = best_o * RF_SAME_SURFACE;
  if ((ns > 1) && !(min_o >= cut))
  {
    rep_s = rf_rep_behind(best_s, ns, base, tbuf, obuf, cut, any_hits);
  }
  return rep_s;
}

/* Pixel `pix`'s depth (sample `rep_s`'s order) and colour: the samples' squared channels' weighted mean's root, its
 * alpha the representative's hand less (a rim's, 240 up) or more by the samples missed. */
static void rf_put(size_t pix, size_t base, int ns, int any_hits, int rep_s, const uint8_t *h_arr, double sum_r,
                   double sum_g, double sum_b, double sum_w, const float *restrict obuf, double *restrict out_depth,
                   uint8_t *restrict out_rgba)
{
  const uint8_t  h_rep = h_arr[rep_s];
  const int      miss = (ns == 16) ? (16 - any_hits) : 0;
  const uint32_t um = (uint32_t)miss;
  const double   inv_w = 1.0 / ((sum_w > 1e-12) ? sum_w : 1e-12);
  const double   qr = (sqrt(sum_r * inv_w) * 255.0) + 0.5;
  const double   qg = (sqrt(sum_g * inv_w) * 255.0) + 0.5;
  const double   qb = (sqrt(sum_b * inv_w) * 255.0) + 0.5;
  out_depth[pix] = (double)obuf[base + (size_t)rep_s];
  out_rgba[pix * 4u] = (uint8_t)qr;
  out_rgba[(pix * 4u) + 1u] = (uint8_t)qg;
  out_rgba[(pix * 4u) + 2u] = (uint8_t)qb;
  out_rgba[(pix * 4u) + 3u] = (h_rep >= RF_PLAIN_ALPHA) ? (uint8_t)(255u - um) : (uint8_t)((uint32_t)h_rep + um);
}

typedef struct
{
  int     any_hits;
  int     best_s;
  float   best_o;
  float   min_o;
  double  sum_r;
  double  sum_g;
  double  sum_b;
  double  sum_w;
  uint8_t h_arr[16];
} rf_accum_t;

static void rf_resolve_hits(size_t base, int ns, const double *restrict rw, int nverts,
                            const int32_t *restrict idx, const uint32_t *restrict materials,
                            const double *restrict uv, const double *restrict vbuf,
                            const float *restrict obuf, const int32_t *restrict tbuf,
                            const float *restrict bbuf, const double *restrict key3,
                            const double *restrict fill3, const double *restrict half3,
                            const double *restrict pal12, rf_accum_t *acc)
{
  int32_t      prev_tid = -1;
  rf_corners_t c = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, 0u};
  for (int s = 0; s < ns; s++)
  {
    acc->h_arr[s] = 255u;
    const size_t  si = base + (size_t)s;
    const int32_t tid = tbuf[si];
    if (tid < 0)
    {
      continue;
    }
    acc->any_hits++;
    const float oo = obuf[si];
    if (oo > acc->best_o)
    {
      acc->best_o = oo;
      acc->best_s = s;
    }
    if (oo < acc->min_o)
    {
      acc->min_o = oo;
    }
    if (tid != prev_tid)
    {
      rf_corners(tid, idx, materials, uv, vbuf, (size_t)nverts, &c);
      prev_tid = tid;
    }
    const double w0 = (double)bbuf[si * 2u];
    const double w1 = (double)bbuf[(si * 2u) + 1u];
    const double w2 = (1.0 - w0) - w1;
    const double nx = ((w0 * c.nx[0]) + (w1 * c.nx[1])) + (w2 * c.nx[2]);
    const double ny = ((w0 * c.ny[0]) + (w1 * c.ny[1])) + (w2 * c.ny[2]);
    const double nz = ((w0 * c.nz[0]) + (w1 * c.nz[1])) + (w2 * c.nz[2]);
    const double u = ((w0 * c.u[0]) + (w1 * c.u[1])) + (w2 * c.u[2]);
    const double v = ((w0 * c.v[0]) + (w1 * c.v[1])) + (w2 * c.v[2]);
    uint8_t      rgba4[4];
    rf_shade_sample(nx, ny, nz, u, v, c.mat, key3, fill3, half3, pal12, rgba4);
    const double gw = (ns > 1) ? rw[s] : 1.0;
    const double cr = (double)rgba4[0] * (1.0 / 255.0);
    const double cg = (double)rgba4[1] * (1.0 / 255.0);
    const double cb = (double)rgba4[2] * (1.0 / 255.0);
    acc->sum_r += (cr * cr) * gw;
    acc->sum_g += (cg * cg) * gw;
    acc->sum_b += (cb * cb) * gw;
    acc->sum_w += gw;
    acc->h_arr[s] = rgba4[3];
  }
}

/* Pixel `pix`'s hits resolved into `(out_depth, out_rgba)`: false, nothing laid, where none of them is on the mesh. */
static bool rf_resolved(size_t pix, int ns, const double *restrict rw, int nverts,
                        const int32_t *restrict idx, const uint32_t *restrict materials,
                        const double *restrict uv, const double *restrict vbuf,
                        const float *restrict obuf, const int32_t *restrict tbuf,
                        const float *restrict bbuf, const double *restrict key3,
                        const double *restrict fill3, const double *restrict half3,
                        const double *restrict pal12, double *restrict out_depth,
                        uint8_t *restrict out_rgba)
{
  const size_t base = pix * (size_t)ns;
  rf_accum_t   acc = {0, -1, -INFINITY, INFINITY, 0.0, 0.0, 0.0, 0.0, {0}};

  rf_resolve_hits(base, ns, rw, nverts, idx, materials, uv, vbuf, obuf, tbuf, bbuf, key3, fill3, half3, pal12, &acc);
  if (acc.any_hits > 0)
  {
    const int best_s = (acc.best_s >= 0) ? acc.best_s : 0;
    const int rep_s = rf_rep_sample(tbuf, obuf, base, ns, acc.any_hits, best_s, acc.best_o, acc.min_o);
    rf_put(pix, base, ns, acc.any_hits, rep_s, acc.h_arr, acc.sum_r, acc.sum_g, acc.sum_b, acc.sum_w, obuf,
           out_depth, out_rgba);
  }
  return acc.any_hits > 0;
}

/** Resolve pixel `pix`'s FSAA sample hits into `(out_depth, out_rgba)`. */
void rf_resolve_pixel(size_t pix, int ns, const double *restrict rw, int nverts,
                      const int32_t *restrict idx, const uint32_t *restrict materials,
                      const double *restrict uv, const double *restrict vbuf,
                      const float *restrict obuf, const int32_t *restrict tbuf,
                      const float *restrict bbuf, const double *restrict key3,
                      const double *restrict fill3, const double *restrict half3,
                      const double *restrict pal12, double *restrict out_depth,
                      uint8_t *restrict out_rgba)
{
  if (rf_bare(tbuf, pix * (size_t)ns, ns)
      || !rf_resolved(pix, ns, rw, nverts, idx, materials, uv, vbuf, obuf, tbuf, bbuf, key3, fill3, half3, pal12, out_depth,
                      out_rgba))
  {
    out_depth[pix] = 0.0;
    (void)memset(&out_rgba[pix * 4u], 0, 4u);
  }
}
