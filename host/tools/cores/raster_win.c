/** raster_win.c - C11 lit dot-splat window pixel shader kernel (`raster_draw.py`). */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "raster_fsaa.h"

/* The library's entry, as tools.cores.raster_draw calls it. */
void rs_lit_shade_win(int npix, int npts, const int32_t *restrict win, const double *restrict normals,
                      const uint32_t *restrict materials, const double *restrict uv,
                      const double *restrict m9, const double *restrict key3,
                      const double *restrict fill3, const double *restrict half3,
                      const double *restrict pal12, uint8_t *restrict out_rgba);

static inline int rw_clamp_int(double v, int lo, int hi)
{
  int held;
  if (!(v >= (double)lo))
  {
    held = lo;
  }
  else if (v >= (double)hi)
  {
    held = hi;
  }
  else
  {
    held = (int)v;
  }
  return held;
}

/* A material's base colour: painted RGB or the palette's, the default's 22 x 30 seams darkened at `uv2`, a worn cloth's as pale as
 * that tells. */
static void rw_base(uint32_t mat, const double *restrict uv2, const double *restrict pal12, double *b)
{
  if (mat >= RL_PAINTED)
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
    rl_worn(uv2[1], b);
  }
  if (mat == 0u)
  {
    double ip0;
    double ip1;
    double fu = modf(uv2[0] * RL_SEAMS_U, &ip0);
    double fv = modf(uv2[1] * RL_SEAMS_V, &ip1);
    if (fu < 0.0)
    {
      fu += 1.0;
    }
    if (fv < 0.0)
    {
      fv += 1.0;
    }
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

static void rw_shade_win_mix(uint32_t mat, double lam, double fil, double rim, double spec,
                             const double *b, double nx, uint8_t *bytes4)
{
  const bool woven = (mat & RL_WOVEN) != 0u;
  const bool twill = (mat & RL_TWILL) != 0u;
  const bool hard = (mat & RL_HARD) != 0u;
  double     c0;
  double     c1;
  double     c2;
  if ((mat == 3u) || ((mat & RL_GLOW) != 0u))
  {
    const double cf = 0.75 + (0.25 * lam);
    c0 = b[0] * cf;
    c1 = b[1] * cf;
    c2 = b[2] * cf;
  }
  else
  {
    const double base_sh = (mat >= RL_PAINTED) ? RL_SHINE_PAINTED : RL_SHINE_BARE;
    const double shine = (mat == 1u) ? RL_SHINE_SKIN : (woven ? 0.0 : (twill ? RL_SHINE_TWILL : base_sh));
    const double df = 0.10 + (RL_KEY * lam) + fil;
    const double sp = spec * shine;
    const double rf = rim * (woven ? RL_RIM_WOVEN : (hard ? RL_RIM_HARD : RL_RIM));
    c0 = (b[0] * df) + sp + (rf * RL_RIM_RED);
    c1 = (b[1] * df) + sp + (rf * 0.75);
    c2 = (b[2] * df) + sp + (rf * 1.0);
  }
  c0 = (c0 < 0.0) ? 0.0 : ((c0 > 1.0) ? 1.0 : c0);
  c1 = (c1 < 0.0) ? 0.0 : ((c1 > 1.0) ? 1.0 : c1);
  c2 = (c2 < 0.0) ? 0.0 : ((c2 > 1.0) ? 1.0 : c2);
  /* Held to a byte ahead of the casts: a colour that is none (a NaN normal's, a NaN uv's) black. */
  bytes4[0] = (uint8_t)rw_clamp_int((c0 * 255.0) + 0.5, 0, 255);
  bytes4[1] = (uint8_t)rw_clamp_int((c1 * 255.0) + 0.5, 0, 255);
  bytes4[2] = (uint8_t)rw_clamp_int((c2 * 255.0) + 0.5, 0, 255);
  const uint32_t ta = ((nx > 0.0) ? 0u : 128u) + (hard ? 64u : 0u);
  bytes4[3] = twill ? (uint8_t)ta : (hard ? RL_HARD_ALPHA : 255u);
}

static void rw_shade_win_pt(int32_t pt, const double *restrict normals, const uint32_t *restrict materials,
                            const double *restrict uv, const double *restrict m9, const double *restrict key3,
                            const double *restrict fill3, const double *restrict half3,
                            const double *restrict pal12, uint8_t *bytes4)
{
  const size_t n_off = (size_t)pt * 3u;
  const double nx0 = normals[n_off];
  const double ny0 = normals[n_off + 1u];
  const double nz0 = normals[n_off + 2u];
  double       nx = ((nx0 * m9[0]) + (ny0 * m9[1])) + (nz0 * m9[2]);
  double       ny = ((nx0 * m9[3]) + (ny0 * m9[4])) + (nz0 * m9[5]);
  double       nz = ((nx0 * m9[6]) + (ny0 * m9[7])) + (nz0 * m9[8]);
  double       nlen = sqrt(((nx * nx) + (ny * ny)) + (nz * nz));
  if (nlen < 1e-9)
  {
    nlen = 1e-9;
  }
  nx /= nlen;
  ny /= nlen;
  nz /= nlen;
  if (nz < 0.0)
  {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }
  double lam = ((nx * key3[0]) + (ny * key3[1])) + (nz * key3[2]);
  lam = (lam < 0.0) ? 0.0 : lam;
  double fdot = ((nx * fill3[0]) + (ny * fill3[1])) + (nz * fill3[2]);
  fdot = (fdot < 0.0) ? 0.0 : fdot;
  const double   cz = (nz < 0.0) ? 0.0 : ((nz > 1.0) ? 1.0 : nz);
  const double   rim = pow(1.0 - cz, 3.0);
  double         lobe = ((nx * half3[0]) + (ny * half3[1])) + (nz * half3[2]);
  lobe = (lobe < 0.0) ? 0.0 : lobe;
  const uint32_t mat = materials[pt];
  const bool     twill = (mat & RL_TWILL) != 0u;
  const double   spec = pow(lobe, twill ? RL_GLINT : RL_LOBE)
                        + (twill ? ((RL_SHEEN / RL_SHINE_TWILL) * pow(lobe, RL_SHEEN_LOBE)) : 0.0);
  double         b[3];
  rw_base(mat, &uv[(size_t)pt * 2u], pal12, b);
  rw_shade_win_mix(mat, lam, RL_FILL * fdot, rim, spec, b, nx, bytes4);
}

/** Shade `win` splat buffer into `out_rgba` (`(height, width, 4)` uint8) matching `lit._light`. */
void rs_lit_shade_win(int npix, int npts, const int32_t *restrict win, const double *restrict normals,
                      const uint32_t *restrict materials, const double *restrict uv,
                      const double *restrict m9, const double *restrict key3,
                      const double *restrict fill3, const double *restrict half3,
                      const double *restrict pal12, uint8_t *restrict out_rgba)
{
  int32_t seen_pt[512];
  uint8_t seen_rgba[512][4];
  for (int i = 0; i < 512; i++)
  {
    seen_pt[i] = -1;
  }
  (void)memset(seen_rgba, 0, sizeof seen_rgba);

  for (int i = 0; i < npix; i++)
  {
    uint8_t      *dst4 = &out_rgba[(size_t)i * 4u];
    const int32_t pt = win[i];
    if ((pt < 0) || (pt >= npts))
    {
      (void)memset(dst4, 0, 4u);
      continue;
    }
    const uint32_t uslot = (uint32_t)pt & 511u;
    const int      slot = (int)uslot;
    if (seen_pt[slot] == pt)
    {
      (void)memcpy(dst4, seen_rgba[slot], 4u);
      continue;
    }
    uint8_t bytes4[4];
    rw_shade_win_pt(pt, normals, materials, uv, m9, key3, fill3, half3, pal12, bytes4);
    seen_pt[slot] = pt;
    (void)memcpy(seen_rgba[slot], bytes4, 4u);
    (void)memcpy(dst4, bytes4, 4u);
  }
}
