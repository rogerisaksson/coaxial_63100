/** raster_fsaa.c - C11 16x Super-RGSS Gaussian FSAA indexed lit triangle rasterizer and shader. */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static inline double rf_fma(double a, double b, double c)
{
#if defined(__FMA__) || defined(__ARM_FEATURE_FMA)
  return fma(a, b, c);
#else
  return a * b + c;
#endif
}

static const double RS_ROOK_X[16] = {
  -15.0 / 32.0, -13.0 / 32.0, -11.0 / 32.0, -9.0 / 32.0, -7.0 / 32.0, -5.0 / 32.0,
  -3.0 / 32.0,  -1.0 / 32.0,  1.0 / 32.0,   3.0 / 32.0,  5.0 / 32.0,  7.0 / 32.0,
  9.0 / 32.0,   11.0 / 32.0,  13.0 / 32.0,  15.0 / 32.0};
static const double RS_ROOK_Y[16] = {
  -9.0 / 32.0,  -1.0 / 32.0, 7.0 / 32.0,  15.0 / 32.0, -11.0 / 32.0, -3.0 / 32.0,
  5.0 / 32.0,   13.0 / 32.0, -13.0 / 32.0, -5.0 / 32.0, 3.0 / 32.0,   11.0 / 32.0,
  -15.0 / 32.0, -7.0 / 32.0, 1.0 / 32.0,  9.0 / 32.0};
static const double RS_ROOK_W[16] = {
  0x1.19a6a1a539286p-1, 0x1.6f578f41e1a9ep-1, 0x1.6f578f41e1a9ep-1, 0x1.19a6a1a539286p-1,
  0x1.6f578f41e1a9ep-1, 0x1.df1ab529fdd42p-1, 0x1.df1ab529fdd42p-1, 0x1.6f578f41e1a9ep-1,
  0x1.6f578f41e1a9ep-1, 0x1.df1ab529fdd42p-1, 0x1.df1ab529fdd42p-1, 0x1.6f578f41e1a9ep-1,
  0x1.19a6a1a539286p-1, 0x1.6f578f41e1a9ep-1, 0x1.6f578f41e1a9ep-1, 0x1.19a6a1a539286p-1};

static void rf_project_lit(int nverts, const double *restrict pos, const double *restrict nrm,
                           const uint32_t *restrict materials, const double *restrict m9,
                           const double *restrict centre, double distance, double scale, double cx,
                           double cy, double aspect, uint32_t under_bit, double layer_m,
                           double *restrict vbuf)
{
  const double m0 = m9[0], m1 = m9[1], m2 = m9[2];
  const double m3 = m9[3], m4 = m9[4], m5 = m9[5];
  const double m6 = m9[6], m7 = m9[7], m8 = m9[8];
  const double c0 = centre[0], c1 = centre[1], c2 = centre[2];

  const double sa = scale * aspect;
  const size_t nv = (size_t)nverts;
  double *restrict vx = vbuf;
  double *restrict vy = vx + nv;
  double *restrict vw = vy + nv;
  double *restrict vuw = vw + nv;
  double *restrict vnx = vuw + nv;
  double *restrict vny = vnx + nv;
  double *restrict vnz = vny + nv;

  for (size_t i = 0u; i < nv; i++)
  {
    const size_t o = i * 3u;
    const double qx = pos[o] - c0, qy = pos[o + 1u] - c1, qz = pos[o + 2u] - c2;
    const double tx = rf_fma(m2, qz, rf_fma(m1, qy, m0 * qx));
    const double ty = rf_fma(m5, qz, rf_fma(m4, qy, m3 * qx));
    const double tz = rf_fma(m8, qz, rf_fma(m7, qy, m6 * qx));
    const double dz = distance - tz;
    const int    ok = (dz > 1e-6) & ((tx - tx) == 0.0) & ((ty - ty) == 0.0);
    const double safe_dz = ok ? dz : 1.0;
    const double u_add = ((materials[i] & under_bit) != 0u) ? layer_m : 0.0;
    const double inv_dz = 1.0 / safe_dz;
    const double inv_uz = 1.0 / (safe_dz + u_add);
    const double w = ok ? inv_dz : 0.0;
    const double uw = ok ? inv_uz : 0.0;
    vx[i] = ok ? rf_fma(scale * w, tx, cx) : 0.0;
    vy[i] = ok ? rf_fma(-sa * w, ty, cy) : 0.0;
    vw[i] = w;
    vuw[i] = uw;
  }
  for (size_t i = 0u; i < nv; i++)
  {
    const size_t o = i * 3u;
    const double nx = nrm[o], ny = nrm[o + 1u], nz = nrm[o + 2u];
    const double vm = (vw[i] > 0.0) ? 1.0 : 0.0;
    vnx[i] = vm * rf_fma(m2, nz, rf_fma(m1, ny, m0 * nx));
    vny[i] = vm * rf_fma(m5, nz, rf_fma(m4, ny, m3 * nx));
    vnz[i] = vm * rf_fma(m8, nz, rf_fma(m7, ny, m6 * nx));
  }
}

static void rf_scan_tri(int tri_id, const double *va, const double *vb, const double *vc,
                        double area, int width, int height, int fsaa, float *restrict zbuf,
                        float *restrict obuf, int32_t *restrict tbuf, float *restrict bbuf)
{
  const double x0 = va[0], py0 = va[1], x1 = vb[0], py1 = vb[1], x2 = vc[0], py2 = vc[1];
  const double oa = va[2], ob = vb[2], oc = vc[2];
  const double ua = va[3], ub = vb[3], uc = vc[3];
  const double pad = fsaa ? 0.46875 : 0.0;
  const double w_lim = (double)(width - 1);
  const double h_lim = (double)(height - 1);
  double       min_x = (x0 < x1) ? ((x0 < x2) ? x0 : x2) : ((x1 < x2) ? x1 : x2);
  double       max_x = (x0 > x1) ? ((x0 > x2) ? x0 : x2) : ((x1 > x2) ? x1 : x2);
  double       min_y = (py0 < py1) ? ((py0 < py2) ? py0 : py2) : ((py1 < py2) ? py1 : py2);
  double       max_y = (py0 > py1) ? ((py0 > py2) ? py0 : py2) : ((py1 > py2) ? py1 : py2);
  min_x -= pad;
  max_x += pad;
  min_y -= pad;
  max_y += pad;
  if (!(max_x >= 0.0 && min_x <= w_lim && max_y >= 0.0 && min_y <= h_lim))
  {
    return;
  }
  const int    lo_x = (min_x <= 0.0) ? 0 : (int)ceil(min_x);
  const int    hi_x = (max_x >= w_lim) ? (width - 1) : (int)floor(max_x);
  const int    lo_y = (min_y <= 0.0) ? 0 : (int)ceil(min_y);
  const int    hi_y = (max_y >= h_lim) ? (height - 1) : (int)floor(max_y);
  const double inv = 1.0 / area;
  const double e0x = x2 - x1, e0y = py2 - py1;
  const double e1x = x0 - x2, e1y = py0 - py2;
  const double pad0 = (fabs(e0x) + fabs(e0y)) * pad * inv + 1e-9;
  const double pad1 = (fabs(e1x) + fabs(e1y)) * pad * inv + 1e-9;
  const double pad2 = (fabs(e0x + e1x) + fabs(e0y + e1y)) * pad * inv + 1e-9;
  double       r0s[16], r1s[16];

  if (fsaa)
  {
    for (int py = lo_y; py <= hi_y; py++)
    {
      const size_t row = (size_t)py * (size_t)width;
      const double rc0 = e0x * ((double)py - py1);
      const double rc1 = e1x * ((double)py - py2);
      for (int s = 0; s < 16; s++)
      {
        const double qy = (double)py + RS_ROOK_Y[s];
        r0s[s] = e0x * (qy - py1);
        r1s[s] = e1x * (qy - py2);
      }
      for (int px = lo_x; px <= hi_x; px++)
      {
        const double wc0 = (rc0 - e0y * ((double)px - x1)) * inv;
        const double wc1 = (rc1 - e1y * ((double)px - x2)) * inv;
        const double wc2 = (1.0 - wc0) - wc1;
        if (wc0 < -pad0 || wc1 < -pad1 || wc2 < -pad2)
        {
          continue;
        }
        double  w0v[16], w1v[16], w2v[16];
        uint8_t hit[16];
        uint8_t any = 0u;
        for (int s = 0; s < 16; s++)
        {
          const double qx = (double)px + RS_ROOK_X[s];
          const double w0 = (r0s[s] - e0y * (qx - x1)) * inv;
          const double w1 = (r1s[s] - e1y * (qx - x2)) * inv;
          const double w2 = (1.0 - w0) - w1;
          w0v[s] = w0;
          w1v[s] = w1;
          w2v[s] = w2;
          const uint8_t ok = (uint8_t)((w0 >= 0.0) & (w1 >= 0.0) & (w2 >= 0.0));
          hit[s] = ok;
          any |= ok;
        }
        if (any == 0u)
        {
          continue;
        }
        const size_t base = (row + (size_t)px) * 16u;
        for (int s = 0; s < 16; s++)
        {
          const size_t si = base + (size_t)s;
          const float  zt = (float)rf_fma(w2v[s], uc, rf_fma(w1v[s], ub, w0v[s] * ua));
          const float  ot = (float)rf_fma(w2v[s], oc, rf_fma(w1v[s], ob, w0v[s] * oa));
          const int    take = (hit[s] != 0u) & (zt > zbuf[si]);
          zbuf[si] = take ? zt : zbuf[si];
          obuf[si] = take ? ot : obuf[si];
          tbuf[si] = take ? (int32_t)tri_id : tbuf[si];
          bbuf[si * 2u] = take ? (float)w0v[s] : bbuf[si * 2u];
          bbuf[si * 2u + 1u] = take ? (float)w1v[s] : bbuf[si * 2u + 1u];
        }
      }
    }
    return;
  }
  for (int py = lo_y; py <= hi_y; py++)
  {
    const size_t row = (size_t)py * (size_t)width;
    const double rc0 = e0x * ((double)py - py1);
    const double rc1 = e1x * ((double)py - py2);
    for (int px = lo_x; px <= hi_x; px++)
    {
      const double w0 = (rc0 - e0y * ((double)px - x1)) * inv;
      const double w1 = (rc1 - e1y * ((double)px - x2)) * inv;
      const double w2 = (1.0 - w0) - w1;
      if (w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0)
      {
        const float  zt = (float)((w0 * ua + w1 * ub) + w2 * uc);
        const size_t si = row + (size_t)px;
        if (zt > zbuf[si])
        {
          zbuf[si] = zt;
          obuf[si] = (float)((w0 * oa + w1 * ob) + w2 * oc);
          tbuf[si] = (int32_t)tri_id;
          bbuf[si * 2u] = (float)w0;
          bbuf[si * 2u + 1u] = (float)w1;
        }
      }
    }
  }
}

static void rf_shade_sample(double nx, double ny, double nz, double u, double v, uint32_t mat,
                            const double *restrict key3, const double *restrict fill3,
                            const double *restrict half3, const double *restrict pal12,
                            uint8_t *restrict rgba4)
{
  double nlen = sqrt((nx * nx + ny * ny) + nz * nz);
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
  double lam = rf_fma(nz, key3[2], rf_fma(ny, key3[1], nx * key3[0]));
  lam = (lam < 0.0) ? 0.0 : lam;
  double fd = rf_fma(nz, fill3[2], rf_fma(ny, fill3[1], nx * fill3[0]));
  fd = (fd < 0.0) ? 0.0 : fd;
  const double   fil = 0.35 * fd;
  const double   cz = (nz < 0.0) ? 0.0 : ((nz > 1.0) ? 1.0 : nz);
  const double   rim = (1.0 - cz) * (1.0 - cz) * (1.0 - cz);
  double         lobe = rf_fma(nz, half3[2], rf_fma(ny, half3[1], nx * half3[0]));
  lobe = (lobe < 0.0) ? 0.0 : lobe;
  const int      painted = (mat >= (1u << 24));
  const int      woven = (mat & (1u << 25)) != 0u;
  const int      twill = (mat & (1u << 27)) != 0u;
  const int      hard = (mat & (1u << 28)) != 0u;
  const double l2 = lobe * lobe, l4 = l2 * l2, l8 = l4 * l4, l16 = l8 * l8, l32 = l16 * l16;
  const double l64 = l32 * l32, l128 = l64 * l64;
  const double spec = twill ? (l128 * l32 + (0.6 / 0.9) * ((l16 * l8) * l4)) : (l32 * l8);
  double b0, b1, b2;
  if (painted)
  {
    b0 = (double)((mat >> 16) & 255u) / 255.0;
    b1 = (double)((mat >> 8) & 255u) / 255.0;
    b2 = (double)(mat & 255u) / 255.0;
  }
  else
  {
    const uint32_t pi = (mat < 3u) ? mat : 3u;
    b0 = pal12[pi * 3u];
    b1 = pal12[pi * 3u + 1u];
    b2 = pal12[pi * 3u + 2u];
  }
  if (mat == 0u)
  {
    double       ip0, ip1;
    double       fu = modf(u * 22.0, &ip0), fv = modf(v * 30.0, &ip1);
    if (fu < 0.0)
    {
      fu += 1.0;
    }
    if (fv < 0.0)
    {
      fv += 1.0;
    }
    const double g0 = fabs(fu - 0.5), g1 = fabs(fv - 0.5);
    const double gm = (g0 > g1) ? g0 : g1;
    double       st = (gm - 0.36) * 10.0;
    st = (st < 0.0) ? 0.0 : ((st > 1.0) ? 1.0 : st);
    const double att = 1.0 - 0.5 * (st * st * (3.0 - 2.0 * st));
    b0 *= att;
    b1 *= att;
    b2 *= att;
  }
  double c0, c1, c2;
  if (mat == 3u || (mat & (1u << 29)) != 0u)
  {
    const double cf = 0.75 + 0.25 * lam;
    c0 = b0 * cf;
    c1 = b1 * cf;
    c2 = b2 * cf;
  }
  else
  {
    const double base_sh = painted ? 0.3 : 0.55;
    const double shine = (mat == 1u) ? 0.12 : (woven ? 0.0 : (twill ? 0.9 : base_sh));
    const double df = 0.10 + 0.85 * lam + fil, sp = spec * shine;
    const double rf = rim * (woven ? 0.15 : (hard ? 0.3 : 0.8));
    c0 = b0 * df + sp + rf * 0.55;
    c1 = b1 * df + sp + rf * 0.75;
    c2 = b2 * df + sp + rf * 1.0;
  }
  /* Held to 0..1 ahead of the casts, a colour that is none (a NaN normal's, a NaN uv's) black. */
  c0 = (c0 > 0.0) ? ((c0 < 1.0) ? c0 : 1.0) : 0.0;
  c1 = (c1 > 0.0) ? ((c1 < 1.0) ? c1 : 1.0) : 0.0;
  c2 = (c2 > 0.0) ? ((c2 < 1.0) ? c2 : 1.0) : 0.0;
  rgba4[0] = (uint8_t)(c0 * 255.0 + 0.5);
  rgba4[1] = (uint8_t)(c1 * 255.0 + 0.5);
  rgba4[2] = (uint8_t)(c2 * 255.0 + 0.5);
  rgba4[3] = twill ? (uint8_t)(((nx > 0.0) ? 0 : 128) + (hard ? 64 : 0)) : (hard ? 224u : 255u);
}

static void rf_resolve_pixel(size_t pix, int ns, const double *restrict rw, int nverts,
                             const int32_t *restrict idx, const uint32_t *restrict materials,
                             const double *restrict uv, const double *restrict vbuf,
                             const float *restrict obuf, const int32_t *restrict tbuf,
                             const float *restrict bbuf, const double *restrict key3,
                             const double *restrict fill3, const double *restrict half3,
                             const double *restrict pal12, double *restrict out_depth,
                             uint8_t *restrict out_rgba)
{
  const size_t base = pix * (size_t)ns;
  if (ns == 16)
  {
    int32_t all_neg = -1;
    for (int s = 0; s < 16; s++)
    {
      all_neg &= tbuf[base + (size_t)s];
    }
    if (all_neg < 0)
    {
      out_depth[pix] = 0.0;
      memset(out_rgba + pix * 4u, 0, 4u);
      return;
    }
  }
  else if (tbuf[base] < 0)
  {
    out_depth[pix] = 0.0;
    memset(out_rgba + pix * 4u, 0, 4u);
    return;
  }
  int           any_hits = 0, best_s = -1;
  float         best_o = 0.0f, min_o = INFINITY;
  double        sum_r = 0.0, sum_g = 0.0, sum_b = 0.0, sum_w = 0.0;
  uint8_t       h_arr[16];
  const size_t  nv = (size_t)nverts;
  const double *vnx = vbuf + nv * 4u, *vny = vbuf + nv * 5u, *vnz = vbuf + nv * 6u;
  int32_t       prev_tid = -1;
  double        nxa = 0.0, nya = 0.0, nza = 0.0, nxb = 0.0, nyb = 0.0, nzb = 0.0;
  double        nxc = 0.0, nyc = 0.0, nzc = 0.0;
  double        ua = 0.0, va = 0.0, ub = 0.0, vb = 0.0, uc = 0.0, vc = 0.0;
  uint32_t      mat_a = 0u;

  for (int s = 0; s < ns; s++)
  {
    h_arr[s] = 255u;
    const size_t  si = base + (size_t)s;
    const int32_t tid = tbuf[si];
    if (tid < 0)
    {
      continue;
    }
    any_hits++;
    const float oo = obuf[si];
    if (oo > best_o)
    {
      best_o = oo;
      best_s = s;
    }
    if (oo < min_o)
    {
      min_o = oo;
    }
    if (tid != prev_tid)
    {
      const uint32_t raw = (uint32_t)tid;
      const int      swapped = (int)(raw & 1u);
      const size_t   to = (size_t)(raw >> 1u) * 3u;
      const int      ia = (int)idx[to];
      const int      ib = (int)idx[to + (swapped ? 2u : 1u)];
      const int      ic = (int)idx[to + (swapped ? 1u : 2u)];
      nxa = vnx[ia];
      nya = vny[ia];
      nza = vnz[ia];
      nxb = vnx[ib];
      nyb = vny[ib];
      nzb = vnz[ib];
      nxc = vnx[ic];
      nyc = vny[ic];
      nzc = vnz[ic];
      ua = uv[(size_t)ia * 2u];
      va = uv[(size_t)ia * 2u + 1u];
      ub = uv[(size_t)ib * 2u];
      vb = uv[(size_t)ib * 2u + 1u];
      uc = uv[(size_t)ic * 2u];
      vc = uv[(size_t)ic * 2u + 1u];
      mat_a = materials[ia];
      prev_tid = tid;
    }
    const double w0 = (double)bbuf[si * 2u], w1 = (double)bbuf[si * 2u + 1u];
    const double w2 = (1.0 - w0) - w1;
    const double nx = (w0 * nxa + w1 * nxb) + w2 * nxc;
    const double ny = (w0 * nya + w1 * nyb) + w2 * nyc;
    const double nz = (w0 * nza + w1 * nzb) + w2 * nzc;
    const double u = (w0 * ua + w1 * ub) + w2 * uc;
    const double v = (w0 * va + w1 * vb) + w2 * vc;
    uint8_t      rgba4[4];
    rf_shade_sample(nx, ny, nz, u, v, mat_a, key3, fill3, half3, pal12, rgba4);
    const double gw = (ns > 1) ? rw[s] : 1.0;
    const double cr = (double)rgba4[0] * (1.0 / 255.0);
    const double cg = (double)rgba4[1] * (1.0 / 255.0);
    const double cb = (double)rgba4[2] * (1.0 / 255.0);
    sum_r = rf_fma(cr * cr, gw, sum_r);
    sum_g = rf_fma(cg * cg, gw, sum_g);
    sum_b = rf_fma(cb * cb, gw, sum_b);
    sum_w += gw;
    h_arr[s] = rgba4[3];
  }

  if (any_hits == 0)
  {
    out_depth[pix] = 0.0;
    memset(out_rgba + pix * 4u, 0, 4u);
    return;
  }
  int         rep_s = best_s;
  const float cut = best_o * 0.96f;
  if (ns > 1 && !(min_o >= cut))
  {
    int   fg_hits = 0, bg_s = best_s;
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
    }
    if (fg_hits * 3 < any_hits && any_hits > fg_hits)
    {
      rep_s = bg_s;
    }
  }
  const uint8_t h_rep = h_arr[rep_s];
  const int     miss = (ns == 16) ? (16 - any_hits) : 0;
  const double  inv_w = 1.0 / ((sum_w > 1e-12) ? sum_w : 1e-12);
  out_depth[pix] = (double)obuf[base + (size_t)rep_s];
  out_rgba[pix * 4u] = (uint8_t)(sqrt(sum_r * inv_w) * 255.0 + 0.5);
  out_rgba[pix * 4u + 1u] = (uint8_t)(sqrt(sum_g * inv_w) * 255.0 + 0.5);
  out_rgba[pix * 4u + 2u] = (uint8_t)(sqrt(sum_b * inv_w) * 255.0 + 0.5);
  out_rgba[pix * 4u + 3u] = (h_rep >= 240u) ? (uint8_t)(255 - miss) : (uint8_t)((int)h_rep + miss);
}

/** Rasterize indexed lit mesh with 16x Super-RGSS FSAA matching `gpu_lit.LitRaster`. */
void rs_lit_mesh_fsaa(int nverts, const double *restrict pos, const double *restrict nrm,
                      const double *restrict uv, const uint32_t *restrict materials, int ntris,
                      const int32_t *restrict idx, const double *restrict m9,
                      const double *restrict centre, const double *restrict cam7,
                      uint32_t under_bit, int width, int height, int fsaa,
                      const double *restrict key3, const double *restrict fill3,
                      const double *restrict half3, const double *restrict pal12,
                      double *restrict vbuf, float *restrict zbuf, float *restrict obuf,
                      int32_t *restrict tbuf, float *restrict bbuf, double *restrict out_depth,
                      uint8_t *restrict out_rgba)
{
  if (width <= 0 || height <= 0)
  {
    return;
  }
  const int    ns = fsaa ? 16 : 1;
  const size_t npix = (size_t)width * (size_t)height;
  memset(out_depth, 0, npix * sizeof(double));
  memset(out_rgba, 0, npix * 4u);
  if (nverts <= 0 || ntris <= 0)
  {
    return;
  }
  rf_project_lit(nverts, pos, nrm, materials, m9, centre, cam7[0], cam7[1], cam7[2], cam7[3],
                 cam7[4], under_bit, cam7[5], vbuf);

  const size_t  nv = (size_t)nverts;
  const double *vx = vbuf, *vy = vx + nv, *vw = vy + nv, *vuw = vw + nv;
  double        bmin_x = INFINITY, bmax_x = -INFINITY, bmin_y = INFINITY, bmax_y = -INFINITY;
  for (size_t i = 0u; i < nv; i++)
  {
    if (vw[i] > 0.0)
    {
      const double x = vx[i], y = vy[i];
      bmin_x = (x < bmin_x) ? x : bmin_x;
      bmax_x = (x > bmax_x) ? x : bmax_x;
      bmin_y = (y < bmin_y) ? y : bmin_y;
      bmax_y = (y > bmax_y) ? y : bmax_y;
    }
  }
  const double pad = fsaa ? 0.46875 : 0.0;
  const double w_lim = (double)(width - 1), h_lim = (double)(height - 1);
  if (!(bmax_x + pad >= 0.0 && bmin_x - pad <= w_lim && bmax_y + pad >= 0.0 && bmin_y - pad <= h_lim))
  {
    return;
  }
  const int bx0 = (bmin_x - pad <= 0.0) ? 0 : (int)ceil(bmin_x - pad);
  const int bx1 = (bmax_x + pad >= w_lim) ? (width - 1) : (int)floor(bmax_x + pad);
  const int by0 = (bmin_y - pad <= 0.0) ? 0 : (int)ceil(bmin_y - pad);
  const int by1 = (bmax_y + pad >= h_lim) ? (height - 1) : (int)floor(bmax_y + pad);
  if (bx0 > bx1 || by0 > by1)
  {
    return;
  }
  const size_t span_sub = (size_t)(bx1 - bx0 + 1) * (size_t)ns;
  for (int py = by0; py <= by1; py++)
  {
    const size_t off = ((size_t)py * (size_t)width + (size_t)bx0) * (size_t)ns;
    memset(zbuf + off, 0, span_sub * sizeof(float));
    memset(tbuf + off, 0xFF, span_sub * sizeof(int32_t));
  }
  for (int t = 0; t < ntris; t++)
  {
    if ((uint32_t)t >= 0x40000000u)
    {
      break;
    }
    const size_t to = (size_t)t * 3u;
    const int    ia = (int)idx[to], ib = (int)idx[to + 1u], ic = (int)idx[to + 2u];
    if (ia < 0 || ia >= nverts || ib < 0 || ib >= nverts || ic < 0 || ic >= nverts)
    {
      continue;
    }
    if (vw[ia] == 0.0 || vw[ib] == 0.0 || vw[ic] == 0.0)
    {
      continue;
    }
    const double va[4] = {vx[ia], vy[ia], vw[ia], vuw[ia]};
    const double vb[4] = {vx[ib], vy[ib], vw[ib], vuw[ib]};
    const double vc[4] = {vx[ic], vy[ic], vw[ic], vuw[ic]};
    const double area = (vb[0] - va[0]) * (vc[1] - va[1]) - (vb[1] - va[1]) * (vc[0] - va[0]);
    if (!isfinite(area) || area == 0.0)
    {
      continue;
    }
    const uint32_t ut = (uint32_t)t;
    if (area < 0.0)
    {
      rf_scan_tri((int)((ut << 1u) | 1u), va, vc, vb, -area, width, height, fsaa, zbuf, obuf, tbuf,
                  bbuf);
    }
    else
    {
      rf_scan_tri((int)(ut << 1u), va, vb, vc, area, width, height, fsaa, zbuf, obuf, tbuf, bbuf);
    }
  }

  for (int py = by0; py <= by1; py++)
  {
    const size_t row = (size_t)py * (size_t)width;
    for (int px = bx0; px <= bx1; px++)
    {
      rf_resolve_pixel(row + (size_t)px, ns, RS_ROOK_W, nverts, idx, materials, uv, vbuf, obuf,
                       tbuf, bbuf, key3, fill3, half3, pal12, out_depth, out_rgba);
    }
  }
}
