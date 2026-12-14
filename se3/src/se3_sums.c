/** se3_sums.c - the points' sums about their centroid, fitted or under friction: no branch */
#include "se3_bits.h"

/** A pass's sums, a row of lanes each: a lane takes every sixteenth point, so a target's vector
    adds them as any other's does and the sums are the same bits on each. */
enum { W, X, Y, Z, SPREAD, SX, SY, SZ, COST, FIRST };
enum { TX = SE3_SECOND, TY, TZ, MOMENTS };
/** What the first pass keeps a point for the second, a plane each. */
enum { MX, MY, MZ, WE, KEPT };
/** And under friction the block's anchors beside them, a lane each. */
enum { AX = KEPT, AY, AZ, LAID };

/** The lanes' sum, by halves: each half onto the other, a vector's add at a time. */
static inline se3_real_t tree(const se3_real_t lane[SE3_LANES])
{
  se3_real_t eight[8];
  se3_real_t four[4];

  for (size_t i = 0U; i < 8U; i++)
  {
    eight[i] = lane[i] + lane[i + 8U];
  }
  for (size_t i = 0U; i < 4U; i++)
  {
    four[i] = eight[i] + eight[i + 4U];
  }
  return (four[0] + four[2]) + (four[1] + four[3]);
}

/** The passes' lanes summed into `sums`, about the centroid (cx, cy, cz) of the weights' sum. */
static inline void told(se3_real_t first[FIRST][SE3_LANES], se3_real_t moment[MOMENTS][SE3_LANES],
                        se3_real_t weight, se3_real_t cx, se3_real_t cy, se3_real_t cz,
                        se3_sums_t *sums)
{
  sums->weight = weight;
  sums->spread = tree(first[SPREAD]);
  sums->centre[0] = cx;
  sums->centre[1] = cy;
  sums->centre[2] = cz;
  for (size_t n = 0U; n < (size_t)SE3_SECOND; n++)
  {
    sums->second[n] = tree(moment[n]);
  }
  for (size_t n = 0U; n < 3U; n++)
  {
    sums->turn[n] = tree(moment[(size_t)TX + n]);
    sums->shift[n] = tree(first[(size_t)SX + n]);
  }
  sums->cost = HALF * tree(first[COST]);
}

SE3_STREAMING static inline void zero_lanes(size_t rows, se3_real_t (*dst)[SE3_LANES])
{
  for (size_t n = 0U; n < rows; n++)
  {
    for (size_t k = 0U; k < SE3_LANES; k++)
    {
      dst[n][k] = ZERO;
    }
  }
}

SE3_STREAMING static inline void copy_lanes(size_t rows, se3_real_t (*dst)[SE3_LANES],
                                            const se3_real_t (*src)[SE3_LANES])
{
  for (size_t n = 0U; n < rows; n++)
  {
    for (size_t k = 0U; k < SE3_LANES; k++)
    {
      dst[n][k] = src[n][k];
    }
  }
}

SE3_STREAMING static inline void summed_store(se3_real_t *kept, size_t stride, size_t base,
                                              const se3_real_t lane[KEPT][SE3_LANES])
{
  for (size_t n = 0U; n < (size_t)KEPT; n++)
  {
    se3_real_t *restrict dst = &kept[(n * stride) + base];

    for (size_t k = 0U; k < SE3_LANES; k++)
    {
      dst[k] = lane[n][k];
    }
  }
}

SE3_STREAMING static inline void summed_pass1(se3_real_t *planes, size_t stride, se3_real_t soft,
                                              const se3_real_t *px, const se3_real_t *py,
                                              const se3_real_t *pz, const se3_real_t r[9],
                                              const se3_real_t t[3],
                                              se3_real_t first[FIRST][SE3_LANES])
{
  const se3_real_t *restrict gx = &planes[SE3_GX * stride];
  const se3_real_t *restrict gy = &planes[SE3_GY * stride];
  const se3_real_t *restrict gz = &planes[SE3_GZ * stride];
  const se3_real_t *restrict pw = &planes[SE3_W * stride];
  se3_real_t *restrict       kept = &planes[SE3_MX * stride];
  _Alignas(64) se3_real_t    lane[KEPT][SE3_LANES];

  /* the weights as the misses leave them, the centroid, and what no centroid enters; a point
     past the last weighs zero. Each point's miss and weight go to their planes a block at a
     time so at power-of-two strides the seven input planes fit an 8-way L1D set */
  for (size_t base = 0U; base < stride; base += SE3_LANES)
  {
    for (size_t k = 0U; k < SE3_LANES; k++)
    {
      const size_t     i = base + k;
      const se3_real_t x = px[i];
      const se3_real_t y = py[i];
      const se3_real_t z = pz[i];
      const se3_real_t mx = ((((r[0] * x) + (r[1] * y)) + (r[2] * z)) + t[0]) - gx[i];
      const se3_real_t my = ((((r[3] * x) + (r[4] * y)) + (r[5] * z)) + t[1]) - gy[i];
      const se3_real_t mz = ((((r[6] * x) + (r[7] * y)) + (r[8] * z)) + t[2]) - gz[i];
      const se3_real_t m2 = ((mx * mx) + (my * my)) + (mz * mz);
      const se3_real_t w = over(pw[i]) / (ONE + (m2 * soft));

      first[W][k] += w;
      first[X][k] += w * x;
      first[Y][k] += w * y;
      first[Z][k] += w * z;
      first[SPREAD][k] += w * (((x * x) + (y * y)) + (z * z));
      first[SX][k] += w * mx;
      first[SY][k] += w * my;
      first[SZ][k] += w * mz;
      first[COST][k] += w * m2;
      lane[MX][k] = mx;
      lane[MY][k] = my;
      lane[MZ][k] = mz;
      lane[WE][k] = w;
    }
    summed_store(kept, stride, base, lane);
  }
}

SE3_STREAMING static inline void summed_moments(const se3_real_t *planes, size_t stride,
                                                const se3_real_t *px, const se3_real_t *py,
                                                const se3_real_t *pz, const se3_real_t r[9],
                                                se3_real_t cx, se3_real_t cy, se3_real_t cz,
                                                se3_real_t moment[MOMENTS][SE3_LANES])
{
  const se3_real_t *restrict kmx = &planes[(SE3_MX + (size_t)MX) * stride];
  const se3_real_t *restrict kmy = &planes[(SE3_MX + (size_t)MY) * stride];
  const se3_real_t *restrict kmz = &planes[(SE3_MX + (size_t)MZ) * stride];
  const se3_real_t *restrict kwe = &planes[(SE3_MX + (size_t)WE) * stride];

  for (size_t base = 0U; base < stride; base += SE3_LANES)
  {
    for (size_t k = 0U; k < SE3_LANES; k++)
    {
      const size_t     i = base + k;
      const se3_real_t mx = kmx[i];
      const se3_real_t my = kmy[i];
      const se3_real_t mz = kmz[i];
      const se3_real_t w = kwe[i];
      const se3_real_t lx = px[i] - cx;
      const se3_real_t ly = py[i] - cy;
      const se3_real_t lz = pz[i] - cz;
      const se3_real_t dx = ((r[0] * lx) + (r[1] * ly)) + (r[2] * lz);
      const se3_real_t dy = ((r[3] * lx) + (r[4] * ly)) + (r[5] * lz);
      const se3_real_t dz = ((r[6] * lx) + (r[7] * ly)) + (r[8] * lz);
      const se3_real_t wx = w * dx;
      const se3_real_t wy = w * dy;
      const se3_real_t wz = w * dz;

      moment[SE3_XX][k] += wx * dx;
      moment[SE3_XY][k] += wx * dy;
      moment[SE3_XZ][k] += wx * dz;
      moment[SE3_YY][k] += wy * dy;
      moment[SE3_YZ][k] += wy * dz;
      moment[SE3_ZZ][k] += wz * dz;
      moment[TX][k] += (wy * mz) - (wz * my);
      moment[TY][k] += (wz * mx) - (wx * mz);
      moment[TZ][k] += (wx * my) - (wy * mx);
    }
  }
}

SE3_STREAMING void se3_summed(se3_real_t *planes, size_t stride, se3_real_t soft,
                              const se3_real_t r[9], const se3_real_t t[3], se3_sums_t *sums)
{
  const se3_real_t *restrict px = &planes[SE3_PX * stride];
  const se3_real_t *restrict py = &planes[SE3_PY * stride];
  const se3_real_t *restrict pz = &planes[SE3_PZ * stride];
  _Alignas(64) se3_real_t    first[FIRST][SE3_LANES];
  _Alignas(64) se3_real_t    moment[MOMENTS][SE3_LANES];

  zero_lanes(FIRST, first);
  zero_lanes(MOMENTS, moment);
  summed_pass1(planes, stride, soft, px, py, pz, r, t, first);

  const se3_real_t weight = tree(first[W]);
  const se3_real_t inverse = weight / ((weight * weight) + SE3_TINY);
  const se3_real_t cx = tree(first[X]) * inverse;
  const se3_real_t cy = tree(first[Y]) * inverse;
  const se3_real_t cz = tree(first[Z]) * inverse;

  /* the moments about it: each lever the turn of a point less the centroid, never a place in
     the world */
  summed_moments(planes, stride, px, py, pz, r, cx, cy, cz, moment);
  told(first, moment, weight, cx, cy, cz, sums);
}

typedef struct
{
  se3_real_t r[9];
  se3_real_t t[3];
  se3_real_t s[9];
  se3_real_t v[3];
  se3_real_t firm;
  se3_real_t yield;
  se3_real_t drag;
  se3_real_t slide;
  se3_real_t fall;
  se3_real_t fade;
} bristled_cfg_t;

SE3_STREAMING static inline void bristled_init(const se3_friction_t *friction,
                                               const se3_real_t r[9], const se3_real_t t[3],
                                               bristled_cfg_t *cfg)
{
  for (size_t i = 0U; i < 9U; i++)
  {
    cfg->r[i] = r[i];
    cfg->s[i] = friction->spun[i];
  }
  for (size_t i = 0U; i < 3U; i++)
  {
    cfg->t[i] = t[i];
    cfg->v[i] = friction->sped[i];
  }
  cfg->firm = over(friction->stiff) + SE3_TINY;
  cfg->yield = ONE / cfg->firm;
  cfg->drag = friction->drag;
  cfg->slide = friction->slide;
  cfg->fall = friction->rest - cfg->slide;
  cfg->fade = friction->fade;
}

SE3_STREAMING static inline void bristled_store(se3_real_t *planes, size_t stride, size_t base,
                                                const se3_real_t lane[LAID][SE3_LANES])
{
  se3_real_t *kept = &planes[SE3_MX * stride];
  se3_real_t *anchors = &planes[SE3_GX * stride];

  for (size_t n = 0U; n < (size_t)KEPT; n++)
  {
    se3_real_t *restrict dst = &kept[(n * stride) + base];

    for (size_t k = 0U; k < SE3_LANES; k++)
    {
      dst[k] = lane[n][k];
    }
  }
  for (size_t n = 0U; n < 3U; n++)
  {
    se3_real_t *restrict dst = &anchors[(n * stride) + base];

    for (size_t k = 0U; k < SE3_LANES; k++)
    {
      dst[k] = lane[(size_t)AX + n][k];
    }
  }
}

SE3_STREAMING static inline void bristled_block(const se3_real_t *planes, size_t stride, size_t base,
                                                const bristled_cfg_t *cfg, se3_word_t taken,
                                                se3_real_t sum[FIRST][SE3_LANES],
                                                se3_real_t lane[LAID][SE3_LANES])
{
  const se3_real_t *px = &planes[SE3_PX * stride];
  const se3_real_t *py = &planes[SE3_PY * stride];
  const se3_real_t *pz = &planes[SE3_PZ * stride];
  const se3_real_t *gx = &planes[SE3_GX * stride];
  const se3_real_t *gy = &planes[SE3_GY * stride];
  const se3_real_t *gz = &planes[SE3_GZ * stride];
  const se3_real_t *pw = &planes[SE3_W * stride];

  for (size_t k = 0U; k < SE3_LANES; k++)
  {
    const size_t     i = base + k;
    const se3_real_t x = px[i];
    const se3_real_t y = py[i];
    const se3_real_t z = pz[i];
    const se3_real_t load = over(pw[i]);
    const se3_real_t gxi = gx[i];
    const se3_real_t gyi = gy[i];
    const se3_real_t gzi = gz[i];
    const se3_real_t qx = (((cfg->r[0] * x) + (cfg->r[1] * y)) + (cfg->r[2] * z)) + cfg->t[0];
    const se3_real_t qy = (((cfg->r[3] * x) + (cfg->r[4] * y)) + (cfg->r[5] * z)) + cfg->t[1];
    const se3_real_t qz = (((cfg->r[6] * x) + (cfg->r[7] * y)) + (cfg->r[8] * z)) + cfg->t[2];
    const se3_real_t mx = qx - gxi;
    const se3_real_t my = qy - gyi;
    const se3_real_t mz = qz - gzi;
    const se3_real_t ux = (((cfg->s[0] * x) + (cfg->s[1] * y)) + (cfg->s[2] * z)) + cfg->v[0];
    const se3_real_t uy = (((cfg->s[3] * x) + (cfg->s[4] * y)) + (cfg->s[5] * z)) + cfg->v[1];
    const se3_real_t uz = (((cfg->s[6] * x) + (cfg->s[7] * y)) + (cfg->s[8] * z)) + cfg->v[2];
    const se3_real_t m2 = ((mx * mx) + (my * my)) + (mz * mz);
    const se3_real_t u2 = ((ux * ux) + (uy * uy)) + (uz * uz);
    const se3_real_t held = share(load, u2, m2, cfg->slide, cfg->fall, cfg->fade, cfg->yield);
    const se3_real_t spring = cfg->firm * held;
    const se3_real_t damp = pick(under(ZERO - load), ZERO, cfg->drag);
    const se3_real_t w = spring + damp;
    const se3_real_t fx = (spring * mx) + (damp * ux);
    const se3_real_t fy = (spring * my) + (damp * uy);
    const se3_real_t fz = (spring * mz) + (damp * uz);

    sum[W][k] += w;
    sum[X][k] += w * x;
    sum[Y][k] += w * y;
    sum[Z][k] += w * z;
    sum[SPREAD][k] += w * (((x * x) + (y * y)) + (z * z));
    sum[SX][k] += fx;
    sum[SY][k] += fy;
    sum[SZ][k] += fz;
    sum[COST][k] += spring * m2;
    lane[MX][k] = fx;
    lane[MY][k] = fy;
    lane[MZ][k] = fz;
    lane[WE][k] = w;
    lane[AX][k] = pick(taken, gxi, qx - (held * mx));
    lane[AY][k] = pick(taken, gyi, qy - (held * my));
    lane[AZ][k] = pick(taken, gzi, qz - (held * mz));
  }
}

/** The friction's first pass over the planes, its sums into `first` - summed in lanes of its own,
    which no plane can be. Each point's bristle: its stiffness as its miss and speed leave it,
    its pull that on the miss and the drag on the speed; a point with no load weighs nothing and
    pulls nothing. The pull and the stiffness go to their planes a block at a time, as the fit's
    miss and weight, and with them the block's anchors. `taken` all ones, an anchor goes to
    q - share (q - g): the share one, the anchor's own bits; under one, the anchor the reach
    behind its point; none, the point's place. `taken` none, to its own. */
SE3_STREAMING static inline void bristled(se3_real_t *planes, size_t stride,
                                          const se3_friction_t *restrict friction,
                                          const se3_real_t r[9], const se3_real_t t[3],
                                          se3_word_t taken, se3_real_t first[FIRST][SE3_LANES])
{
  bristled_cfg_t cfg;
  _Alignas(64) se3_real_t sum[FIRST][SE3_LANES];
  _Alignas(64) se3_real_t lane[LAID][SE3_LANES];

  bristled_init(friction, r, t, &cfg);
  zero_lanes(FIRST, sum);
  for (size_t base = 0U; base < stride; base += SE3_LANES)
  {
    bristled_block(planes, stride, base, &cfg, taken, sum, lane);
    bristled_store(planes, stride, base, lane);
  }
  copy_lanes(FIRST, first, sum);
}

SE3_STREAMING static inline void rubbed_moments(const se3_real_t *planes, size_t stride,
                                                const se3_real_t r[9], se3_real_t cx,
                                                se3_real_t cy, se3_real_t cz,
                                                se3_real_t moment[MOMENTS][SE3_LANES])
{
  const se3_real_t *restrict px = &planes[SE3_PX * stride];
  const se3_real_t *restrict py = &planes[SE3_PY * stride];
  const se3_real_t *restrict pz = &planes[SE3_PZ * stride];
  const se3_real_t *restrict kmx = &planes[(SE3_MX + (size_t)MX) * stride];
  const se3_real_t *restrict kmy = &planes[(SE3_MX + (size_t)MY) * stride];
  const se3_real_t *restrict kmz = &planes[(SE3_MX + (size_t)MZ) * stride];
  const se3_real_t *restrict kwe = &planes[(SE3_MX + (size_t)WE) * stride];

  for (size_t base = 0U; base < stride; base += SE3_LANES)
  {
    for (size_t k = 0U; k < SE3_LANES; k++)
    {
      const size_t     i = base + k;
      const se3_real_t fx = kmx[i];
      const se3_real_t fy = kmy[i];
      const se3_real_t fz = kmz[i];
      const se3_real_t w = kwe[i];
      const se3_real_t lx = px[i] - cx;
      const se3_real_t ly = py[i] - cy;
      const se3_real_t lz = pz[i] - cz;
      const se3_real_t dx = ((r[0] * lx) + (r[1] * ly)) + (r[2] * lz);
      const se3_real_t dy = ((r[3] * lx) + (r[4] * ly)) + (r[5] * lz);
      const se3_real_t dz = ((r[6] * lx) + (r[7] * ly)) + (r[8] * lz);
      const se3_real_t wx = w * dx;
      const se3_real_t wy = w * dy;
      const se3_real_t wz = w * dz;

      moment[SE3_XX][k] += wx * dx;
      moment[SE3_XY][k] += wx * dy;
      moment[SE3_XZ][k] += wx * dz;
      moment[SE3_YY][k] += wy * dy;
      moment[SE3_YZ][k] += wy * dz;
      moment[SE3_ZZ][k] += wz * dz;
      moment[TX][k] += (dy * fz) - (dz * fy);
      moment[TY][k] += (dz * fx) - (dx * fz);
      moment[TZ][k] += (dx * fy) - (dy * fx);
    }
  }
}

SE3_STREAMING void se3_rubbed(se3_real_t *planes, size_t stride, const se3_friction_t *friction,
                              const se3_real_t r[9], const se3_real_t t[3], unsigned take,
                              se3_sums_t *sums)
{
  _Alignas(64) se3_real_t first[FIRST][SE3_LANES];
  _Alignas(64) se3_real_t moment[MOMENTS][SE3_LANES];

  zero_lanes(MOMENTS, moment);
  bristled(planes, stride, friction, r, t, (se3_word_t)0 - ((se3_word_t)take & 1U), first);
  const se3_real_t weight = tree(first[W]);
  const se3_real_t inverse = weight / ((weight * weight) + SE3_TINY);
  const se3_real_t cx = tree(first[X]) * inverse;
  const se3_real_t cy = tree(first[Y]) * inverse;
  const se3_real_t cz = tree(first[Z]) * inverse;

  /* the moments about the centroid of the stiffnesses, the torque each lever's on its pull */
  rubbed_moments(planes, stride, r, cx, cy, cz, moment);
  told(first, moment, weight, cx, cy, cz, sums);
}

SE3_STREAMING void se3_anchored(se3_real_t *planes, size_t stride, const se3_friction_t *friction,
                                const se3_real_t r[9], const se3_real_t t[3])
{
  se3_real_t first[FIRST][SE3_LANES];

  bristled(planes, stride, friction, r, t, (se3_word_t)0 - (se3_word_t)1U, first);
}
