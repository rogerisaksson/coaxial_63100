/** identify_stance.c - a stance leg's drives' rows: where a sole alone bears the robot, what the floor turns a drive by. */
#include "identify_lanes.h"

int id_stood(int n, int stride, const double *restrict ys, int every, int span, int touch_at, int nskin,
             const int8_t *restrict sole, int load_at, double touch_n, int q_at, int nj, const double *restrict lo,
             const double *restrict hi, double margin, int ndrv, const int8_t *restrict side,
             const uint8_t *restrict limb, const uint8_t *restrict hit, uint8_t *restrict out);
int id_under(int n, int nh, int cols, const double *restrict got, int nb, const double *restrict xpos,
             const double *restrict xmat, const double *restrict axis, const double *restrict anchor, int ndrv,
             const int32_t *restrict hinge, const uint8_t *restrict only, double *restrict out);

/** 1 where anything but side `own`'s sole is touched in the edge array `row`, or that sole bears under `touch_n`. */
static unsigned int stance_off(const double *restrict row, int touch_at, int nskin, const int8_t *restrict sole,
                               int load_at, double touch_n, int own)
{
  unsigned int off = (row[load_at + own] < touch_n) ? 1U : 0U;

  for (int k = 0; k < nskin; k++)
  {
    const double *restrict f = &row[touch_at + (3 * k)];
    const unsigned int     touched = ((f[0] != 0.0) ? 1U : 0U) | ((f[1] != 0.0) ? 1U : 0U) | ((f[2] != 0.0) ? 1U : 0U);
    const unsigned int     other = ((int)sole[k] != own) ? 1U : 0U;

    off |= touched & other;
  }
  return off;
}

/** 1 where a joint of the limb `limb` (nj) stands within `margin` of a stop in the edge array `row`. */
static unsigned int stance_near(const double *restrict row, int q_at, int nj, const double *restrict lo,
                                const double *restrict hi, double margin, const uint8_t *restrict limb)
{
  unsigned int near = 0U;

  for (int j = 0; j < nj; j++)
  {
    const double       q = row[q_at + j];
    const unsigned int past = ((q < (lo[j] + margin)) ? 1U : 0U) | ((q > (hi[j] - margin)) ? 1U : 0U);

    near |= past & ((limb[j] != 0U) ? 1U : 0U);
  }
  return near;
}

/** 1 where drive `d` of `ndrv` overlaps the robot's own body in any of the rows `from` to `to` of `hit`. */
static unsigned int stance_hit(const uint8_t *restrict hit, int ndrv, int d, int from, int to)
{
  unsigned int any = 0U;

  for (int t = from; t < to; t++)
  {
    any |= (hit[((size_t)t * (size_t)ndrv) + (size_t)d] != 0U) ? 1U : 0U;
  }
  return any;
}

/** Whether the edge arrays' columns `touch_at`, `load_at` and `q_at` and their counts lie in a row of `stride`. */
static bool stance_sized(int stride, int touch_at, int nskin, int load_at, int q_at, int nj)
{
  const bool touched = (nskin >= 0) && (touch_at >= 0) && ((touch_at + (3 * nskin)) <= stride);
  const bool borne = (load_at >= 0) && ((load_at + 2) <= stride);

  return touched && borne && (nj >= 0) && (q_at >= 0) && ((q_at + nj) <= stride);
}

/** Each drive's stance mask `out` (samples, ndrv) over the edge arrays `ys` (n, stride), every `every`th: 1 where
    within `span` rows its side's sole (`side`, -1 none) bears `touch_n` and no skin but that sole's (`sole` a
    segment's side, -1 none) is touched, no row of `hit` (n, ndrv) says an overlap, and no joint of its `limb`
    (ndrv, nj) stands within `margin` of `lo` or `hi`. 0 done, -1 where its arguments hold no such arrays. */
int id_stood(int n, int stride, const double *restrict ys, int every, int span, int touch_at, int nskin,
             const int8_t *restrict sole, int load_at, double touch_n, int q_at, int nj, const double *restrict lo,
             const double *restrict hi, double margin, int ndrv, const int8_t *restrict side,
             const uint8_t *restrict limb, const uint8_t *restrict hit, uint8_t *restrict out)
{
  const bool held = (ys != NULL) && (sole != NULL) && (lo != NULL) && (hi != NULL) && (side != NULL)
                    && (limb != NULL) && (hit != NULL) && (out != NULL);
  const bool sized = (n >= 1) && (every >= 1) && (span >= 0) && (ndrv >= 1)
                     && stance_sized(stride, touch_at, nskin, load_at, q_at, nj);
  int        done = -1;

  if (held && sized)
  {
    size_t at_out = 0U;

    done = 0;
    for (int at = 0; at < (n - 1); at += every)
    {
      const int     from = (at > span) ? (at - span) : 0;
      const int     to = ((at + span + 1) < n) ? (at + span + 1) : n;
      const double *now = &ys[(size_t)at * (size_t)stride];
      unsigned int  off[3] = {0U, 0U, 1U};

      for (int t = from; t < to; t++)
      {
        const double *row = &ys[(size_t)t * (size_t)stride];

        off[0] |= stance_off(row, touch_at, nskin, sole, load_at, touch_n, 0);
        off[1] |= stance_off(row, touch_at, nskin, sole, load_at, touch_n, 1);
      }
      for (int d = 0; d < ndrv; d++)
      {
        /* a drive read on no sole takes the third's: never clear */
        const int          placed = (int)side[d] + 3;
        const unsigned int own = (unsigned int)placed % 3U;
        const unsigned int bad = off[own] | stance_hit(hit, ndrv, d, from, to)
                                 | stance_near(now, q_at, nj, lo, hi, margin, &limb[(size_t)d * (size_t)nj]);

        out[at_out + (size_t)d] = (uint8_t)(1U - bad);
      }
      at_out += (size_t)ndrv;
    }
  }
  return done;
}

/** One drive's row `to` (cols): the moment of the pelvis's rows `base` (6, cols) - turned by `r` (9) - about a point
    `arm` (3) from the pelvis, along `ax` (3). */
static void under_row(const double *restrict base, size_t wide, const double *restrict r, const double arm[3],
                      const double *restrict ax, double *restrict to)
{
  for (size_t c = 0U; c < wide; c++)
  {
    const double f[3] = {base[c], base[wide + c], base[(2U * wide) + c]};
    const double m[3] = {base[(3U * wide) + c], base[(4U * wide) + c], base[(5U * wide) + c]};
    const double about[3] = {
      (((r[0] * m[0]) + (r[1] * m[1])) + (r[2] * m[2])) + ((arm[1] * f[2]) - (arm[2] * f[1])),
      (((r[3] * m[0]) + (r[4] * m[1])) + (r[5] * m[2])) + ((arm[2] * f[0]) - (arm[0] * f[2])),
      (((r[6] * m[0]) + (r[7] * m[1])) + (r[8] * m[2])) + ((arm[0] * f[1]) - (arm[1] * f[0]))};

    to[c] = ((ax[0] * about[0]) + (ax[1] * about[1])) + (ax[2] * about[2]);
  }
}

/** What the floor's push turns each drive by, `out` (n, ndrv, cols), in the columns of the regressor's rows `got`
    (n, nh + 6, cols): the pelvis's rows' moment about a drive's hinge's anchor along its axis - `xpos` (n, nb, 3)
    and `xmat` (n, nb, 9) the links' frames, the pelvis's first, `axis` and `anchor` (n, nh, 3) the hinges'. A drive
    whose `hinge` is under 0, or whose `only` is 0, is left as it stands. 0 done, -1 where its arguments hold no
    such arrays. */
int id_under(int n, int nh, int cols, const double *restrict got, int nb, const double *restrict xpos,
             const double *restrict xmat, const double *restrict axis, const double *restrict anchor, int ndrv,
             const int32_t *restrict hinge, const uint8_t *restrict only, double *restrict out)
{
  const bool held = (got != NULL) && (xpos != NULL) && (xmat != NULL) && (axis != NULL) && (anchor != NULL)
                    && (hinge != NULL) && (only != NULL) && (out != NULL);
  const bool sized = (n >= 0) && (nh >= 0) && (cols >= 1) && (nb >= 1) && (ndrv >= 1);
  int        done = -1;

  if (held && sized)
  {
    const size_t wide = (size_t)cols;
    const size_t rows = (size_t)nh + 6U;

    done = 0;
    for (size_t at = 0U; at < ((size_t)n * (size_t)ndrv); at++)
    {
      const size_t s = at / (size_t)ndrv;
      const size_t d = at % (size_t)ndrv;
      const int    h = (int)hinge[d];

      if ((h >= 0) && (h < nh) && (only[d] != 0U))
      {
        const double *p = &xpos[s * (size_t)nb * 3U];
        const double *an = &anchor[((s * (size_t)nh) + (size_t)h) * 3U];
        const double  arm[3] = {p[0] - an[0], p[1] - an[1], p[2] - an[2]};

        under_row(&got[((s * rows) + (size_t)nh) * wide], wide, &xmat[s * (size_t)nb * 9U], arm,
                  &axis[((s * (size_t)nh) + (size_t)h) * 3U], &out[at * wide]);
      }
    }
  }
  return done;
}
