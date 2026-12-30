/** wbc_afford.c - what the robot's things afford it, told anew as a look moves them (wbc_afford.h):
    furniture_boxes._near and affordance.clear over a look's rows, numpy's arithmetic operation for operation (wbc_np.h),
    the robot's own for each product (wbc_fixed.h), the robot's hypot (wbc_libm.h). Portable C11, the host's alone. */
#include "wbc_afford.h"
#include "wbc_libm.h"
#include "wbc_np.h"

#include <math.h>

/** The robot's hypot of one pair, as its libm's arrays tell each (libm.hypot). */
static double hyp(double x, double y)
{
  double o = 0.0;

  wbc_libm_hypot(&x, &y, &o, 1);
  return o;
}

/** Whether row `i` of `now` holds other numbers than `was`'s, or its word was told changed (`told`): numpy's `!=`, a
    nan never its own. */
static int moved_of(int i, const double *c_now, const double *h_now, const double *R_now, const double *c_was,
                    const double *h_was, const double *R_was, const uint8_t *told)
{
  int moved = (told[i] != 0U) ? 1 : 0;

  for (int j = 0; j < 3; j++)
  {
    if ((c_now[(3 * i) + j] != c_was[(3 * i) + j]) || (h_now[(3 * i) + j] != h_was[(3 * i) + j]))
    {
      moved = 1;
    }
  }
  for (int j = 0; j < 9; j++)
  {
    if (R_now[(9 * i) + j] != R_was[(9 * i) + j])
    {
      moved = 1;
    }
  }
  return moved;
}

/** Whether row `i`'s circle and the moved row `m`'s lie within `cell` m of each other on the floor, one look's rows
    `c`, `h` (centres, half sizes): their centres' gap against their radii, numpy's sum in its order. */
static int beside(int i, int m, const double *c, const double *h, double cell, double root2)
{
  const double gap = hyp(c[3 * i] - c[3 * m], c[(3 * i) + 2] - c[(3 * m) + 2]);

  return (gap <= hyp(h[3 * i], h[(3 * i) + 2]) + (root2 * hyp(h[3 * m], h[(3 * m) + 2])) + cell + 1e-9) ? 1 : 0;
}

#define AFFORD_BUF 256

/** The rows beside a moved one, a pair at a time: the look's rows too many to batch. */
static void beside_paired(int n, const double *c_now, const double *h_now, const double *c_was, const double *h_was,
                          double cell, double root2, uint8_t *near)
{
  for (int i = 0; i < n; i++)
  {
    for (int m = 0; (m < n) && (near[i] == 0U); m++)
    {
      if (((near[m] & 1U) != 0U)
          && ((beside(i, m, c_now, h_now, cell, root2) != 0) || (beside(i, m, c_was, h_was, cell, root2) != 0)))
      {
        near[i] = 2U;
      }
    }
  }
}

static void near_check(int nm, const int mv[AFFORD_BUF], const double *c_now, const double *c_was,
                       const double *r_all, int n, double cell, double root2, int i, uint8_t *near,
                       double hx[2 * AFFORD_BUF], double hz[2 * AFFORD_BUF], double gaps[2 * AFFORD_BUF])
{
  const double cnx = c_now[3 * i];
  const double cnz = c_now[(3 * i) + 2];
  const double rni = r_all[i];
  const double cwx = c_was[3 * i];
  const double cwz = c_was[(3 * i) + 2];
  const double rwi = r_all[n + i];

  for (int k = 0; k < nm; k++)
  {
    const int m = mv[k];

    hx[k] = cnx - c_now[3 * m];
    hz[k] = cnz - c_now[(3 * m) + 2];
    hx[nm + k] = cwx - c_was[3 * m];
    hz[nm + k] = cwz - c_was[(3 * m) + 2];
  }
  wbc_libm_hypot(hx, hz, gaps, 2 * nm);
  for (int k = 0; k < nm; k++)
  {
    const int m = mv[k];

    if ((gaps[k] <= (rni + (root2 * r_all[m]) + cell + 1e-9))
        || (gaps[nm + k] <= (rwi + (root2 * r_all[n + m]) + cell + 1e-9)))
    {
      near[i] = 2U;
      break;
    }
  }
}

static void near_batched(int n, const double *c_now, const double *h_now, const double *c_was, const double *h_was,
                         double cell, double root2, uint8_t *near)
{
  /* a number that is no batch's: none, every loop empty */
  const int           count = ((n > 0) && (n <= AFFORD_BUF)) ? n : 0;
  _Alignas(64) double hx[2 * AFFORD_BUF];
  _Alignas(64) double hz[2 * AFFORD_BUF];
  _Alignas(64) double r_all[2 * AFFORD_BUF];
  _Alignas(64) double gaps[2 * AFFORD_BUF];
  int                 mv[AFFORD_BUF];
  int                 nm = 0;

  for (int i = 0; i < count; i++)
  {
    hx[i] = h_now[3 * i];
    hz[i] = h_now[(3 * i) + 2];
    hx[count + i] = h_was[3 * i];
    hz[count + i] = h_was[(3 * i) + 2];
    mv[nm] = i;
    nm += ((near[i] & 1U) != 0U) ? 1 : 0;
  }
  if (count > 0)
  {
    wbc_libm_hypot(hx, hz, r_all, 2 * count);
  }
  for (int i = 0; i < count; i++)
  {
    if (near[i] == 0U)
    {
      near_check(nm, mv, c_now, c_was, r_all, count, cell, root2, i, near, hx, hz, gaps);
    }
  }
}

int wbc_afford_near(int n, const double *c_now, const double *h_now, const double *R_now, const double *c_was,
                    const double *h_was, const double *R_was, const uint8_t *told, double cell, double root2,
                    uint8_t *near)
{
  int moved = 0;

  /* bit 0 a row moved, bit 1 a moved one beside it: the moved rows held apart while the rest are told */
  for (int i = 0; i < n; i++)
  {
    near[i] = (moved_of(i, c_now, h_now, R_now, c_was, h_was, R_was, told) != 0) ? 1U : 0U;
    moved += (int)near[i];
  }
  if ((moved > 0) && (n <= AFFORD_BUF))
  {
    near_batched(n, c_now, h_now, c_was, h_was, cell, root2, near);
    for (int i = 0; i < n; i++)
    {
      near[i] = (near[i] != 0U) ? 1U : 0U;
    }
  }
  else if (moved > 0)
  {
    beside_paired(n, c_now, h_now, c_was, h_was, cell, root2, near);
    for (int i = 0; i < n; i++)
    {
      near[i] = (near[i] != 0U) ? 1U : 0U;
    }
  }
  else
  {
    /* no row moved: none beside one */
  }
  return moved;
}

/** The rows of a look few enough to batch whose bottoms lie between `lo` and `hi`, of things `other` tells: each
    one's floor offset from the box's middle and its half sizes, their hypots a batch each, into `hy`; their count. */
static int candidates(int n, const double *centre, const double *half, const uint8_t *other, const double box[8],
                      double lo, double hi, double *hx, double *hz, double *hy, int *cand)
{
  int nc = 0;

  for (int i = 0; i < n; i++)
  {
    const double *c = &centre[3 * i];
    const double *h = &half[3 * i];
    const double  bottom = c[1] - h[1];

    if ((other[i] != 0U) && (bottom >= lo) && (bottom <= hi))
    {
      hx[nc] = c[0] - box[0];
      hz[nc] = c[2] - box[1];
      hx[AFFORD_BUF + nc] = h[0];
      hz[AFFORD_BUF + nc] = h[2];
      cand[nc] = i;
      nc++;
    }
  }
  if (nc > 0)
  {
    wbc_libm_hypot(hx, hz, hy, nc);
    wbc_libm_hypot(&hx[AFFORD_BUF], &hz[AFFORD_BUF], &hy[AFFORD_BUF], nc);
  }
  return nc;
}

static double overlap_area(const wbc_blas_t *l, wbc_view_t vq, wbc_view_t axes_t, const double box[8])
{
  double local[8];
  double side[2];

  wbc_matmul(l, vq, axes_t, local, 2, 1, 4, 2, 2);
  for (int d = 0; d < 2; d++)
  {
    double most = local[d];
    double least = local[d];

    for (int k = 1; k < 4; k++)
    {
      most = npmaximum(most, local[(2 * k) + d]);
      least = npminimum(least, local[(2 * k) + d]);
    }
    side[d] = npmaximum(npminimum(most, box[6 + d]) - npmaximum(least, -box[6 + d]), 0.0);
  }
  return side[0] * side[1];
}

double wbc_afford_clear(const wbc_blas_t *l, int n, const double *centre, const double *half, const double *R,
                        const uint8_t *other, const double box[8], double lo, double hi, double reach, double root2)
{
  static const double corners[4][2] = {{-1.0, -1.0}, {-1.0, 1.0}, {1.0, -1.0}, {1.0, 1.0}};
  const wbc_view_t    axes_t = {&box[2], 1, 2};
  pysum_t             covered = {0.0, 0.0, 0};
  _Alignas(64) double hx[2 * AFFORD_BUF];
  _Alignas(64) double hz[2 * AFFORD_BUF];
  _Alignas(64) double hy[2 * AFFORD_BUF];
  int                 cand[AFFORD_BUF];
  const int           nc = (n <= AFFORD_BUF) ? candidates(n, centre, half, other, box, lo, hi, hx, hz, hy, cand) : n;

  for (int idx = 0; idx < nc; idx++)
  {
    const int     i = (n <= AFFORD_BUF) ? cand[idx] : idx;
    const double *c = &centre[3 * i];
    const double *h = &half[3 * i];
    const double *r = &R[9 * i];
    const int     hit = ((n <= AFFORD_BUF)
                         ? (hy[idx] <= (reach + (root2 * hy[AFFORD_BUF + idx]) + 1e-9))
                         : ((other[i] != 0U) && ((c[1] - h[1]) >= lo) && ((c[1] - h[1]) <= hi)
                            && (hyp(c[0] - box[0], c[2] - box[1]) <= reach + (root2 * hyp(h[0], h[2])) + 1e-9)))
                        ? 1 : 0;

    if (hit != 0)
    {
      /* the thing's corners by its floor axes (its rotation's x and z, transposed), then along the box's */
      const double     oaxes[4] = {r[0], r[6], r[2], r[8]};
      double           a[8];
      double           p[8];
      double           q[8];
      const wbc_view_t va = {a, 2, 1};
      const wbc_view_t vo = {oaxes, 2, 1};
      const wbc_view_t vq = {q, 2, 1};

      for (int k = 0; k < 4; k++)
      {
        a[2 * k] = corners[k][0] * h[0];
        a[(2 * k) + 1] = corners[k][1] * h[2];
      }
      wbc_matmul(l, va, vo, p, 2, 1, 4, 2, 2);
      for (int k = 0; k < 4; k++)
      {
        q[2 * k] = (c[0] + p[2 * k]) - box[0];
        q[(2 * k) + 1] = (c[2] + p[(2 * k) + 1]) - box[1];
      }
      pysum_add(&covered, overlap_area(l, vq, axes_t, box));
    }
  }
  return (4.0 * box[6] * box[7]) - pysum_of(&covered);
}
