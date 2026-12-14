/** wbc_gmo_factor.h - the observer's split's factor kept as pushes join and leave (wbc_gmo.c). */
#ifndef WBC_GMO_FACTOR_H
#define WBC_GMO_FACTOR_H

#include "wbc_gmo.h"

/** The unknowns a row of `h` or `w` is summed for at once: one 64-byte cache line of doubles. */
#define WBC_GMO_LANES 8

/** Push `b` joined to the `n` pushing `at` (in the order they joined): `o->k`'s factor L of K = H over them
    grown a row by forward substitution, the rows before it as they were, its new diagonal's square no less
    than `least`; n + 1. */
int wbc_gmo_joined(wbc_gmo_t *restrict o, int *restrict at, int n, int b, double least);

/** The push at `p` among the `n` pushing `at` left: L's row taken out, its columns from `p` turned back
    lower-triangular by Givens rotations; n - 1. */
int wbc_gmo_left(wbc_gmo_t *restrict o, int *restrict at, int n, int p);

/** Solve `L L^T x = b` from row `from` using symmetric `o->k` (lower `L` + mirrored upper `L^T`),
    reusing `y[0..from-1]` (`L^-1 b`) and streaming contiguous rows in both passes. */
void wbc_gmo_solve(int n, const wbc_gmo_t *restrict o, const double *restrict b, int from,
                   double *restrict y, double *restrict x);

/** Accumulate one or two upper-triangle rows `x` (and `x + 1` when `c1 != NULL`) of `o->h`. */
void wbc_gmo_added(wbc_gmo_t *restrict o, int x, int m, int weighed, const double *restrict c0,
                   const double *restrict c1);

/** Build symmetric normal matrix `o->h` from `o->ag`, add `o->eps * top` on the diagonal, return `top`. */
double wbc_gmo_gram(wbc_gmo_t *restrict o, int m, int weighed, const double *restrict wrow);

/** Register-blocked `w = g - H[:, on] * f[on]` across `WBC_GMO_LANES` columns at once. */
void wbc_gmo_lessened(wbc_gmo_t *restrict o, int m, int pushing, const int *restrict on,
                      const double *restrict g, const double *restrict f);

/** Rotate 3-vector `v` by 3x3 matrix `r` into `out`. */
static inline void wbc_gmo_turned(const double r[9], const double v[3], double out[3])
{
  for (int i = 0; i < 3; i++)
  {
    out[i] = (r[3 * i] * v[0]) + (r[(3 * i) + 1] * v[1]) + (r[(3 * i) + 2] * v[2]);
  }
}

/** Dot product of 3-vectors `a` and `b`. */
static inline double wbc_gmo_dot(const double a[3], const double b[3])
{
  return (a[0] * b[0]) + (a[1] * b[1]) + (a[2] * b[2]);
}

/** Cross product `a x b` into `out`. */
static inline void wbc_gmo_cross3(const double a[3], const double b[3], double out[3])
{
  out[0] = (a[1] * b[2]) - (a[2] * b[1]);
  out[1] = (a[2] * b[0]) - (a[0] * b[2]);
  out[2] = (a[0] * b[1]) - (a[1] * b[0]);
}

/** Clamp `x` to `[0, 1]`. */
static inline double wbc_gmo_clip01(double x)
{
  return (x < 0.0) ? 0.0 : ((x > 1.0) ? 1.0 : x);
}

/** Build Jacobian columns of `J'`, prior point expectations, capsule touches, and active scope. */
void wbc_gmo_columns(wbc_gmo_t *restrict o, const double *restrict q,
                     double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3]);

/** Sum manifold normal forces from solved point edge pushes. */
void wbc_gmo_shared(wbc_gmo_t *restrict o, const double dirs[WBC_GMO_POINTS][WBC_GMO_EDGES][3]);

#endif
