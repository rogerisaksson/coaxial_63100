/** wbc_solve_dual.h - a level's dual active set (wbc_solve_dual.c), for the level's solve alone (wbc_solve_level.c). */
#ifndef WBC_SOLVE_DUAL_H
#define WBC_SOLVE_DUAL_H

#include "wbc_solve.h"

/** g . u over the first m coordinates. */
static inline double wbc_level_dot(const double *restrict g, const double *restrict u, int m)
{
  double d = 0.0;

  for (int c = 0; c < m; c++)
  {
    d += g[c] * u[c];
  }
  return d;
}

/** The set as the last tick left it: its duals and its point `y` anew at this pose, from the unbounded `y0`, a dual turned
    negative let go until all of them hold. `nv`, `r` and `vp` are scratch, `sfac_n` how many of S's rows stand factored. */
void wbc_dual_warm(wbc_stack_t *restrict s, int level, int ineq, int m, const double *restrict sum,
                   const double *restrict y0, double *restrict y, double *restrict nv, double *restrict r,
                   double *restrict vp, int *restrict sfac_n);

/** The active set run until every bound holds, or for as many steps as a level has: `y` the point, `sum` what the levels
    above ask, `gp`, `vp`, `nv`, `r` and `z` scratch. */
void wbc_dual_loop(wbc_stack_t *restrict s, int level, int ineq, int m, const double *restrict sum,
                   double *restrict y, double *restrict gp, double *restrict vp, double *restrict nv,
                   double *restrict r, double *restrict z, int *restrict sfac_n);

#endif
