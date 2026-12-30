/** wbc_solve.h - the loop's numerics (wbc_solve.c), for wbc_stack.c and the tests. */
#ifndef WBC_SOLVE_H
#define WBC_SOLVE_H

#include "wbc.h"

/** a, n x n by rows of `ld`, into its lower Cholesky factor in place; 0 where not positive. */
int wbc_cholesky(int n, int ld, double *a);

/** x = (L L^T)^-1 b. */
void wbc_chol_solve(int n, int ld, const double *l, const double *b, double *x);

/** wbc_chol_solve's x, its forward solution y = L^-1 b kept to the next call: y's first `from` elements as the last
    call left them - L's rows and b's elements before `from` unchanged since -, the rest solved anew; the same bits
    as wbc_chol_solve. */
void wbc_chol_solve_from(int n, int ld, const double *l, const double *b, int from, double *y, double *x);

/** a's inverse by Gauss and Jordan, the largest pivot a column, into inv, a spent; 0 where it
    has none. */
int wbc_invert6(double a[6][6], double inv[6][6]);

/** The quaternion (w, x, y, z) of a frame's rotation, R by rows. */
void wbc_quat_of(const double r[9], double q[4]);

/** The world-frame rotation vector taking `have` to `want`, rad: machine.stack.wbc.turn_error. */
void wbc_turn_error(const double want[4], const double have[4], double out[3]);

/** A level's rows this tick, least squares in the null space so far under every bound (the
    active set), its variables into s->tau[level]; then the null space under them for the next. */
void wbc_level_solve(wbc_stack_t *s, int level, int last);

/** Each link's drive into `map`, -1 where none drives the link. */
void wbc_drive_of_link(int map[WBC_LINKS]);

/** The drive that shares drive `j`'s rods, -1 where none does; `map` each link's drive (wbc_drive_of_link). */
static inline int wbc_rods_other(const int map[WBC_LINKS], int j)
{
  const int pair = wbc_pair[wbc_driven[j]];
  const int link = ((pair < 0) ? -pair : pair) - 1;

  return (link >= 0) ? map[link] : -1;
}

/** The same told once a pair: from the first of it alone. */
static inline int wbc_rods_second(const int map[WBC_LINKS], int j)
{
  return (wbc_pair[wbc_driven[j]] > 0) ? wbc_rods_other(map, j) : -1;
}

/** Each drive's load from the drives' torques, a pair's as its rods share them; and back. */
void wbc_loads(const double tau[WBC_X], double load[WBC_DRIVEN]);
void wbc_unload(const double load[WBC_DRIVEN], double tau[WBC_X]);

/** Every bound this tick into `s->ga`, `s->gh`, `s->gkind`, `s->gid`, and `s->ineq`. */
void wbc_stack_lay_bounds(wbc_body_t *b, wbc_stack_t *s, const double u[WBC_N], const wbc_ask_t *ask);

/** One level's rows this tick, from `ask`, into `s->la`: a solve lays each level it needs. */
void wbc_stack_lay_level(wbc_body_t *b, wbc_stack_t *s, const double u[WBC_N],
                         const wbc_ask_t *ask, int level);

#endif
