/** wbc_chain_maps.h - the closed chain's affine maps (wbc_chain_maps.c), and the products its files are written in: numpy's
    `a @ b` of C-ordered arrays (wbc_blas.h). */
#ifndef WBC_CHAIN_MAPS_H
#define WBC_CHAIN_MAPS_H

#include "wbc_np.h"
#include "wbc_step.h"

#define VIEW(at, s0, s1) ((wbc_view_t){(at), (s0), (s1)})

/** `count` doubles from `*at` on, the next carve 64-byte aligned. */
static inline double *wbc_carved(double **at, int count)
{
  double *out = *at;

  *at = &out[(count + 7) & ~7];
  return out;
}

/** numpy's `a @ b`, a (m, n) and b (n, p) C-ordered, into o (m, p). */
static inline void wbc_np_mm(const wbc_blas_t *l, const double *a, const double *b, double *o, int m, int n, int p)
{
  wbc_matmul(l, VIEW(a, n, 1), VIEW(b, p, 1), o, p, 1, m, n, p);
}

/** numpy's `a @ x`, a (m, n) C-ordered, into y (m). */
static inline void wbc_np_mv(const wbc_blas_t *l, const double *a, const double *x, double *y, int m, int n)
{
  wbc_matmul(l, VIEW(a, n, 1), VIEW(x, 1, 0), y, 1, 0, m, n, 1);
}

/** machine.stack.chain_qp.affine: the maps of u into `m`, carved from *w. */
void wbc_chain_affine(const wbc_step_t *p, wbc_maps_t *m, const double *held, const double *Minv, const double *Mpg, int ng,
                      const double *rhs0, const double *Jp, const double *Jg, const double *dJv, const double *Q, const double *S,
                      const double *RP, const double *RG, const double *r, const double *MA, const double *hA, const double *JA,
                      double **w);

#endif
