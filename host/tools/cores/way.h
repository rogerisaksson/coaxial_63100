/** way.h - the wayfinder's kernels as tools.cores.way calls them (way.c and its way_*.c): their one declaration. */
#ifndef WAY_H
#define WAY_H

#include <stdint.h>

void wy_apart(int32_t n_pts, const double *restrict pts, int32_t m_things, const double *restrict centres,
              const double *restrict axes, const double *restrict half, double *restrict out);

void wy_costed(int32_t n_pts, const double *restrict pts, int32_t m_things, const double *restrict centres,
               const double *restrict axes, const double *restrict half, const double *restrict margin0,
               int32_t aperture_on, double tx, double tz, double fx, double fz, double cone_exp,
               const uint8_t *restrict hit, const double *restrict ahead_h, int32_t has_clear, double w_clear,
               double decay_m, int32_t has_unk, double w_unk, const double *restrict seen, int32_t clear_first,
               double *restrict out_cost);

int32_t wy_gaps(int32_t n_poses, const double *restrict poses, const double *restrict sy, const double *restrict cy,
                const double *restrict cos_phi, const double *restrict sin_phi, int32_t k_dirs, int32_t m_things,
                const uint8_t *restrict meets, const double *restrict toward, const double *restrict centres,
                const double *restrict axes, const double *restrict half, double two_pi, double step_rad,
                double cos_pi_k, double *restrict out);

/** Each finite one of a map's `cells` costs - where `base` is told, those alone that are infinite there - made infinite where the least free width across the `ways`, at its place in `pts` among
    the `count` boxes (their centres, halves and turns), is under what bars: `told` the floor, the high band over it from and to, the farthest a side is looked, that width. 0, or -1 and the map as
    it was where the band meets more boxes than it takes. */
int32_t wy_barred(int32_t cells, double *restrict cost, const double *restrict base, const double *restrict pts, int32_t count,
                  const double *restrict centre, const double *restrict half, const double *restrict turn,
                  const double *restrict told, int32_t ways, const double *restrict along);

int32_t wy_astar(const double *restrict cost, int32_t nx, int32_t nz, int32_t si, int32_t sj, int32_t gi, int32_t gj,
                 double *restrict spent, int32_t *restrict came, double *restrict heap_f, int32_t *restrict heap_n,
                 int32_t heap_cap, int32_t *restrict out_path);

void wy_nearest_free(const uint8_t *restrict blocked, int32_t nx, int32_t nz, int32_t ci, int32_t cj,
                     int32_t *restrict out_ij);

int32_t wy_walked(const uint8_t *restrict blocked, int32_t nx, int32_t nz, int32_t si, int32_t sj, double d0,
                  double w_card, double w_diag, double *restrict out, double *restrict heap_f, int32_t *restrict heap_n,
                  int32_t heap_cap);

int32_t wy_shaped(const double *restrict base, int32_t nx, int32_t nz, const double *restrict pts, double th_gain,
                  double decay_m, double cell_m, double span_m, int32_t n_mov, const double *restrict movers,
                  const double *restrict wake_t, double wake_cost, int32_t n_low, const double *restrict low_d,
                  const double *restrict low_h, double rough_gain, double step_pad_m, int32_t n_slp,
                  const double *restrict slp_d, const double *restrict slp_c, double slp_pad_m, int32_t n_crd,
                  const double *restrict crowd, double crowd_cost, double inv_2s2, double *restrict out);

#endif
