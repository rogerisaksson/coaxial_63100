/** mppi_host.h - the host's rollouts: in SIMD lanes (mppi_lanes.c), across workers (mppi_pool.c) */
#ifndef MPPI_HOST_H
#define MPPI_HOST_H

/* The costs of `n` rollouts, eight a block in lockstep lanes: a lane past the far angle costed again by
   mppi_plane_rollout. */
void mppi_plane_costs_lanes(const double *x0, const double *u, const double *ref, const double *k,
                            const double *c, int nc, int ns, const double *r, int nr,
                            const double *weight, const double *u0, int n, int h, double dt,
                            double w_p, const double *wind, double *cost);

/* The costs of `n` rollouts of controls `u`, the batch's chunks across the host's workers (mppi.py's
   mppi_plane_costs). */
void mppi_plane_costs_parallel(const double *x0, const double *u, const double *ref,
                               const double *k, const double *c, int nc, int ns, const double *r,
                               int nr, const double *weight, const double *u0, int n, int h,
                               double dt, double w_p, const double *wind, double *cost);

/* The controls of `n` rollouts sampled about the nominal `nom` - their noise `noise_out`, the first held at `prior`
   where one is - and their costs, across the host's workers. */
void mppi_sample_and_costs(const double *x0, const double *white, const double *nom,
                           const double *sigma, const double *lo, const double *hi,
                           const double *prior, double ar, double ar_scale, double *u_out,
                           double *noise_out, const double *ref, const double *k, const double *c,
                           int nc, int ns, const double *r, int nr, const double *weight,
                           const double *u0, int n, int h, double dt, double w_p,
                           const double *wind, double *cost);

#endif /* MPPI_HOST_H */
