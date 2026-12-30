/** wbc_rounds.h - the step's solve within what bears the robot (wbc_rounds.c), and what striding it takes past that
    (wbc_rounds_taken.c, wbc_rounds_com.c): machine.stack.within and machine.stack.rounds, numpy's arithmetic operation
    for operation. Portable C11, the host's alone. */
#ifndef WBC_ROUNDS_H
#define WBC_ROUNDS_H

#include "wbc_step.h"

/** machine.stack.within.within: the unknowns `at` (nu) for the rows' normal matrix H0 and right-hand side g0, the
    contacts' held rows (S (4, nu) and r (4) each, nc of them) pressing on what they bear, within each standing
    sole's and each contact's bounds and the robot's height's band lo to hi, by the stack's dual active set
    (wbc_qp.c), each call its own; geo and stride as machine.stack.wrench lays them. 0 or 1 raised. */
typedef struct
{
  int           nu; /**< inner: both soles stand, their inner wrench kept least */
  int           k3;
  int           inner;
  const double *moment;
  const double *part;
  const double *up;
  const double *lift;
  const double *stance;
  const double *caps;
  const double *slips;
  const double *frames[2];
  const double *about;                /**< the support's moment about the centre of mass and its force, rows (3, nu) */
  const double *sumf;
  const double *full;                 /**< inputs for lazy kinetic metric (built when taken needs it) */
  const double *swung;
  const double *spare;
  double       *kinetic;              /**< kinetic metric (nu x nu) and scratch FM (nu x n) */
  double       *fm;
  int           kin_ready;            /**< 1 once kinetic metric is populated for this step */
  double        mass;                 /**< give: the share of a contact's push the robot's own to plan */
  double        grounded;
  double        strides;
  double        edges[2];
  double        mu[2];
  double        give;
} wbc_geo_t;

int wbc_within(wbc_step_t *p, wbc_geo_t *geo, const double *H0, const double *g0, const double *S,
               const double *r, const double *bears, double lo, double hi, double *at, double *first, double *work);

/** `wbc_within` holding 3D centre-of-mass acceleration `sc @ u = ac` (`machine.stack.within.within_com`). */
int wbc_within_com(wbc_step_t *p, wbc_geo_t *geo, const double *H0, const double *g0, const double *u1,
                   const double *sc, const double ac[3], const double *S, const double *r, const double *bears,
                   double *at, double *work);

/** Striding inertia-metric projection onto cone and height faces (wbc_rounds_taken.c); 0 or 1 raised. */
int wbc_rounds_taken(const wbc_step_t *p, wbc_geo_t *g, const double *restrict u0, double lo, double hi,
                     double *restrict at, double *work);

/** Striding inertia-metric projection holding 3D centre-of-mass acceleration `sc @ u = ac` (wbc_rounds_com.c). */
int wbc_rounds_taken_com(const wbc_step_t *p, wbc_geo_t *g, const double *restrict u0, const double *restrict u1,
                         const double *restrict sc, const double ac[3], double *restrict at, double *work);

#endif
