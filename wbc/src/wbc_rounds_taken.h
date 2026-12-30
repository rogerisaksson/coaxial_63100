/** wbc_rounds_taken.h - what the striding projections share (wbc_rounds_taken.c, wbc_rounds_com.c): the faces a round
    met, the metric they are taken in, and how a round moves on. */
#ifndef WBC_ROUNDS_TAKEN_H
#define WBC_ROUNDS_TAKEN_H

#include "wbc_cone_move.h"
#include "wbc_rounds.h"

/** The faces met so far, each one's share of its sole's push, and each sole's radial and across directions; the same
    as the last round had them. */
typedef struct
{
  double met[CONE_ALL];
  double share[CONE_ALL];
  double level[CONE_ALL];
  double pmet[CONE_ALL];
  double pshare[CONE_ALL];
  double plevel12;
  double dir_r[2][2];
  double pdir_r[2][2];
  double dir_t[2][2];
  double pdir_t[2][2];
  int    have_prev;
} wbc_taken_t;

/** machine.stack.rounds.faced: each standing sole's wrench in its round friction cone, the faces it was past, each
    face's share of the sole's push, and each sole's radial friction unit direction (nx, nz). */
void wbc_rounds_faced(const wbc_step_t *p, const wbc_geo_t *g, const double *u, double *out, double past[CONE_FACES],
                      double share[CONE_FACES], double dirs[2][2]);

/** `g->kinetic` laid, once a step. */
void wbc_rounds_kinetic(const wbc_step_t *p, wbc_geo_t *g);

/** Active faces and directions moved on after `wbc_rounds_faced`; `rise` the centre of mass's acceleration up, read
    where both soles stand. */
void wbc_rounds_advance(const wbc_step_t *p, const wbc_geo_t *g, const double *u, double rise,
                        const double dirs[2][2], wbc_taken_t *s, double out[CONE_FACES], double to[CONE_FACES]);

#endif
