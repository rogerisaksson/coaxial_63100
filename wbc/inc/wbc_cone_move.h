/** wbc_cone_move.h - a sole's two friction faces from one round to the next: one move of five, told and then laid. */
#ifndef WBC_CONE_MOVE_H
#define WBC_CONE_MOVE_H

#include <math.h>
#include <stdbool.h>

/** A sole's wrench's faces, both soles' and, after them, the one of the robot's height's band. */
#define CONE_SOLE_FACES 6
#define CONE_FACES      12
#define CONE_BAND       12
#define CONE_ALL        13
/** Sole `k`'s force's faces among them, its torque's three before: the radial friction face (the force's x), the push off
    the floor (y) and the friction face across the radial (z). */
#define CONE_RADIAL(k) ((CONE_SOLE_FACES * (k)) + 3)
#define CONE_PUSH(k)   ((CONE_SOLE_FACES * (k)) + 4)
#define CONE_ACROSS(k) ((CONE_SOLE_FACES * (k)) + 5)

/** Whether face `j` of both soles' is one of a friction cone's two. */
static inline bool wbc_cone_friction(int j)
{
  const int k = j / CONE_SOLE_FACES;

  return (j == CONE_RADIAL(k)) || (j == CONE_ACROSS(k));
}

/** What a round does with a sole's faces, the radial one and the one across the radial, their directions in the floor. */
typedef enum
{
  CONE_KEPT = 0, /**< both as they stand */
  CONE_FACED,    /**< the radial's first round: laid along the push */
  CONE_SPLIT,    /**< the radial's first round and the push far past the cone: a face an eighth of a turn either side */
  CONE_TURNED,   /**< another face of the wrench's is new: the radial laid along the push anew */
  CONE_CROSSED,  /**< the push has left the radial's line: the other face laid along the push */
  CONE_MOVES
} wbc_cone_move_t;

/** The sine between the push and the radial face from which the push has left the face's line. */
#define CONE_CROSS_SIN 1e-4

/** What the move is told from. */
typedef struct
{
  bool   radial_past;  /**< the push is past the radial face */
  bool   radial_met;   /**< the radial face was met in a round before */
  bool   across_past;  /**< the push is past the other face */
  bool   across_met;   /**< the other face was met in a round before */
  bool   far;          /**< both soles stand and the push is past the cone's face of an eighth of a turn */
  bool   other_new;    /**< a face of the wrench's that is no cone's is new this round */
  double cross;        /**< the sine between the radial face and the push */
} wbc_cone_seen_t;

/** The move of what is `seen`: pure, one value for each. */
static inline wbc_cone_move_t wbc_cone_move(const wbc_cone_seen_t *seen)
{
  const bool            lone = !seen->across_met && !seen->across_past;
  const wbc_cone_move_t first = (seen->far && !seen->across_past) ? CONE_SPLIT : CONE_FACED;
  const wbc_cone_move_t off = (seen->cross > CONE_CROSS_SIN) ? CONE_CROSSED : CONE_KEPT;
  const wbc_cone_move_t again = seen->other_new ? CONE_TURNED : off;
  const wbc_cone_move_t later = lone ? again : CONE_KEPT;
  const wbc_cone_move_t past = seen->radial_met ? later : first;

  return seen->radial_past ? past : CONE_KEPT;
}

/** Whether `move` opens the face across the radial. */
static inline bool wbc_cone_opens(wbc_cone_move_t move)
{
  return (move == CONE_SPLIT) || (move == CONE_CROSSED);
}

/** The faces' directions `radial` and `across` after `move`, the push along `push`: a row of each table a move. `c8` and
    `s8` are an eighth of a turn's half: its cosine and sine. */
static inline void wbc_cone_laid(wbc_cone_move_t move, const double push[2], double c8, double s8, double radial[2],
                                 double across[2])
{
  const double nx = push[0];
  const double nz = push[1];
  const double to_radial[CONE_MOVES][2] = {{radial[0], radial[1]},
                                           {nx, nz},
                                           {(nx * c8) - (nz * s8), (nx * s8) + (nz * c8)},
                                           {nx, nz},
                                           {radial[0], radial[1]}};
  const double to_across[CONE_MOVES][2] = {{across[0], across[1]},
                                           {across[0], across[1]},
                                           {(nx * c8) + (nz * s8), ((-nx) * s8) + (nz * c8)},
                                           {across[0], across[1]},
                                           {nx, nz}};

  radial[0] = to_radial[move][0];
  radial[1] = to_radial[move][1];
  across[0] = to_across[move][0];
  across[1] = to_across[move][1];
}

/** The sine between two directions of the floor. */
static inline double wbc_cone_cross(const double a[2], const double b[2])
{
  return fabs((a[0] * b[1]) - (a[1] * b[0]));
}

#endif
