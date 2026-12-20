/** identify_lanes.h - the identify kernels' lanes: their bounds and the rotations of eight rows at once. */
#ifndef IDENTIFY_LANES_H
#define IDENTIFY_LANES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "wbc_libm.h"
#include "wbc_np.h"

#define ID_MAX_BODIES 64
#define ID_MAX_JOINTS 64
#define ID_MAX_CAPS   96 /* of each, at most */
#define ID_MAX_CHAIN  32
#define ID_LANES      8

/* The library's entries, as tools.cores.identify calls them. */

static inline void id_quat_rot(double qw, double qx, double qy, double qz, double r[9])
{
  const double xx = qx * qx;
  const double yy = qy * qy;
  const double zz = qz * qz;
  const double xy = qx * qy;
  const double xz = qx * qz;
  const double yz = qy * qz;
  const double wx = qw * qx;
  const double wy = qw * qy;
  const double wz = qw * qz;

  r[0] = 1.0 - (2.0 * (yy + zz));
  r[1] = 2.0 * (xy - wz);
  r[2] = 2.0 * (xz + wy);
  r[3] = 2.0 * (xy + wz);
  r[4] = 1.0 - (2.0 * (xx + zz));
  r[5] = 2.0 * (yz - wx);
  r[6] = 2.0 * (xz - wy);
  r[7] = 2.0 * (yz + wx);
  r[8] = 1.0 - (2.0 * (xx + yy));
}

/* `out` = the lanes' rotations `R` each by the vector `v`. */
static inline void id_rot_vec(const double R[9][ID_LANES], const double v[3], double out[3][ID_LANES])
{
  for (int i = 0; i < 3; i++)
  {
    for (int l = 0; l < ID_LANES; l++)
    {
      out[i][l] = ((R[3 * i][l] * v[0]) + (R[(3 * i) + 1][l] * v[1])) + (R[(3 * i) + 2][l] * v[2]);
    }
  }
}

/* `out` = the lanes' rotations `R` each by the one rotation `br`. */
static inline void id_rot_mul(const double R[9][ID_LANES], const double br[9], double out[9][ID_LANES])
{
  for (int i = 0; i < 3; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      const double b0 = br[j];
      const double b1 = br[3 + j];
      const double b2 = br[6 + j];
      for (int l = 0; l < ID_LANES; l++)
      {
        out[(3 * i) + j][l] = ((R[3 * i][l] * b0) + (R[(3 * i) + 1][l] * b1)) + (R[(3 * i) + 2][l] * b2);
      }
    }
  }
}

/* `out` = the lanes' rotations `R` each by its lane's turn `dr`. */
static inline void id_rot_turn(const double R[9][ID_LANES], const double dr[9][ID_LANES], double out[9][ID_LANES])
{
  for (int i = 0; i < 3; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      for (int l = 0; l < ID_LANES; l++)
      {
        out[(3 * i) + j][l] = ((R[3 * i][l] * dr[j][l]) + (R[(3 * i) + 1][l] * dr[3 + j][l]))
                              + (R[(3 * i) + 2][l] * dr[6 + j][l]);
      }
    }
  }
}

static inline void id_rot_copy(const double from[9][ID_LANES], double to[9][ID_LANES])
{
  for (int d = 0; d < 9; d++)
  {
    for (int l = 0; l < ID_LANES; l++)
    {
      to[d][l] = from[d][l];
    }
  }
}

#endif
