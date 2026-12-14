/** wbc_poise.c - under `wbc_imp.h`: `machine.law.poise.boxes` for `wbc_surety.c` and `wbc_wait.c`
    - numpy's arithmetic operation for operation (`wbc_np.h`). Portable C11, the host's alone. */
#include "wbc_imp.h"
#include "wbc_libm_arc.h"

#include <math.h>

void wbc_imp_boxes(const wbc_imp_t *k, const double flat[2][2], const double edge[2], const double tilt[2],
                   double low[2][2], double high[2][2])
{
  for (int b = 0; b < 2; b++)
  {
    for (int j = 0; j < 2; j++)
    {
      const double on_edge = edge[b] * k->along_on[j];
      const double mid = flat[b][j] + (on_edge * k->half_m) * wbc_cos(tilt[b]);

      low[b][j] = mid - (k->extent[j] * (1.0 - fabs(on_edge)));
      high[b][j] = mid + (k->extent[j] * (1.0 - fabs(on_edge)));
    }
  }
}
