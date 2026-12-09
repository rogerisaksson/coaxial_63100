/** thermal_ident_internal.h - Shadow model propagation for thermal identification. */
#ifndef THERMAL_IDENT_INTERNAL_H
#define THERMAL_IDENT_INTERNAL_H

#include "thermal_ident.h"

void thermal_ident_reseat(thermal_ident_t *id, const thermal_t *th,
                          const thermal_cfg_t *base, const thermal_power_t *p,
                          float speed_rpm, const thermal_sense_t *seen);

void thermal_ident_advance(thermal_ident_t *id, const thermal_cfg_t *base,
                           const thermal_power_t *p, float speed_rpm,
                           float dt_s);

#endif /* THERMAL_IDENT_INTERNAL_H */
