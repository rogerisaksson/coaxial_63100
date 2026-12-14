/** raster_fsaa.h - FSAA pixel resolve entry shared between raster_fsaa.c and raster_fsaa_shade.c. */
#ifndef RASTER_FSAA_H
#define RASTER_FSAA_H

#include <stddef.h>
#include <stdint.h>

void rf_resolve_pixel(size_t pix, int ns, const double *restrict rw, int nverts,
                      const int32_t *restrict idx, const uint32_t *restrict materials,
                      const double *restrict uv, const double *restrict vbuf,
                      const float *restrict obuf, const int32_t *restrict tbuf,
                      const float *restrict bbuf, const double *restrict key3,
                      const double *restrict fill3, const double *restrict half3,
                      const double *restrict pal12, double *restrict out_depth,
                      uint8_t *restrict out_rgba);

#endif
