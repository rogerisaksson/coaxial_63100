/** raster_fsaa_scan.h - the lit mesh's triangles scanned into samples (raster_fsaa_scan.c), for raster_fsaa.c alone. */
#ifndef RASTER_FSAA_SCAN_H
#define RASTER_FSAA_SCAN_H

#include <stdint.h>

/* The rook pattern's farthest sample off a dot's middle, dots (fsaa.py ROOKS_16). */
#define RF_ROOK_FAR (15.0 / 32.0)

/** Each triangle of `idx` over the projected corners `vbuf` scanned into the samples: the nearest's depth, way out, number and
 * place in it, one a dot or sixteen (`fsaa`). */
void rf_draw_tris(int ntris, const int32_t *restrict idx, int nverts, const double *restrict vbuf,
                  int width, int height, int fsaa, float *restrict zbuf, float *restrict obuf,
                  int32_t *restrict tbuf, float *restrict bbuf);

#endif
