/** raster_fold.c - C11 2x4 fine dot raster to Braille cell fold kernel (`raster.py`). */
#include <stddef.h>
#include <stdint.h>

/* The library's entry, as tools.cores.raster calls it. */
void rs_fold(const double *restrict depth, const uint8_t *restrict top, const uint8_t *restrict sun,
             int width, int height, double *restrict out_depth, uint8_t *restrict out_top,
             uint8_t *restrict out_sun, double *restrict out_cov, uint8_t *restrict out_reach);

/** Fold 2x4 fine dot rasters `(4*height, 2*width)` down to cells matching `engine.fold`. */
void rs_fold(const double *restrict depth, const uint8_t *restrict top, const uint8_t *restrict sun,
             int width, int height, double *restrict out_depth, uint8_t *restrict out_top,
             uint8_t *restrict out_sun, double *restrict out_cov, uint8_t *restrict out_reach)
{
  static const uint8_t RF_DOT_BITS[8] = {0x01u, 0x08u, 0x02u, 0x10u, 0x04u, 0x20u, 0x40u, 0x80u};
  if ((width > 0) && (height > 0))
  {
    const size_t fine_w = (size_t)width * 2u;
    for (int cy = 0; cy < height; cy++)
    {
      const size_t base_y = (size_t)cy * 4u;
      const size_t cell_row = (size_t)cy * (size_t)width;
      for (int cx = 0; cx < width; cx++)
      {
        const size_t base_x = (size_t)cx * 2u;
        const size_t cell = cell_row + (size_t)cx;
        uint8_t      mask = 0u;
        int          hits = 0;
        int          best_k = 0;
        double       best_d = depth[(base_y * fine_w) + base_x];
        for (int k = 0; k < 8; k++)
        {
          const size_t dy = (size_t)k >> 1u;
          const size_t dx = (size_t)k & 1u;
          const double d = depth[((base_y + dy) * fine_w) + (base_x + dx)];
          if (d != 0.0)
          {
            hits++;
            mask = (uint8_t)(mask | RF_DOT_BITS[k]);
          }
          if ((k > 0) && (d > best_d))
          {
            best_d = d;
            best_k = k;
          }
        }
        if (hits > 0)
        {
          const size_t near_idx =
            ((base_y + ((size_t)best_k >> 1u)) * fine_w) + (base_x + ((size_t)best_k & 1u));
          out_depth[cell] = best_d;
          out_top[cell] = top[near_idx];
          out_sun[cell] = sun[near_idx];
          out_cov[cell] = (double)hits * 0.125;
          out_reach[cell] = mask;
        }
        else
        {
          out_depth[cell] = 0.0;
          out_top[cell] = 0u;
          out_sun[cell] = 0u;
          out_cov[cell] = 0.0;
          out_reach[cell] = 0u;
        }
      }
    }
  }
}
