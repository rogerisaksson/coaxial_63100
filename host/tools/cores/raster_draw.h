/** raster_draw.h - what ascii3d's triangles and its cells share (raster_draw.c, raster_draw_cells.c). */
#ifndef RASTER_DRAW_H
#define RASTER_DRAW_H

/* Past every coordinate a drawing has, where a running least starts (ascii3d.py FAR). */
#define RD_FAR 1e30

static inline int rd_clamp_int(double v, int lo, int hi)
{
  int held;
  if (!(v >= (double)lo))
  {
    held = lo;
  }
  else if (v >= (double)hi)
  {
    held = hi;
  }
  else
  {
    held = (int)v;
  }
  return held;
}

#endif
