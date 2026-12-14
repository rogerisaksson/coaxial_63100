/** raster_sort.h - Insertion sort + deduplication helper shared by raster_strokes.c and raster_ground.c. */
#ifndef RASTER_SORT_H
#define RASTER_SORT_H

static inline void rs_sort_unique(double *ts, int *cnt)
{
  const int n = *cnt;
  for (int i = 1; i < n; i++)
  {
    const double v = ts[i];
    int          j = i - 1;
    while ((j >= 0) && (ts[j] > v))
    {
      ts[j + 1] = ts[j];
      j--;
    }
    ts[j + 1] = v;
  }
  int m = (n > 0) ? 1 : 0;
  for (int i = 1; i < n; i++)
  {
    if (ts[i] != ts[m - 1])
    {
      ts[m] = ts[i];
      m++;
    }
  }
  *cnt = m;
}

#endif
