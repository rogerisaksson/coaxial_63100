/** vision_sgm.h - The stereo SGM pass's context and its tasks (vision.c, vision_sgm.c). */
#ifndef VISION_SGM_H
#define VISION_SGM_H

#include <stdint.h>

typedef struct
{
  const int64_t *gl;
  const int64_t *gr;
  uint64_t      *dl;
  uint64_t      *bl;
  uint64_t      *dr;
  uint64_t      *br;
  uint8_t       *cost_u8;
  float         *total_hwd;
  float         *wave_buf;
  int64_t       *ring_all;
  int64_t       *vsum_all;
  int64_t       *best_out;
  float         *tbest_out;
  float         *second_out;
  int64_t       *seen_out;
  float         *c0_out;
  float         *lo_out;
  float         *hi_out;
  int32_t        height;
  int32_t        width;
  int32_t        d_count;
  int32_t        d_stride;
  int32_t        rx;
  int32_t        ry;
  int32_t        rad;
  int32_t        dx;
  int32_t        dy;
  int64_t        quantum;
  float          p1;
  float          p2;
} vs_sgm_ctx_t;

/* The pass's tasks, a share of the rows or the chains each (vs_parallel), `raw` the pass's context: the census,
   the costs, a path's sums along the rows or along the chains, the selection and its windows. */
void vs_census_task(void *raw, int32_t tid, int32_t nt);
void vs_cost_task(void *raw, int32_t tid, int32_t nt);
void vs_horiz_task(void *raw, int32_t tid, int32_t nt);
void vs_chain_task(void *raw, int32_t tid, int32_t nt);
void vs_select_window_task(void *raw, int32_t tid, int32_t nt);

#endif /* VISION_SGM_H */
