/** vision_sgm.c - The stereo SGM pass laid out: census, costs, eight paths, selection. */
#include "vision.h"
#include "vision_sgm.h"

int32_t vs_stereo_core(const int64_t *restrict gl, const int64_t *restrict gr, int32_t height, int32_t width,
                       int32_t d_count, int32_t d_stride, int32_t rx, int32_t ry, int64_t quantum, int32_t rad,
                       float p1, float p2, uint64_t *restrict census_buf, uint8_t *restrict cost_u8,
                       float *restrict total_hwd, float *restrict wave_buf, int64_t *restrict ring_buf,
                       int64_t *restrict vsum_buf, int64_t *restrict best_out, float *restrict tbest_out,
                       float *restrict second_out, int64_t *restrict seen_out, float *restrict c0_out,
                       float *restrict lo_out, float *restrict hi_out)
{
  static const int32_t paths[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, -1}, {1, -1}, {-1, 1}};
  const size_t         npix = (size_t)height * (size_t)width;
  int32_t              said = -1;

  if ((d_stride <= VS_MAX_D_STRIDE) && (d_count > 0) && (d_count <= d_stride) && (height > 0) && (width > 0) &&
      (rx >= 0) && (ry >= 0) && (rad >= 0) && (rad <= 4096))
  {
    vs_sgm_ctx_t ctx = {
      .gl = gl,
      .gr = gr,
      .dl = census_buf,
      .bl = &census_buf[npix],
      .dr = &census_buf[2U * npix],
      .br = &census_buf[3U * npix],
      .cost_u8 = cost_u8,
      .total_hwd = total_hwd,
      .wave_buf = wave_buf,
      .ring_all = ring_buf,
      .vsum_all = vsum_buf,
      .best_out = best_out,
      .tbest_out = tbest_out,
      .second_out = second_out,
      .seen_out = seen_out,
      .c0_out = c0_out,
      .lo_out = lo_out,
      .hi_out = hi_out,
      .height = height,
      .width = width,
      .d_count = d_count,
      .d_stride = d_stride,
      .rx = rx,
      .ry = ry,
      .rad = rad,
      .quantum = quantum,
      .p1 = p1,
      .p2 = p2,
    };
    const int32_t nt = (npix >= 4096U) ? vs_threads_acquire(VS_MAX_THREADS) : 1;
    vs_parallel(nt, vs_census_task, &ctx);
    vs_parallel(nt, vs_cost_task, &ctx);
    for (int32_t p = 0; p < 8; p++)
    {
      ctx.dx = paths[p][0];
      ctx.dy = paths[p][1];
      vs_parallel(nt, (ctx.dy == 0) ? vs_horiz_task : vs_chain_task, &ctx);
    }
    vs_parallel(nt, vs_select_window_task, &ctx);
    vs_threads_release(nt);
    said = 0;
  }
  return said;
}
