/** harness_schema.c - Flat C API over wbc_schema.c / wbc_schema_qp.c for tools.cores.schema via ctypes. */
#include "wbc_schema.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API int    wbh_schema_size(void);
API int    wbh_schema_in_size(void);
API int    wbh_schema_out_size(void);
API void   wbh_schema_init(wbc_schema_t *ws);
API double wbh_schema_cap_box(const double p0[3], const double p1[3], const double rad[2], const double c[3],
                              const double h[3], const double R[9], double out[4]);
API void   wbh_schema_pose(wbc_schema_t *ws, const double base[12], const double q[WBC_N - 6],
                           const wbc_schema_payload_t *payloads, int npayload, double p0_out[WBC_SCHEMA_CAPS * 3],
                           double p1_out[WBC_SCHEMA_CAPS * 3], double r0_out[WBC_SCHEMA_CAPS],
                           double r1_out[WBC_SCHEMA_CAPS]);
API int    wbh_schema_room_step(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                                wbc_schema_out_t *out);

API int wbh_schema_size(void)
{
  return (int)sizeof(wbc_schema_t);
}

API int wbh_schema_in_size(void)
{
  return (int)sizeof(wbc_schema_in_t);
}

API int wbh_schema_out_size(void)
{
  return (int)sizeof(wbc_schema_out_t);
}

API void wbh_schema_init(wbc_schema_t *ws)
{
  wbc_schema_init(ws);
}

API double wbh_schema_cap_box(const double p0[3], const double p1[3], const double rad[2], const double c[3],
                              const double h[3], const double R[9], double out[4])
{
  return wbc_schema_cap_box(p0, p1, rad, c, h, R, out);
}

API void wbh_schema_pose(wbc_schema_t *ws, const double base[12], const double q[WBC_N - 6],
                         const wbc_schema_payload_t *payloads, int npayload, double p0_out[WBC_SCHEMA_CAPS * 3],
                         double p1_out[WBC_SCHEMA_CAPS * 3], double r0_out[WBC_SCHEMA_CAPS],
                         double r1_out[WBC_SCHEMA_CAPS])
{
  wbc_frame_t f;

  for (int i = 0; i < 9; i++)
  {
    f.r[i] = base[i];
  }
  for (int i = 0; i < 3; i++)
  {
    f.p[i] = base[9 + i];
  }
  wbc_schema_pose(ws, &f, q, payloads, npayload);
  for (int i = 0; i < (WBC_SCHEMA_CAPS * 3); i++)
  {
    p0_out[i] = ws->p0[i];
    p1_out[i] = ws->p1[i];
  }
  for (int i = 0; i < WBC_SCHEMA_CAPS; i++)
  {
    r0_out[i] = ws->r0[i];
    r1_out[i] = ws->r1[i];
  }
}

API int wbh_schema_room_step(const wbc_blas_t *blas, wbc_schema_t *ws, const wbc_schema_in_t *in,
                             wbc_schema_out_t *out)
{
  return wbc_schema_room_step(blas, ws, in, out);
}
