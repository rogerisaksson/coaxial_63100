/** harness_fusa.c - Flat C API exposing wbc_fusa.c to host ctypes (tools.cores.fusa). */
#include "wbc_fusa.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API int32_t wbh_fusa_size(void);
API uint32_t wbh_fusa_crc32(const uint8_t *data, size_t len);
API int32_t wbh_fusa_pack_hdr(const wbc_fusa_hdr_t *hdr, const uint8_t *payload, size_t plen,
                              uint8_t *out, size_t out_cap);
API int32_t wbh_fusa_unpack_hdr(const uint8_t *frame, size_t flen, wbc_fusa_hdr_t *out);
API void wbh_fusa_init(wbc_fusa_t *f, uint32_t n_nodes, double watchdog_s, uint32_t max_stale);
API int32_t wbh_fusa_ingest_seq(wbc_fusa_t *f, uint32_t seq);
API void wbh_fusa_heartbeat(wbc_fusa_t *f);
API uint32_t wbh_fusa_step(wbc_fusa_t *f, double dt, uint32_t bus_stale, uint32_t estop);

API int32_t wbh_fusa_size(void)
{
  return (int32_t)sizeof(wbc_fusa_t);
}

API uint32_t wbh_fusa_crc32(const uint8_t *data, size_t len)
{
  return wbc_fusa_crc32(data, len);
}

API int32_t wbh_fusa_pack_hdr(const wbc_fusa_hdr_t *hdr, const uint8_t *payload, size_t plen,
                              uint8_t *out, size_t out_cap)
{
  return wbc_fusa_pack_hdr(hdr, payload, plen, out, out_cap);
}

API int32_t wbh_fusa_unpack_hdr(const uint8_t *frame, size_t flen, wbc_fusa_hdr_t *out)
{
  return wbc_fusa_unpack_hdr(frame, flen, out);
}

API void wbh_fusa_init(wbc_fusa_t *f, uint32_t n_nodes, double watchdog_s, uint32_t max_stale)
{
  wbc_fusa_init(f, n_nodes, watchdog_s, max_stale);
}

API int32_t wbh_fusa_ingest_seq(wbc_fusa_t *f, uint32_t seq)
{
  return wbc_fusa_ingest_seq(f, seq);
}

API void wbh_fusa_heartbeat(wbc_fusa_t *f)
{
  wbc_fusa_heartbeat(f);
}

API uint32_t wbh_fusa_step(wbc_fusa_t *f, double dt, uint32_t bus_stale, uint32_t estop)
{
  return wbc_fusa_step(f, dt, bus_stale, estop);
}
