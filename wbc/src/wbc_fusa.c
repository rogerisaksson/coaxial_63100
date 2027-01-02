/** wbc_fusa.c - Hard-RT FuSa branchless SoA supervisor and IEEE 802.3 CRC-32 wire framing. */
#include "wbc_fusa.h"

#include <stdbool.h>
#include <string.h>

#define FUSA_SIGN_SHIFT_F64 63U
#define FUSA_ABS_MASK_F64   0x7FFFFFFFFFFFFFFFULL
#define FUSA_EXP_LAST_F64   0x7FEFFFFFFFFFFFFFULL
#define FUSA_CRC_INIT       0xFFFFFFFFU
#define FUSA_SEQ_HALF       0x80000000U
/** Where a header's fields start, big-endian: the magic (4 bytes), the version, the kind, the flags (2), the sequence (4),
    the session (4), and the sum of what stands before it and the payload after (4). */
#define FUSA_AT_MAGIC       0U
#define FUSA_AT_VER         4U
#define FUSA_AT_KIND        5U
#define FUSA_AT_FLAGS       6U
#define FUSA_AT_SEQ         8U
#define FUSA_AT_SESSION     12U
#define FUSA_AT_CRC         16U
#define FUSA_ZERO_D         0.0
#define FUSA_HALF_D         0.5
#define FUSA_MIN_DT_D       0.0
#define FUSA_PI_D           3.1415926535897932
/* Default per-node limits when unconfigured: slew (rad/s), stiffness (N m/rad), torque (N m). */
#define FUSA_SLEW_DEFAULT_D 20.0
#define FUSA_KP_DEFAULT_D   2000.0
#define FUSA_LIM_DEFAULT_D  200.0

static uint64_t fusa_neg_d(double x)
{
  uint64_t u = 0ULL;

  /* misra-deviation(21.15): branch-free IEEE-754 bit cast via memcpy */
  (void)memcpy(&u, &x, sizeof(u));
  return 0ULL - (u >> FUSA_SIGN_SHIFT_F64);
}

static uint64_t fusa_lt_d(double a, double b)
{
  return fusa_neg_d(a - b);
}

static double fusa_pick_d(uint64_t mask, double a, double b)
{
  uint64_t ua = 0ULL;
  uint64_t ub = 0ULL;
  double   out = FUSA_ZERO_D;

  /* misra-deviation(21.15): branch-free IEEE-754 bit cast via memcpy */
  (void)memcpy(&ua, &a, sizeof(ua));
  /* misra-deviation(21.15): branch-free IEEE-754 bit cast via memcpy */
  (void)memcpy(&ub, &b, sizeof(ub));
  ua = (ua & (~mask)) | (ub & mask);
  /* misra-deviation(21.15): branch-free IEEE-754 bit cast via memcpy */
  (void)memcpy(&out, &ua, sizeof(out));
  return out;
}

static uint64_t fusa_finite_d(double x)
{
  uint64_t u = 0ULL;
  uint64_t mag = 0ULL;

  /* misra-deviation(21.15): branch-free IEEE-754 bit cast via memcpy */
  (void)memcpy(&u, &x, sizeof(u));
  mag = u & FUSA_ABS_MASK_F64;
  return ~(0ULL - ((FUSA_EXP_LAST_F64 - mag) >> FUSA_SIGN_SHIFT_F64));
}

static double fusa_nonneg_d(double x)
{
  const double clean = fusa_pick_d(fusa_finite_d(x), FUSA_ZERO_D, x);

  return fusa_pick_d(fusa_lt_d(FUSA_ZERO_D, clean), FUSA_ZERO_D, clean);
}

static double fusa_clamp_d(double x, double lo, double hi)
{
  const double low_clamped = fusa_pick_d(fusa_lt_d(x, lo), x, lo);

  return fusa_pick_d(fusa_lt_d(hi, low_clamped), low_clamped, hi);
}

static int32_t fusa_quant_i32(double x, double scale)
{
  const double clean = fusa_pick_d(fusa_finite_d(x), FUSA_ZERO_D, x);
  const double scaled = fusa_clamp_d(clean * scale, -WBC_FUSA_RTU_I32_BOUND, WBC_FUSA_RTU_I32_BOUND);
  const double biased = scaled + fusa_pick_d(fusa_neg_d(scaled), FUSA_HALF_D, -FUSA_HALF_D);

  return (int32_t)biased;
}

static uint32_t fusa_crc_step(uint32_t crc, const uint8_t *data, size_t len)
{
  /* 16-entry reflected IEEE 802.3 CRC-32 table (64 bytes, one cache line). */
  static const uint32_t fusa_crc_lut[16] = {
      0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU,
      0x76DC4190U, 0x6B6B51F4U, 0x4DB26158U, 0x5005713CU,
      0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
      0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU
  };
  uint32_t acc = crc;

  for (size_t i = 0U; i < len; i++)
  {
    acc ^= (uint32_t)data[i];
    acc = (acc >> 4U) ^ fusa_crc_lut[acc & 0x0FU];
    acc = (acc >> 4U) ^ fusa_crc_lut[acc & 0x0FU];
  }
  return acc;
}

static void fusa_put_u32_be(uint8_t *dst, size_t off, uint32_t v)
{
  dst[off] = (uint8_t)((v >> 24U) & 0xFFU);
  dst[off + 1U] = (uint8_t)((v >> 16U) & 0xFFU);
  dst[off + 2U] = (uint8_t)((v >> 8U) & 0xFFU);
  dst[off + 3U] = (uint8_t)(v & 0xFFU);
}

static uint32_t fusa_get_u32_be(const uint8_t *src, size_t off)
{
  return (((uint32_t)src[off]) << 24U)
         | (((uint32_t)src[off + 1U]) << 16U)
         | (((uint32_t)src[off + 2U]) << 8U)
         | ((uint32_t)src[off + 3U]);
}

uint32_t wbc_fusa_crc32(const uint8_t *data, size_t len)
{
  uint32_t out = 0U;

  if (data != NULL)
  {
    out = ~fusa_crc_step(FUSA_CRC_INIT, data, len);
  }
  return out;
}

int32_t wbc_fusa_pack_hdr(const wbc_fusa_hdr_t *hdr, const uint8_t *payload, size_t plen,
                          uint8_t *out, size_t out_cap)
{
  int32_t ok = 0;

  if ((hdr != NULL) && (out != NULL) && (out_cap >= WBC_FUSA_HDR_B)
      && ((plen == 0U) || (payload != NULL)))
  {
    fusa_put_u32_be(out, FUSA_AT_MAGIC, WBC_FUSA_MAGIC);
    out[FUSA_AT_VER] = WBC_FUSA_VER;
    out[FUSA_AT_KIND] = hdr->kind;
    out[FUSA_AT_FLAGS] = (uint8_t)((hdr->flags >> 8U) & 0xFFU);
    out[FUSA_AT_FLAGS + 1U] = (uint8_t)(hdr->flags & 0xFFU);
    fusa_put_u32_be(out, FUSA_AT_SEQ, hdr->seq);
    fusa_put_u32_be(out, FUSA_AT_SESSION, hdr->session_id);
    fusa_put_u32_be(out, FUSA_AT_CRC, ~fusa_crc_step(fusa_crc_step(FUSA_CRC_INIT, out, FUSA_AT_CRC), payload, plen));
    ok = 1;
  }
  return ok;
}

/** Whether `frame`, a header long at least, is this link's: its magic, its version and its sum. */
static bool fusa_sealed(const uint8_t *frame, size_t flen)
{
  const uint32_t head = fusa_crc_step(FUSA_CRC_INIT, frame, FUSA_AT_CRC);
  const uint32_t crc = ~fusa_crc_step(head, &frame[WBC_FUSA_HDR_B], flen - WBC_FUSA_HDR_B);

  return (fusa_get_u32_be(frame, FUSA_AT_MAGIC) == WBC_FUSA_MAGIC) && (frame[FUSA_AT_VER] == WBC_FUSA_VER)
         && (fusa_get_u32_be(frame, FUSA_AT_CRC) == crc);
}

int32_t wbc_fusa_unpack_hdr(const uint8_t *frame, size_t flen, wbc_fusa_hdr_t *out)
{
  const bool whole = (frame != NULL) && (out != NULL) && (flen >= WBC_FUSA_HDR_B);
  const bool ok = whole && fusa_sealed(frame, flen);

  if (ok)
  {
    out->magic = WBC_FUSA_MAGIC;
    out->ver = WBC_FUSA_VER;
    out->kind = frame[FUSA_AT_KIND];
    out->flags = (uint16_t)((((uint16_t)frame[FUSA_AT_FLAGS]) << 8U) | ((uint16_t)frame[FUSA_AT_FLAGS + 1U]));
    out->seq = fusa_get_u32_be(frame, FUSA_AT_SEQ);
    out->session_id = fusa_get_u32_be(frame, FUSA_AT_SESSION);
    out->crc32 = fusa_get_u32_be(frame, FUSA_AT_CRC);
  }
  return ok ? 1 : 0;
}

void wbc_fusa_init(wbc_fusa_t *f, uint32_t n_nodes, double watchdog_s, uint32_t max_stale)
{
  if (f != NULL)
  {
    uint32_t count = n_nodes;

    count = (count > WBC_FUSA_NODES) ? WBC_FUSA_NODES : count;
    (void)memset(f, 0, sizeof(*f));
    f->n_nodes = count;
    f->watchdog_s = fusa_nonneg_d(watchdog_s);
    f->max_stale = max_stale;
    for (uint32_t i = 0U; i < WBC_FUSA_NODES; i++)
    {
      f->pos_lo[i] = -FUSA_PI_D;
      f->pos_hi[i] = FUSA_PI_D;
      f->slew_max[i] = FUSA_SLEW_DEFAULT_D;
      f->kp_max[i] = FUSA_KP_DEFAULT_D;
      f->lim_max[i] = FUSA_LIM_DEFAULT_D;
    }
  }
}

int32_t wbc_fusa_ingest_seq(wbc_fusa_t *f, uint32_t seq)
{
  int32_t accepted = 0;

  const uint32_t delta = (f != NULL) ? (seq - f->last_seq) : 0U;

  if (f == NULL)
  {
    /* no link */
  }
  else if ((f->seq_primed == 0U) || ((delta > 0U) && (delta < FUSA_SEQ_HALF)))
  {
    f->last_seq = seq;
    f->seq_primed = 1U;
    f->rx_ok += 1U;
    accepted = 1;
  }
  else
  {
    f->rx_stale += 1U;
  }
  return accepted;
}

void wbc_fusa_heartbeat(wbc_fusa_t *f)
{
  if (f != NULL)
  {
    f->link_age_s = FUSA_ZERO_D;
  }
}

static void fusa_node_step(wbc_fusa_t *f, uint32_t i, double dt_c, uint64_t run_mask)
{
  const double safe = fusa_pick_d(fusa_finite_d(f->safe_pos[i]), FUSA_ZERO_D, f->safe_pos[i]);
  const double prev = fusa_pick_d(fusa_finite_d(f->out_pos[i]), safe, f->out_pos[i]);
  const double pos_lo = fusa_pick_d(fusa_finite_d(f->pos_lo[i]), -FUSA_PI_D, f->pos_lo[i]);
  const double pos_hi = fusa_pick_d(fusa_finite_d(f->pos_hi[i]), FUSA_PI_D, f->pos_hi[i]);
  const double pos_raw = fusa_pick_d(fusa_finite_d(f->cmd_pos[i]), safe, f->cmd_pos[i]);
  const double pos_bnd = fusa_clamp_d(pos_raw, pos_lo, pos_hi);
  const double step_lim = fusa_nonneg_d(f->slew_max[i]) * dt_c;
  const double pos_next = fusa_clamp_d(pos_bnd, prev - step_lim, prev + step_lim);
  const double kp_raw = fusa_pick_d(fusa_finite_d(f->cmd_kp[i]), FUSA_ZERO_D, f->cmd_kp[i]);
  const double kp_next = fusa_pick_d(run_mask, FUSA_ZERO_D, fusa_clamp_d(kp_raw, FUSA_ZERO_D, fusa_nonneg_d(f->kp_max[i])));
  const double lim_raw = fusa_pick_d(fusa_finite_d(f->cmd_lim[i]), FUSA_ZERO_D, f->cmd_lim[i]);
  const double lim_max = fusa_nonneg_d(f->lim_max[i]);
  const double lim_next = fusa_pick_d(run_mask, FUSA_ZERO_D, fusa_clamp_d(lim_raw, FUSA_ZERO_D, lim_max));
  const double feed_raw = fusa_pick_d(fusa_finite_d(f->cmd_feed[i]), FUSA_ZERO_D, f->cmd_feed[i]);
  const double feed_next = fusa_pick_d(run_mask, FUSA_ZERO_D, fusa_clamp_d(feed_raw, -lim_max, lim_max));

  f->out_pos[i] = fusa_pick_d(run_mask, prev, pos_next);
  f->out_kp[i] = kp_next;
  f->out_lim[i] = lim_next;
  f->out_feed[i] = feed_next;
  f->rtu_pos[i] = fusa_quant_i32(f->out_pos[i], WBC_FUSA_RTU_POS_SCALE);
  f->rtu_kp[i] = fusa_quant_i32(kp_next, WBC_FUSA_RTU_TAU_SCALE);
  f->rtu_feed[i] = fusa_quant_i32(feed_next, WBC_FUSA_RTU_TAU_SCALE);
  f->rtu_lim[i] = fusa_quant_i32(lim_next, WBC_FUSA_RTU_TAU_SCALE);
}

uint32_t wbc_fusa_step(wbc_fusa_t *f, double dt, uint32_t bus_stale, uint32_t estop)
{
  uint32_t sto = 1U;

  if (f != NULL)
  {
    const double   dt_c = fusa_nonneg_d(dt);
    const double   age = f->link_age_s + dt_c;
    const uint32_t wd_trip = (uint32_t)(fusa_lt_d(fusa_nonneg_d(f->watchdog_s), age) & 1ULL);
    const uint32_t stale_trip = (bus_stale > f->max_stale) ? 1U : 0U;
    const uint32_t estop_trip = (estop != 0U) ? 1U : 0U;
    const uint32_t n = (f->n_nodes <= WBC_FUSA_NODES) ? f->n_nodes : WBC_FUSA_NODES;
    uint32_t       run_bit = 0U;
    uint64_t       run_mask = 0ULL;

    f->link_age_s = age;
    f->bus_stale = bus_stale;
    f->estop_flag = estop_trip;
    sto = (wd_trip | stale_trip) | estop_trip;
    f->sto_active = sto;
    run_bit = sto ^ 1U;
    run_mask = 0ULL - (uint64_t)run_bit;

    for (uint32_t i = 0U; i < n; i++)
    {
      fusa_node_step(f, i, dt_c, run_mask);
    }
  }
  return sto;
}
