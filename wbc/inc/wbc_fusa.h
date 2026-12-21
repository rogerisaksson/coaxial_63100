/** wbc_fusa.h - Hard-RT FuSa supervisor and authenticated Ethernet wire framing for the
    Soft-RT FuSta -> Hard-RT FuSa -> Coaxial 63100 (STM32H753) control chain.

    All arrays sit in 64-byte cache-line-aligned Structure-of-Arrays (SoA) columns.
    The cyclic pass runs branchlessly with IEEE-754 sign-bit masks, scrubs NaN/Inf, enforces
    position/slew/stiffness/torque envelopes, trips ISO 13849 Safe Torque Off (STO) on link
    watchdog loss, bus staleness, or E-stop, and quantizes the four 32-bit Modbus RTU register
    banks matching wbc_sil.c bit-for-bit. */
#ifndef WBC_FUSA_H
#define WBC_FUSA_H

#include <stddef.h>
#include <stdint.h>

#define WBC_FUSA_LINE     64U
#define WBC_FUSA_NODES    32U
#define WBC_FUSA_MAGIC    0x46535441U
#define WBC_FUSA_VER      1U
/* Wire header (20 B) + chunk descriptor (4 B), tail pad words, and exact 65-cache-line state size (B). */
#define WBC_FUSA_HDR_B     20U
#define WBC_FUSA_CHUNK_B   4U
#define WBC_FUSA_FULL_HDR  24U
#define WBC_FUSA_PAD_WORDS 2U
#define WBC_FUSA_STATE_B   4160U

#define WBC_FUSA_KIND_BIND  1U
#define WBC_FUSA_KIND_STATE 2U
#define WBC_FUSA_KIND_SHOWN 3U
#define WBC_FUSA_KIND_PING  4U
#define WBC_FUSA_KIND_PONG  5U
#define WBC_FUSA_KIND_CMD   6U

#define WBC_FUSA_FLAG_STO   0x0001U
#define WBC_FUSA_FLAG_ESTOP 0x0002U

/* Modbus RTU register scales (urad, mN m) and signed int32 saturation bound matching wbc_sil.c. */
#define WBC_FUSA_RTU_POS_SCALE  1000000.0
#define WBC_FUSA_RTU_TAU_SCALE  1000.0
#define WBC_FUSA_RTU_I32_BOUND  2147483000.0

typedef struct
{
  uint32_t magic;
  uint8_t  ver;
  uint8_t  kind;
  uint16_t flags;
  uint32_t seq;
  uint32_t session_id;
  uint32_t crc32;
} wbc_fusa_hdr_t;

typedef struct
{
  _Alignas(WBC_FUSA_LINE) double pos_lo[WBC_FUSA_NODES];
  double   pos_hi[WBC_FUSA_NODES];
  double   slew_max[WBC_FUSA_NODES];
  double   kp_max[WBC_FUSA_NODES];
  double   lim_max[WBC_FUSA_NODES];
  double   safe_pos[WBC_FUSA_NODES];
  double   cmd_pos[WBC_FUSA_NODES];
  double   cmd_feed[WBC_FUSA_NODES];
  double   cmd_kp[WBC_FUSA_NODES];
  double   cmd_lim[WBC_FUSA_NODES];
  double   out_pos[WBC_FUSA_NODES];
  double   out_feed[WBC_FUSA_NODES];
  double   out_kp[WBC_FUSA_NODES];
  double   out_lim[WBC_FUSA_NODES];
  int32_t  rtu_pos[WBC_FUSA_NODES];
  int32_t  rtu_kp[WBC_FUSA_NODES];
  int32_t  rtu_feed[WBC_FUSA_NODES];
  int32_t  rtu_lim[WBC_FUSA_NODES];
  double   link_age_s;
  double   watchdog_s;
  uint32_t n_nodes;
  uint32_t max_stale;
  uint32_t bus_stale;
  uint32_t estop_flag;
  uint32_t sto_active;
  uint32_t last_seq;
  uint32_t seq_primed;
  uint32_t rx_ok;
  uint32_t rx_bad_crc;
  uint32_t rx_stale;
  uint32_t pad_[WBC_FUSA_PAD_WORDS];
} wbc_fusa_t;

_Static_assert((offsetof(wbc_fusa_t, pos_lo) % (size_t)WBC_FUSA_LINE) == 0U, "pos_lo aligned");
_Static_assert((offsetof(wbc_fusa_t, out_pos) % (size_t)WBC_FUSA_LINE) == 0U, "out_pos aligned");
_Static_assert((offsetof(wbc_fusa_t, rtu_pos) % (size_t)WBC_FUSA_LINE) == 0U, "rtu_pos aligned");
_Static_assert((offsetof(wbc_fusa_t, rtu_feed) % (size_t)WBC_FUSA_LINE) == 0U, "rtu_feed aligned");
_Static_assert((sizeof(wbc_fusa_t) % (size_t)WBC_FUSA_LINE) == 0U, "wbc_fusa_t whole lines");
_Static_assert(sizeof(wbc_fusa_t) == (size_t)WBC_FUSA_STATE_B, "wbc_fusa_t exact 65 lines");

/** IEEE 802.3 reflected CRC-32 computed via a 64-byte cache-resident nibble table. */
uint32_t wbc_fusa_crc32(const uint8_t *data, size_t len);

/** Pack a 20-byte big-endian FuSta/FuSa header + CRC-32 over header[0..15] and `payload[0..plen]`. */
int32_t wbc_fusa_pack_hdr(const wbc_fusa_hdr_t *hdr, const uint8_t *payload, size_t plen,
                          uint8_t *out, size_t out_cap);

/** Validate magic, version, and CRC-32 over `frame[0..flen]`; return 1 when valid, 0 otherwise. */
int32_t wbc_fusa_unpack_hdr(const uint8_t *frame, size_t flen, wbc_fusa_hdr_t *out);

/** Initialize `f` for `n_nodes` (clamped to WBC_FUSA_NODES) with safe defaults and `watchdog_s`. */
void wbc_fusa_init(wbc_fusa_t *f, uint32_t n_nodes, double watchdog_s, uint32_t max_stale);

/** Accept a fresh sequence number (modular uint32 window); return 1 when newer, 0 when stale/replay. */
int32_t wbc_fusa_ingest_seq(wbc_fusa_t *f, uint32_t seq);

/** Reset link watchdog age to zero upon verified FuSta heartbeat or frame receipt. */
void wbc_fusa_heartbeat(wbc_fusa_t *f);

/** Run one branchless SoA FuSa supervision pass over all `n_nodes` and quantize STM32 RTU registers. */
uint32_t wbc_fusa_step(wbc_fusa_t *f, double dt, uint32_t bus_stale, uint32_t estop);

#endif /* WBC_FUSA_H */
