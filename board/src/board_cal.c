/** board_cal.c - The calibration record: scaling, corrections, its flash image. */
#include "board.h"
#include "board_irq.h"
#include "boot.h"

#include "modbus_crc.h"
#include "board_units.h"

#include <stddef.h>
#include <string.h>

#define CAL_MAGIC   0x43583633U   /* 'CX63'; erased flash reads 0xFF */
/* Layout history: 2 supply senses, 4 thermal envelope, 5 dead time, 6 skew,
   7 per-leg nodes, 8 drive, 9 RS485 baud, 10 lookahead, 11 undriven mask,
   12 winding, 13 twenty-node network, 14 identified scales, 15 margin floor
   (nothing identified is kept), 16 application. */
#define CAL_VERSION     16U
#define CAL_VER_PRE_APP 15U
#define CAL_VER_SCALES  14U
#define CAL_VER_TWENTY  13U

#define CAL_FLOOR_AT offsetof(board_cal_t, soa_margin_floor_ppm)
#define CAL_APP_AT   offsetof(board_cal_t, thermal_app)
/* The rates a record may ask of a port, baud; none between them is refused. */
#define CAL_BAUD_MIN 9600U
#define CAL_BAUD_MAX 921600U
/* How far a scale may stand from the schematic's own number, a factor either way: a part fitted for its neighbour - one
   of a phase's two shunts left out doubles it - is within, a slipped digit is not. */
#define CAL_SCALE_BAND 4U
#define CAL_GAIN_PPM_MIN (-1000000)

/* The image written is padded to whole flash words; the record is a few hundred
   bytes against a 128 KB sector. */
#define CAL_IMAGE_BYTES (((sizeof(board_cal_t) + BOARD_FLASH_WORD_BYTES - 1U) / \
                          BOARD_FLASH_WORD_BYTES) * BOARD_FLASH_WORD_BYTES)

static board_cal_t s_cal;

/* Each channel's offset and gain_ppm/1e6 in Q28, laid from the record wherever it changes - zero
   the identity, the row past them an unknown index's: a read an SMULL and a shift, where a 64-bit
   divide ran __udivmoddi4's 40 branches a DAQ sample. */
#define CAL_SCALE_Q 28
#define CAL_ONE_Q   ((int64_t)0x10000000)   /* 1 in Q28 */
#define CAL_HALF_Q  (CAL_ONE_Q / 2)          /* the half a rounding adds */
_Static_assert((1ULL << CAL_SCALE_Q) == (uint64_t)CAL_ONE_Q, "CAL_ONE_Q is one in Q28");
static struct
{
  int32_t offset;
  int32_t gain;
} s_laid[BOARD_CAL_CHANNELS + 1U];

static void lay(void)
{
  const uint32_t masked = Board_IrqHold();

  for (uint32_t i = 0U; i < BOARD_CAL_CHANNELS; i++)
  {
    const int64_t gain = (int64_t)s_cal.chan[i].gain_ppm * CAL_ONE_Q / 1000000;
    const int64_t most = INT32_MAX - CAL_ONE_Q;

    s_laid[i].offset = s_cal.chan[i].offset_raw;
    s_laid[i].gain = (int32_t)((gain < most) ? gain : most);
  }
  Board_IrqRelease(masked);
}

/* Compiled-in defaults: what the schematic says, traced from
   electronics/Coaxial 63100 Schematics.pdf. */
static const board_cal_t CAL_DEFAULTS =
{
  .magic            = CAL_MAGIC,
  .version          = CAL_VERSION,
  .channels         = BOARD_CAL_CHANNELS,

  /* The thermal envelope, centi-degrees C per node in thermal_node_t order:
     driver U/V/W, phase U/V/W, mcu, regulators, afe, board. A leg is judged
     on its FETs' junction: the IAUCN10S7N021's 175 C (Rev 1.2); its
     2EDL8034 sits 8-13 mm off them on the leg's patch, whose laminate holds
     it 20 K under its own 125. */
  .soa_limit_centi  = { 17500, 17500, 17500,      /* driver U, V, W */
                        12500, 12500, 12500,      /* phase  U, V, W */
                        12500, 12500, 12500, 10500,  /* mcu, regs, afe, centre */
                        /* CAL_VERSION 13: the hot swap's FETs are the
                           bridge's part, so its junction limit; the six
                           patches are laminate like the centre; the winding
                           its own 120 (see below), the stator's iron and the
                           rotor's magnets ESTIMATES at the winding's, since
                           a bonded magnet's flux is the first thing lost
                           above it. */
                        12500,                         /* hotswap */
                        10500, 10500, 10500,           /* patch U, V, W */
                        10500, 10500, 10500,           /* left, bottom, right */
                        12000, 12000, 12000 },         /* winding, stator, rotor */
  .soa_throttle_ppm = 900000UL,
  /* Two seconds of reaction window. */
  .soa_lookahead_ms = 2000UL,
  /* The MCU, the regulators and the front end. */
  .soa_undriven_mask = (1UL << BOARD_THERMAL_MCU)
                     | (1UL << BOARD_THERMAL_REGULATORS)
                     | (1UL << BOARD_THERMAL_AFE),
  /* The winding, CAL_VERSION 12. */
  .winding_k_per_w_milli = 2200UL,
  .winding_j_per_k_milli = 180000UL,
  .winding_limit_centi   = 12000,
  .vref_uv          = 3300000UL,      /* U2 REF2033, 3.3 V +/-0.05 % */
  .shunt_uohm       = 3500UL,         /* RU1 || RU2, 7 mohm each */
  .amp_gain_ppm     = 4545455UL,      /* THS4551, Rf 1.5k / Rg 330 */
  .bus_r_top_ohm    = 49900UL,        /* R12 */
  .bus_r_bottom_ohm = 2200UL,         /* R11 */
  .r5_r_top_ohm     = 10000UL,        /* R113 element 2, +5 to PA4 */
  .r5_r_bottom_ohm  = 10000UL,        /* R113 element 1, PA4 to GND */
  .vg_r_top_ohm     = 57000UL,        /* R119 47k + R113 element 3 10k */
  .vg_r_bottom_ohm  = 10000UL,        /* R113 element 4, PA5 to GND */

  /* DTG 15, 63.2 ns: 33.7 shot through dry, 42 did not (bench). */
  .deadtime_ns      = 60UL,

  /* No trim until something is measured. */
  .deadtime_skew    = 0UL,
  .ntc_r25_ohm      = 10000UL,        /* NCU18XH103D60RB */
  .ntc_beta_mk      = 3380000UL,      /* B25/50 = 3380 K, in milli-kelvin */
  .ntc_rfixed_ohm   = 10000UL,        /* R100, ERA-3AEB103V 0.1 % */
  .ntc_t25_ck       = 29815UL,        /* 298.15 K */

  /* The drive, CAL_VERSION 8. */
  .motor_r_uohm             = 50000UL,      /* 50 mohm */
  .motor_ld_nh              = 20000UL,      /* 20 uH */
  .motor_lq_nh              = 25000UL,
  .motor_lambda_uvs         = 5000UL,       /* 5 mV.s */
  .motor_pole_pairs         = 7UL,
  .drv_kp_mv_per_a          = 100UL,
  .drv_ki_v_per_as          = 250UL,
  .drv_l1_milli             = 100UL,
  .drv_l2_milli             = 100000UL,
  .drv_inj_mv               = 0UL,
  .drv_inj_periods          = 1UL,
  .drv_inj_phase_mrad       = 0UL,
  .drv_eps_gain_ua_per_rad  = 0UL,
  .drv_i_max_ma             = 5000UL,
  .drv_i_trip_ma            = 100000UL,     /* the rating */
  .drv_v_frac_ppm           = 950000UL,
  .drv_sign                 = 1UL,
  .drv_w_lo_mrad_s          = 60000UL,
  .drv_w_hi_mrad_s          = 120000UL,
  .drv_dt_step_ma           = 1000UL,
  .drv_dt_mv                = { 0 },
  .drv_sigma_i_ua           = 0UL,
  .drv_trigger_ticks        = 0UL,
  .link_baud                = 115200UL,     /* the number the docs promised */
  /* .chan unnamed, so zero as every member not named here: no offset, no gain trim. */
  .soa_margin_floor_ppm     = BOARD_SOA_MARGIN_FLOOR_PPM,  /* 80 % */
};

/* CRC-16 over everything ahead of the crc field itself. */
static uint16_t cal_crc(const board_cal_t *cal)
{
  return modbus_crc16((const uint8_t *)cal,
                      offsetof(board_cal_t, crc));
}

static bool cal_valid(const board_cal_t *cal)
{
  return (cal->magic == CAL_MAGIC) &&
         (cal->version == CAL_VERSION) &&
         (cal->channels == BOARD_CAL_CHANNELS) &&
         (cal->crc == cal_crc(cal));
}

static bool earlier_matches(const uint8_t *bytes, size_t crc_at)
{
  uint16_t crc = 0U;
  bool     matched = false;

  if ((crc_at + sizeof(crc)) <= BOOT_RECORD_BYTES)
  {
    (void)memcpy((uint8_t *)&crc, &bytes[crc_at], sizeof(crc));
    matched = (crc == modbus_crc16(bytes, crc_at));
  }
  return matched;
}

/** Of a record an earlier version wrote, the bytes kept; 0 for none. */
static size_t cal_earlier(const board_cal_t *stored)
{
  /** The versions a stored record is taken from: the bytes of it kept, where its CRC is. */
  static const struct
  {
    uint32_t version;
    size_t kept;
    size_t crc_at;
  } CAL_EARLIER[] =
  {
    { CAL_VER_PRE_APP, CAL_APP_AT, CAL_APP_AT },
    { CAL_VER_SCALES, CAL_FLOOR_AT, CAL_FLOOR_AT + (4U * sizeof(uint32_t)) },
    { CAL_VER_TWENTY, CAL_FLOOR_AT, CAL_FLOOR_AT },
  };
  const uint8_t *bytes = (const uint8_t *)stored;
  size_t         kept = 0U;

  for (size_t i = 0U; i < (sizeof(CAL_EARLIER) / sizeof(CAL_EARLIER[0])); i++)
  {
    if ((stored->version == CAL_EARLIER[i].version) && (stored->magic == CAL_MAGIC) &&
        (stored->channels == BOARD_CAL_CHANNELS) &&
        earlier_matches(bytes, CAL_EARLIER[i].crc_at))
    {
      kept = CAL_EARLIER[i].kept;
      break;
    }
  }
  return kept;
}

/* Which scalar an id names: the dead-time table's entry, else the record's field at the id's place, none where
   the table holds none. */
static uint32_t *cal_field(uint8_t id)
{
  static uint32_t *const field_of[BOARD_CAL_WINDING_LIMIT_CENTI + 1U] = {
    [BOARD_CAL_VREF_UV] = &s_cal.vref_uv,
    [BOARD_CAL_SHUNT_UOHM] = &s_cal.shunt_uohm,
    [BOARD_CAL_AMP_GAIN_PPM] = &s_cal.amp_gain_ppm,
    [BOARD_CAL_BUS_R_TOP] = &s_cal.bus_r_top_ohm,
    [BOARD_CAL_BUS_R_BOTTOM] = &s_cal.bus_r_bottom_ohm,
    [BOARD_CAL_NTC_R25] = &s_cal.ntc_r25_ohm,
    [BOARD_CAL_NTC_BETA_MK] = &s_cal.ntc_beta_mk,
    [BOARD_CAL_NTC_RFIXED] = &s_cal.ntc_rfixed_ohm,
    [BOARD_CAL_NTC_T25_CK] = &s_cal.ntc_t25_ck,
    [BOARD_CAL_R5_R_TOP] = &s_cal.r5_r_top_ohm,
    [BOARD_CAL_R5_R_BOTTOM] = &s_cal.r5_r_bottom_ohm,
    [BOARD_CAL_VG_R_TOP] = &s_cal.vg_r_top_ohm,
    [BOARD_CAL_VG_R_BOTTOM] = &s_cal.vg_r_bottom_ohm,
    [BOARD_CAL_DEADTIME_NS] = &s_cal.deadtime_ns,
    [BOARD_CAL_DEADTIME_SKEW] = &s_cal.deadtime_skew,
    [BOARD_CAL_LINK_RATE] = &s_cal.link_baud,
    [BOARD_CAL_MOTOR_R_UOHM] = &s_cal.motor_r_uohm,
    [BOARD_CAL_MOTOR_LD_NH] = &s_cal.motor_ld_nh,
    [BOARD_CAL_MOTOR_LQ_NH] = &s_cal.motor_lq_nh,
    [BOARD_CAL_MOTOR_LAMBDA_UVS] = &s_cal.motor_lambda_uvs,
    [BOARD_CAL_MOTOR_POLE_PAIRS] = &s_cal.motor_pole_pairs,
    [BOARD_CAL_DRV_KP_MV_PER_A] = &s_cal.drv_kp_mv_per_a,
    [BOARD_CAL_DRV_KI_V_PER_AS] = &s_cal.drv_ki_v_per_as,
    [BOARD_CAL_DRV_L1_MILLI] = &s_cal.drv_l1_milli,
    [BOARD_CAL_DRV_L2_MILLI] = &s_cal.drv_l2_milli,
    [BOARD_CAL_DRV_INJ_MV] = &s_cal.drv_inj_mv,
    [BOARD_CAL_DRV_INJ_PERIODS] = &s_cal.drv_inj_periods,
    [BOARD_CAL_DRV_INJ_PHASE_MRAD] = &s_cal.drv_inj_phase_mrad,
    [BOARD_CAL_DRV_EPS_GAIN_UA_PER_RAD] = &s_cal.drv_eps_gain_ua_per_rad,
    [BOARD_CAL_DRV_I_MAX_MA] = &s_cal.drv_i_max_ma,
    [BOARD_CAL_DRV_I_TRIP_MA] = &s_cal.drv_i_trip_ma,
    [BOARD_CAL_DRV_V_FRAC_PPM] = &s_cal.drv_v_frac_ppm,
    [BOARD_CAL_DRV_SIGN] = &s_cal.drv_sign,
    [BOARD_CAL_DRV_W_LO_MRAD_S] = &s_cal.drv_w_lo_mrad_s,
    [BOARD_CAL_DRV_W_HI_MRAD_S] = &s_cal.drv_w_hi_mrad_s,
    [BOARD_CAL_DRV_DT_STEP_MA] = &s_cal.drv_dt_step_ma,
    [BOARD_CAL_DRV_SIGMA_I_UA] = &s_cal.drv_sigma_i_ua,
    [BOARD_CAL_DRV_TRIGGER_TICKS] = &s_cal.drv_trigger_ticks,
    [BOARD_CAL_WINDING_K_MILLI] = &s_cal.winding_k_per_w_milli,
    [BOARD_CAL_WINDING_J_MILLI] = &s_cal.winding_j_per_k_milli,
    /* signed in the record, a u32 on the wire and here: every signed parameter's two's-complement carriage */
    [BOARD_CAL_WINDING_LIMIT_CENTI] = (uint32_t *)&s_cal.winding_limit_centi,
  };
  uint32_t *field = NULL;
  if ((id >= BOARD_CAL_DRV_DT_MV) && (id < (BOARD_CAL_DRV_DT_MV + 8U)))
  {
    field = &s_cal.drv_dt_mv[id - BOARD_CAL_DRV_DT_MV];
  }
  else if (id <= BOARD_CAL_WINDING_LIMIT_CENTI)
  {
    field = field_of[id];
  }
  else
  {
    /* no scalar of that id */
  }
  return field;
}

/* The schematic's own number for each scalar a record is held to; none for one judged where it is used. */
static const uint32_t *cal_own(uint8_t id)
{
  static const uint32_t *const own_of[BOARD_CAL_PARAM_COUNT] = {
    [BOARD_CAL_VREF_UV] = &CAL_DEFAULTS.vref_uv,
    [BOARD_CAL_SHUNT_UOHM] = &CAL_DEFAULTS.shunt_uohm,
    [BOARD_CAL_AMP_GAIN_PPM] = &CAL_DEFAULTS.amp_gain_ppm,
    [BOARD_CAL_BUS_R_TOP] = &CAL_DEFAULTS.bus_r_top_ohm,
    [BOARD_CAL_BUS_R_BOTTOM] = &CAL_DEFAULTS.bus_r_bottom_ohm,
    [BOARD_CAL_NTC_R25] = &CAL_DEFAULTS.ntc_r25_ohm,
    [BOARD_CAL_NTC_BETA_MK] = &CAL_DEFAULTS.ntc_beta_mk,
    [BOARD_CAL_NTC_RFIXED] = &CAL_DEFAULTS.ntc_rfixed_ohm,
    [BOARD_CAL_NTC_T25_CK] = &CAL_DEFAULTS.ntc_t25_ck,
    [BOARD_CAL_R5_R_TOP] = &CAL_DEFAULTS.r5_r_top_ohm,
    [BOARD_CAL_R5_R_BOTTOM] = &CAL_DEFAULTS.r5_r_bottom_ohm,
    [BOARD_CAL_VG_R_TOP] = &CAL_DEFAULTS.vg_r_top_ohm,
    [BOARD_CAL_VG_R_BOTTOM] = &CAL_DEFAULTS.vg_r_bottom_ohm,
    [BOARD_CAL_DRV_I_MAX_MA] = &CAL_DEFAULTS.drv_i_max_ma,
    [BOARD_CAL_DRV_I_TRIP_MA] = &CAL_DEFAULTS.drv_i_trip_ma,
    [BOARD_CAL_LINK_RATE] = &CAL_DEFAULTS.link_baud,
    [BOARD_CAL_WINDING_K_MILLI] = &CAL_DEFAULTS.winding_k_per_w_milli,
    [BOARD_CAL_WINDING_J_MILLI] = &CAL_DEFAULTS.winding_j_per_k_milli,
  };

  return (id < BOARD_CAL_PARAM_COUNT) ? own_of[id] : NULL;
}

/** Whether scalar `id` may be `value` on this board. A scale - a part of the schematic's the currents, voltages and
    temperatures are read by, a divisor or a factor somewhere - within CAL_SCALE_BAND of its own either way. The
    reference's clamp and the trip no more than the board's rating: past it the trip that guards the bridge would guard
    nothing. The pair's rate as the port takes it: below it the silences stop fitting the deadman's numbers, above it
    nothing on this bench has been measured. Any other - a motor's own, a gain, a trim, zero with no skew or the
    injection off - judged where it is used. */
static bool cal_within(uint8_t id, uint32_t value)
{
  const uint32_t *own = cal_own(id);
  bool within = true;

  if ((own != NULL) && (id <= BOARD_CAL_VG_R_BOTTOM))
  {
    within = (value >= (*own / CAL_SCALE_BAND)) && (value <= (*own * CAL_SCALE_BAND));
  }
  else if (id == BOARD_CAL_DRV_I_TRIP_MA)
  {
    within = (value != 0U) && (value <= CAL_DEFAULTS.drv_i_trip_ma);
  }
  else if (id == BOARD_CAL_DRV_I_MAX_MA)
  {
    within = (value <= CAL_DEFAULTS.drv_i_trip_ma);
  }
  else if (id == BOARD_CAL_LINK_RATE)
  {
    within = (value >= CAL_BAUD_MIN) && (value <= CAL_BAUD_MAX);
  }
  else if ((id == BOARD_CAL_WINDING_K_MILLI) || (id == BOARD_CAL_WINDING_J_MILLI))
  {
    within = (value != 0U);
  }
  else
  {
    /* Judged where it is used. */
  }
  return within;
}

/** Whether a node's limit may be `limit_centi`: lowered as wished, raised to the schematic's at the most, the part's
    own. */
static bool limit_within(uint8_t node, int32_t limit_centi)
{
  return (limit_centi > 0) && (limit_centi <= CAL_DEFAULTS.soa_limit_centi[node]);
}

static void judge_channels(void)
{
  for (uint8_t i = 0U; i < BOARD_CAL_CHANNELS; i++)
  {
    if (s_cal.chan[i].gain_ppm <= CAL_GAIN_PPM_MIN)
    {
      s_cal.chan[i].gain_ppm = 0;
    }
  }
  if ((s_cal.soa_throttle_ppm == 0U) || (s_cal.soa_throttle_ppm >= PPM_WHOLE))
  {
    s_cal.soa_throttle_ppm = CAL_DEFAULTS.soa_throttle_ppm;
  }
  if ((s_cal.soa_margin_floor_ppm == 0U) || (s_cal.soa_margin_floor_ppm > PPM_WHOLE))
  {
    s_cal.soa_margin_floor_ppm = CAL_DEFAULTS.soa_margin_floor_ppm;
  }
}

/** A record read back is judged as one written is: a number past its bound - an older firmware took any - gives way to
    the schematic's own. */
static void cal_judge(void)
{
  for (uint8_t id = 0U; id < BOARD_CAL_PARAM_COUNT; id++)
  {
    const uint32_t *own = cal_own(id);
    uint32_t *field = cal_field(id);

    if ((field != NULL) && (own != NULL) && !cal_within(id, *field))
    {
      *field = *own;
    }
  }
  for (uint8_t node = 0U; node < (uint8_t)BOARD_THERMAL_NODES; node++)
  {
    if (!limit_within(node, s_cal.soa_limit_centi[node]))
    {
      s_cal.soa_limit_centi[node] = CAL_DEFAULTS.soa_limit_centi[node];
    }
  }
  judge_channels();
  s_cal.crc = cal_crc(&s_cal);
}

/** Take a stored record into RAM: this version whole, an earlier one's kept bytes over
    the defaults. */
static bool cal_take(const board_cal_t *stored)
{
  const size_t kept = cal_earlier(stored);
  bool         taken = false;

  if (cal_valid(stored))
  {
    s_cal = *stored;
    cal_judge();
    lay();
    taken = true;
  }
  else if (kept > 0U)
  {
    s_cal = CAL_DEFAULTS;
    (void)memcpy(&s_cal, stored, kept);
    s_cal.version = CAL_VERSION;
    cal_judge();
    lay();
    taken = true;
  }
  else
  {
    /* Neither this version nor one kept: nothing taken. */
  }
  return taken;
}

void Board_CalInit(void)
{
  if (!cal_take(Board_FlashRecord()))
  {
    /* Never written, or written by an older layout, or corrupted. */
    s_cal = CAL_DEFAULTS;
    s_cal.crc = cal_crc(&s_cal);
    lay();
  }
}

const board_cal_t *Board_Cal(void)
{
  return &s_cal;
}

bool Board_CalStored(void)
{
  const board_cal_t *stored = Board_FlashRecord();

  return cal_valid(stored) || (cal_earlier(stored) > 0U);
}

void Board_CalDefaults(void)
{
  s_cal = CAL_DEFAULTS;
  s_cal.crc = cal_crc(&s_cal);
  lay();
}

bool Board_CalLoad(void)
{
  return cal_take(Board_FlashRecord());
}

bool Board_CalSave(void)
{
  _Alignas(BOARD_FLASH_WORD_BYTES) uint8_t image[CAL_IMAGE_BYTES];

  s_cal.crc = cal_crc(&s_cal);

  /* Pad with 0xFF, which is what an erased cell reads, so the tail of the
     last flash word is indistinguishable from never having been written. */
  (void)memset(image, 0xFF, sizeof(image));
  (void)memcpy(image, (const uint8_t *)&s_cal, sizeof(s_cal));

  /* Read it back rather than trust the programmer's return: a save that
     reports success and left the sector unreadable is the failure this whole
     record exists to survive. */
  return Board_FlashRecordWrite(image, (uint32_t)sizeof(image)) &&
         cal_valid(Board_FlashRecord());
}

bool Board_CalSetParam(uint8_t id, uint32_t value)
{
  uint32_t *field = cal_field(id);
  bool set = false;

  if ((field != NULL) && cal_within(id, value))
  {
    *field = value;
    set = true;
  }
  return set;
}

bool Board_CalGetParam(uint8_t id, uint32_t *value)
{
  const uint32_t *field = cal_field(id);
  bool            got = false;

  if ((field != NULL) && (value != NULL))
  {
    *value = *field;
    got = true;
  }
  return got;
}

bool Board_CalSetLimit(uint8_t node, int32_t limit_centi)
{
  bool set = false;

  if ((node < (uint8_t)BOARD_THERMAL_NODES) && limit_within(node, limit_centi))
  {
    s_cal.soa_limit_centi[node] = limit_centi;
    s_cal.crc = cal_crc(&s_cal);
    set = true;
  }
  return set;
}

bool Board_CalSetThrottle(uint32_t ppm)
{
  bool set = false;

  if ((ppm != 0U) && (ppm < PPM_WHOLE))
  {
    s_cal.soa_throttle_ppm = ppm;
    s_cal.crc = cal_crc(&s_cal);
    set = true;
  }
  return set;
}

bool Board_CalSetWinding(int32_t limit_centi, uint32_t k_per_w_milli,
                         uint32_t j_per_k_milli)
{
  bool set = false;

  /* A zero ceiling disables the winding and is allowed; the two constants
     divide the step and are not. */
  if ((limit_centi >= 0) && (k_per_w_milli != 0U) && (j_per_k_milli != 0U))
  {
    s_cal.winding_limit_centi = limit_centi;
    s_cal.winding_k_per_w_milli = k_per_w_milli;
    s_cal.winding_j_per_k_milli = j_per_k_milli;
    s_cal.crc = cal_crc(&s_cal);
    set = true;
  }
  return set;
}

bool Board_CalSetThermalNode(uint8_t node, uint32_t capacity_milli,
                             uint32_t to_ambient_milli)
{
  bool set = false;

  if (node < (uint8_t)BOARD_THERMAL_NODES)
  {
    s_cal.thermal_node[node].capacity_milli = capacity_milli;
    s_cal.thermal_node[node].to_ambient_milli = to_ambient_milli;
    s_cal.crc = cal_crc(&s_cal);
    set = true;
  }
  return set;
}

bool Board_CalSetThermalEdge(uint8_t edge, uint32_t k_per_w_milli)
{
  bool set = false;

  if (edge < (uint8_t)BOARD_THERMAL_EDGES)
  {
    s_cal.thermal_edge_milli[edge] = k_per_w_milli;
    s_cal.crc = cal_crc(&s_cal);
    set = true;
  }
  return set;
}

bool Board_CalSetThermalBulk(uint32_t to_ambient_milli,
                             uint32_t capacity_milli)
{
  s_cal.thermal_to_ambient_milli = to_ambient_milli;
  s_cal.thermal_capacity_milli = capacity_milli;
  s_cal.crc = cal_crc(&s_cal);
  return true;
}

bool Board_CalSetMarginFloor(uint32_t ppm)
{
  bool set = false;

  /* Zero would put every ceiling at the reference the moment the board
     booted and trip the stage on its first sample; above the span is a
     margin the record's own ceilings do not have. */
  if ((ppm != 0U) && (ppm <= PPM_WHOLE))
  {
    s_cal.soa_margin_floor_ppm = ppm;
    s_cal.crc = cal_crc(&s_cal);
    set = true;
  }
  return set;
}

bool Board_CalSetApplication(uint32_t app)
{
  s_cal.thermal_app = app;
  s_cal.crc = cal_crc(&s_cal);
  return true;
}

bool Board_CalSetChannel(uint8_t index, int32_t offset_raw, int32_t gain_ppm)
{
  bool set = false;

  /* A gain trim of -1e6 ppm is a scale factor of zero, and everything below
     it changes the sign of the reading. */
  if ((index < BOARD_CAL_CHANNELS) && (gain_ppm > CAL_GAIN_PPM_MIN))
  {
    s_cal.chan[index].offset_raw = offset_raw;
    s_cal.chan[index].gain_ppm = gain_ppm;
    lay();
    set = true;
  }
  return set;
}

bool Board_CalChannel(uint8_t index, int32_t *offset_raw, int32_t *gain_ppm)
{
  bool known = false;

  if ((index < BOARD_CAL_CHANNELS) && (offset_raw != NULL) &&
      (gain_ppm != NULL))
  {
    *offset_raw = s_cal.chan[index].offset_raw;
    *gain_ppm = s_cal.chan[index].gain_ppm;
    known = true;
  }
  return known;
}

int32_t Board_CalApply(uint8_t index, int32_t raw)
{
  const uint8_t k = (index < BOARD_CAL_CHANNELS) ? index : (uint8_t)BOARD_CAL_CHANNELS;
  const int64_t scaled = ((int64_t)raw - (int64_t)s_laid[k].offset)
                         * ((int64_t)s_laid[k].gain + CAL_ONE_Q);
  /* The answer is the rounded product's bits 28 to 59: an unsigned shift leaves them where an
     arithmetic one does, the sign that one fills in landing above the 32 kept. A division would
     round toward zero instead. */
  const uint64_t rounded = (uint64_t)scaled + (uint64_t)CAL_HALF_Q;

  return (int32_t)(uint32_t)(rounded >> CAL_SCALE_Q);
}
