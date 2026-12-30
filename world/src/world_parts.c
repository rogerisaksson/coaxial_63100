/** world_parts.c - The board's analog front end and A1335 angle sensor in C. */
#include "world_parts.h"
#include "board_units.h"

#include <math.h>
#include <string.h>

/* The converter's codes; the A1335's status and field at rest; the analogue front end as fitted: its rails, V, its
   shunt's volts an ampere, its dividers, ohm, its NTC's beta, K, and its die's diode, V at 30 C and V a kelvin. */
#define PARTS_FULL_CODE 65535.0
#define PARTS_CODES     65536.0
#define A1335_STA       0x8003U
#define A1335_FIELD_DEF 500U
#define AFE_DEF_REF_V   3.3
#define AFE_DEF_RAIL5_V 5.0
#define AFE_DEF_TEMP_C  25.0
#define AFE_DIE_REF_C   30.0
#define AFE_DEF_V_PER_A 0.025
#define AFE_DEF_BUS_TOP 49900.0
#define AFE_DEF_BUS_BOT 2200.0
#define AFE_DEF_NTC_B   3380.0
#define AFE_DEF_VG_TOP  57000.0
#define AFE_DEF_DIE_V30 0.62
#define AFE_DEF_DIE_K   0.002

/* xorshift64*, uniform on (0, 1]. */
static double rng_uniform(uint64_t *rng)
{
  *rng ^= *rng >> 12;
  *rng ^= *rng << 25;
  *rng ^= *rng >> 27;
  return ((double)((*rng * 0x2545F4914F6CDD1DULL) >> 11) + 1.0) / 9007199254740992.0;
}

static double rng_gauss(uint64_t *rng)
{
  const double u1 = rng_uniform(rng);
  const double u2 = rng_uniform(rng);

  return sqrt(-2.0 * log(u1)) * cos(TAU_D * u2);
}

static double afe_mid(const world_afe_t *a)
{
  return a->ref * 0.5;
}

static double afe_phase(const world_afe_t *a, uint8_t leg)
{
  const double gain = a->v_per_a * (1.0 + a->gain_err[leg]);
  const double zero = a->zero_v + a->zero_err[leg];

  return afe_mid(a) + ((zero + (gain * a->amps[leg])) / 2.0);
}

double world_afe_die_volts(const world_afe_t *a, double celsius)
{
  return a->die_at30 + ((celsius - AFE_DIE_REF_C) * a->die_per_k);
}

static double afe_nominal(const world_afe_t *a, world_pin_t pin)
{
  double volts = 0.0;

  switch (pin)
  {
    case WORLD_PIN_U:
      volts = afe_phase(a, 0U);
      break;
    case WORLD_PIN_V:
      volts = afe_phase(a, 1U);
      break;
    case WORLD_PIN_W:
      volts = afe_phase(a, 2U);
      break;
    case WORLD_PIN_DCBUS:
      volts = a->dc * (1.0 + a->bus_err) * a->bus_bottom / (a->bus_top + a->bus_bottom);
      break;
    case WORLD_PIN_NTC:
    {
      const double ohms = a->ntc_r25 * exp(a->ntc_beta * ((1.0 / (a->ntc_c + KELVIN_AT_ZERO_C_D))
                                                          - (1.0 / (AFE_DEF_TEMP_C + KELVIN_AT_ZERO_C_D))));

      volts = a->ref * a->ntc_fixed / (ohms + a->ntc_fixed);
      break;
    }
    case WORLD_PIN_RAIL5:
      volts = a->rail5 * a->r5_bottom / (a->r5_top + a->r5_bottom);
      break;
    case WORLD_PIN_VGATE:
      volts = a->gate * a->gate_bottom / (a->gate_top + a->gate_bottom);
      break;
    case WORLD_PIN_DIE:
      volts = world_afe_die_volts(a, a->die_c);
      break;
    case WORLD_PIN_CLEVEL:
      volts = a->clevel;
      break;
    case WORLD_PIN_CINJ:
      volts = a->cinj;
      break;
    default:
      break;
  }
  return volts;
}

void world_afe_draw(world_afe_t *a, uint32_t seed)
{
  a->seed = (seed != 0U) ? seed : 1U;
  a->rng = a->seed;
  for (uint8_t leg = 0U; leg < 3U; leg++)
  {
    a->gain_err[leg] = rng_gauss(&a->rng) * a->gain_sigma;
    a->zero_err[leg] = rng_gauss(&a->rng) * a->zero_sigma;
  }
  a->bus_err = rng_gauss(&a->rng) * a->bus_sigma;
}

void world_afe_reset(world_afe_t *a)
{
  a->powered = false;
  a->amps[2] = 0.0;
  a->amps[1] = 0.0;
  a->amps[0] = 0.0;
  a->gate = 0.0;
  a->cinj = 0.0;
  a->clevel = 0.0;
  a->dc = 0.0;
  a->die_c = AFE_DEF_TEMP_C;
  a->ntc_c = AFE_DEF_TEMP_C;
  a->rail5 = AFE_DEF_RAIL5_V;
  world_afe_draw(a, a->seed);
}

void world_afe_init(world_afe_t *a)
{
  (void)memset(a, 0, sizeof *a);
  a->ref = AFE_DEF_REF_V;
  a->v_per_a = AFE_DEF_V_PER_A;
  a->bus_top = AFE_DEF_BUS_TOP;
  a->bus_bottom = AFE_DEF_BUS_BOT;
  a->ntc_r25 = 10000.0;
  a->ntc_beta = AFE_DEF_NTC_B;
  a->ntc_fixed = 10000.0;
  a->r5_top = 10000.0;
  a->r5_bottom = 10000.0;
  a->gate_top = AFE_DEF_VG_TOP;
  a->gate_bottom = 10000.0;
  a->die_at30 = AFE_DEF_DIE_V30;
  a->die_per_k = AFE_DEF_DIE_K;
  a->noise = 0.0001;
  a->seed = 0x63100001U;
  world_afe_reset(a);
}

void world_afe_configure(world_afe_t *a, double v_per_a, double zero_v, double gain_sigma,
                         double zero_sigma, double bus_sigma, uint32_t seed)
{
  a->v_per_a = v_per_a;
  a->zero_v = zero_v;
  a->gain_sigma = gain_sigma;
  a->zero_sigma = zero_sigma;
  a->bus_sigma = bus_sigma;
  world_afe_draw(a, seed);
}

double world_afe_volts(world_afe_t *a, world_pin_t pin)
{
  double volts = afe_mid(a);

  if (a->powered)
  {
    volts = afe_nominal(a, pin) + (rng_gauss(&a->rng) * a->noise);
    volts = !(volts >= 0.0) ? 0.0 : ((volts > a->ref) ? a->ref : volts);
  }
  return volts;
}

uint32_t world_afe_code(world_afe_t *a, world_pin_t pin)
{
  const double volts = world_afe_volts(a, pin);
  const double code = (a->ref > 0.0) ? floor((volts / a->ref * PARTS_CODES) + 0.5) : 0.0;

  return !(code >= 0.0) ? 0U : ((code > PARTS_FULL_CODE) ? (uint32_t)PARTS_FULL_CODE : (uint32_t)code);
}

/* ---- Allegro A1335 ------------------------------------------------------------------ */

/* The A1335's 20-bit word, its fields and registers, and the magnet's field as fitted, gauss. */
#define A1335_WORDS         4U
#define A1335_WORD_BITS     5U
#define A1335_WORD_MASK     0x1FU
#define A1335_ADDRESS_SHIFT 12U
#define A1335_DATA_SHIFT    4U
#define A1335_RW_SHIFT      18U
#define A1335_ALL_ONES      0xFFFFFU
#define A1335_COUNTS        4096U
#define A1335_CODE_MAX      4095.0
#define A1335_ANG           0x20U
#define A1335_TSEN          0x28U
#define A1335_FIELD         0x2AU
#define A1335_GAUSS_DEF     380.0
#define A1335_ANG_ID        0x5000U
#define A1335_TSEN_ID       0xF000U
#define A1335_FIELD_ID      0xE000U

void world_a1335_reset(world_a1335_t *a)
{
  a->words = 0U;
  a->command = 0U;
  a->reply = A1335_ALL_ONES;
  a->asked = 0U;
  a->any = false;
}

void world_a1335_open(world_a1335_t *a)
{
  (void)memset(a, 0, sizeof *a);
  a->gauss = A1335_GAUSS_DEF;
  world_a1335_reset(a);
}

static uint16_t a1335_register(const world_a1335_t *a, uint32_t reg, double degrees, double celsius)
{
  uint16_t value = 0U;

  switch (reg)
  {
    case A1335_ANG:
    {
      const double turns = degrees / 360.0;
      const double frac = isfinite(turns) ? (turns - floor(turns)) : 0.0;

      value = (uint16_t)(A1335_ANG_ID
                         | ((unsigned)floor(frac * (double)A1335_COUNTS) & (A1335_COUNTS - 1U)));
      break;
    }
    case A1335_TSEN:
    {
      const double eighths = floor(((celsius + KELVIN_AT_ZERO_C_D) * 8.0) + 0.5);

      value = (uint16_t)(A1335_TSEN_ID
                         | (unsigned)(!(eighths >= 0.0)
                                        ? 0.0
                                        : ((eighths > A1335_CODE_MAX) ? A1335_CODE_MAX : eighths)));
      break;
    }
    case A1335_FIELD:
    {
      const double g = floor(a->gauss + 0.5);

      value = (uint16_t)(A1335_FIELD_ID
                         | (unsigned)(!(g >= 0.0) ? 0.0 : ((g > A1335_CODE_MAX) ? A1335_CODE_MAX : g)));
      break;
    }
    default:
      break;
  }
  return value;
}

/* CRC-4, x^4 + x + 1, seed 0xF, over the 16 data bits MSB first. */
static uint32_t a1335_crc4(uint16_t value)
{
  uint32_t crc = 0xFU;

  for (int bit = 15; bit >= 0; bit--)
  {
    const uint32_t top = ((crc >> 3) & 1U) ^ (((uint32_t)value >> (uint32_t)bit) & 1U);

    crc = ((crc << 1) & 0xFU) ^ ((top != 0U) ? 0x3U : 0U);
  }
  return crc;
}

static void a1335_packet(world_a1335_t *a, uint32_t packet, bool powered, double degrees,
                         double celsius)
{
  const uint32_t reg = (packet >> A1335_ADDRESS_SHIFT) & 0x3FU;
  const bool write = ((packet >> A1335_RW_SHIFT) & 1U) != 0U;

  if (write || !powered)
  {
    a->reply = A1335_ALL_ONES;
  }
  else
  {
    const uint16_t value = a1335_register(a, reg, degrees, celsius);

    a->reply = ((uint32_t)value << A1335_DATA_SHIFT) | a1335_crc4(value);
  }
}

void world_a1335_select(world_a1335_t *a, bool level, bool powered, double degrees, double celsius)
{
  const bool whole = level && (a->words == A1335_WORDS);

  /* the packet a whole command ends answers the one before it */
  if (whole && a->any)
  {
    a1335_packet(a, a->asked, powered, degrees, celsius);
  }
  a->asked = whole ? a->command : a->asked;
  a->any = a->any || whole;
  a->words = 0U;
  a->command = level ? a->command : 0U;
}

uint8_t world_a1335_transmit(world_a1335_t *a, uint8_t word, bool powered)
{
  const uint32_t at = (a->words < A1335_WORDS) ? a->words : (A1335_WORDS - 1U);
  const uint32_t shift = A1335_WORD_BITS * (A1335_WORDS - 1U - at);
  const uint32_t reply = powered ? a->reply : A1335_ALL_ONES;

  a->command = (a->command << A1335_WORD_BITS) | ((uint32_t)word & A1335_WORD_MASK);
  a->words++;
  return (uint8_t)((reply >> shift) & A1335_WORD_MASK);
}

