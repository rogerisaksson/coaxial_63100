/** The bootloader's core on byte arrays: the four port calls over flash in
    128 K sectors and the D2 SRAM the image runs from, a fault that can be
    scripted, the console's last line kept, so
    host/tests/test_boot_core.py can stream an image, drop chunks, kill the
    master, cut the power and read what the node believes. */
#include "boot.h"
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

#define SECTOR_BYTES  BOOT_SECTOR_BYTES
#define FLASH_BYTES   (2U * 1024U * 1024U)
#define FLASH_BASE    BOOT_FLASH_BASE
#define RUN_BASE      BOOT_RUN_BASE
#define RUN_BYTES     BOOT_RUN_BYTES
#define LINE_MAX      120U

static uint8_t   s_flash[FLASH_BYTES];
static uint8_t   s_ram[RUN_BYTES];
static uint32_t  s_erases;               /* flash sector erases */
static uint32_t  s_programs;             /* flash words */
static uint32_t  s_writes;               /* RAM words */
static uint32_t  s_fail_program_at;      /* an address that refuses, 0 for none */
static char      s_said[LINE_MAX];
static boot_layout_t s_layout;

static bool in_ram_span(uint32_t address, uint32_t bytes)
{
  return (address >= RUN_BASE) && (bytes <= RUN_BYTES) && ((address - RUN_BASE) <= (RUN_BYTES - bytes));
}

static bool in_flash_span(uint32_t address, uint32_t bytes)
{
  return (address >= FLASH_BASE) && (bytes <= FLASH_BYTES) && ((address - FLASH_BASE) <= (FLASH_BYTES - bytes));
}

static bool in_ram(uint32_t address)
{
  return in_ram_span(address, 1U);
}

static uint8_t *at_span(uint32_t address, uint32_t bytes)
{
  uint8_t *at = NULL;

  if (in_ram_span(address, bytes))
  {
    at = &s_ram[address - RUN_BASE];
  }
  else if (in_flash_span(address, bytes))
  {
    at = &s_flash[address - FLASH_BASE];
  }
  else
  {
    /* Neither memory holds the whole span. */
  }
  return at;
}

/* RAM erases to 0xFF word by word; flash in whole sectors, counted. */
static bool erase(void *ctx, uint32_t address, uint32_t bytes)
{
  bool ok = true;

  (void)ctx;
  if (bytes != 0U)
  {
    if (in_ram(address))
    {
      const uint32_t rounded = (bytes + BOOT_WORD_BYTES - 1U) & ~(BOOT_WORD_BYTES - 1U);
      uint8_t       *dst = at_span(address, rounded);

      ok = (dst != NULL);
      if (ok)
      {
        (void)memset(dst, 0xFF, rounded);
      }
    }
    else if (in_flash_span(address, bytes))
    {
      const uint32_t first = (address - FLASH_BASE) / SECTOR_BYTES;
      const uint32_t last = (address - FLASH_BASE + bytes - 1U) / SECTOR_BYTES;

      (void)memset(&s_flash[first * SECTOR_BYTES], 0xFF, (last - first + 1U) * SECTOR_BYTES);
      s_erases++;
    }
    else
    {
      ok = false;
    }
  }
  return ok;
}

/* A word writes once: the flash controller refuses a word that is not
   erased, and the harness holds RAM to the same, which is how a test proves
   nothing is written twice. */
static bool program(void *ctx, uint32_t address, const uint8_t *word)
{
  uint8_t *dst = at_span(address, BOOT_WORD_BYTES);
  bool ok = ((s_fail_program_at == 0U) || (address != s_fail_program_at)) && (dst != NULL);

  (void)ctx;
  for (uint32_t i = 0U; ok && (i < BOOT_WORD_BYTES); i++)
  {
    ok = (dst[i] == 0xFFU);
  }
  if (ok)
  {
    (void)memcpy(dst, word, BOOT_WORD_BYTES);
    if (in_ram(address))
    {
      s_writes++;
    }
    else
    {
      s_programs++;
    }
  }
  return ok;
}

static const uint8_t *read(void *ctx, uint32_t address)
{
  (void)ctx;
  return at_span(address, 1U);
}

static void say(void *ctx, const char *line)
{
  (void)ctx;
  (void)strncpy(s_said, line, sizeof(s_said) - 1U);
  s_said[sizeof(s_said) - 1U] = '\0';
}

/* -- what the test drives -------------------------------------------------- */

/* The API test_boot_core.py calls through ctypes, declared where it is defined. */
API void boot_h_reboot(void);
API void boot_h_power_cycle(void);
API void boot_h_reset(uint8_t type, const uint8_t *uid);
API int boot_h_op(uint8_t op, const uint8_t *req, uint16_t len, uint8_t *rsp, uint16_t cap);
API int boot_h_pdu(const uint8_t *req, uint16_t len, uint8_t *rsp, uint16_t cap);
API void boot_h_read(uint32_t address, uint8_t *out, uint32_t n);
API void boot_h_write(uint32_t address, const uint8_t *in, uint32_t n);
API int boot_h_ready(uint32_t bytes, uint32_t crc);
API void boot_h_hand(uint8_t *slot);
API int boot_h_state(void);
API int boot_h_unit(void);
API int boot_h_go(void);
API int boot_h_sends(const uint8_t *frame, uint16_t n);
API int boot_h_terminates(void);
API int boot_h_app_valid(void);
API uint32_t boot_h_erases(void);
API uint32_t boot_h_programs(void);
API uint32_t boot_h_writes(void);
API const char *boot_h_said(void);
API void boot_h_fail_program(uint32_t address);
API uint32_t boot_h_crc32(const uint8_t *data, uint32_t n);

/* A reset: the node from nothing, flash and RAM as they were. */
API void boot_h_reboot(void)
{
  static const boot_port_t s_port = { erase, program, read, say };

  s_erases = 0U;
  s_programs = 0U;
  s_writes = 0U;
  s_fail_program_at = 0U;
  s_said[0] = '\0';
  boot_init(&s_port, NULL, &s_layout);
}

/* A power cycle: RAM comes up as noise, flash as it was. */
API void boot_h_power_cycle(void)
{
  for (uint32_t i = 0U; i < RUN_BYTES; i++)
  {
    s_ram[i] = (uint8_t)((i * 131U) + 7U);
  }
  boot_h_reboot();
}

/* A new part: blank flash, this type, this unique id. */
API void boot_h_reset(uint8_t type, const uint8_t *uid)
{
  (void)memset(s_flash, 0xFF, sizeof(s_flash));
  (void)memset(s_ram, 0x00, sizeof(s_ram));
  s_layout.app_base = RUN_BASE;
  s_layout.app_bytes = RUN_BYTES;
  s_layout.store_base = BOOT_STORE_BASE;
  s_layout.store_bytes = BOOT_STORE_BYTES;
  s_layout.record_base = BOOT_RECORD_BASE;
  s_layout.record_bytes = BOOT_RECORD_BYTES;
  s_layout.type = type;
  (void)memcpy(s_layout.uid, uid, BOOT_UID_BYTES);
  boot_h_reboot();
}

/* One request - the PDU after the device byte - answered; the reply's
   length, 0 for silence. */
API int boot_h_op(uint8_t op, const uint8_t *req, uint16_t len, uint8_t *rsp, uint16_t cap)
{
  rd_t in;
  wr_t out;
  int n = 0;

  rd_init(&in, req, len);
  wr_init(&out, rsp, cap);
  if (boot_op(op, &in, &out) != BOOT_SILENT)
  {
    n = wr_ok(&out) ? (int)wr_len(&out) : -1;
  }
  return n;
}

/* A whole 0x6E request PDU after the function code, as the bootloader's
   link hands it over: boot_pdu's answer. */
API int boot_h_pdu(const uint8_t *req, uint16_t len, uint8_t *rsp, uint16_t cap)
{
  return boot_pdu(req, len, rsp, cap);
}

API void boot_h_read(uint32_t address, uint8_t *out, uint32_t n)
{
  const uint8_t *src = at_span(address, n);

  if (src != NULL)
  {
    (void)memcpy(out, src, n);
  }
}

API void boot_h_write(uint32_t address, const uint8_t *in, uint32_t n)
{
  uint8_t *dst = at_span(address, n);

  if (dst != NULL)
  {
    (void)memcpy(dst, in, n);      /* the debugger's way in: straight to memory */
  }
}

/* The reset's gate with the slot's size and crc; what RAM then holds. */
API int boot_h_ready(uint32_t bytes, uint32_t crc)
{
  return boot_ready(bytes, crc) ? 1 : 0;
}

/* The slot, 32 bytes in and out: what the jump leaves the application. */
API void boot_h_hand(uint8_t *slot)
{
  boot_hand_t hand;

  (void)memcpy((uint8_t *)&hand, slot, sizeof(hand));
  boot_hand_over(&hand);
  (void)memcpy(slot, (const uint8_t *)&hand, sizeof(hand));
}

API int      boot_h_state(void)         { return (int)boot_state(); }
API int      boot_h_unit(void)          { return (int)boot_unit(); }
API int      boot_h_go(void)            { return boot_wants_go() ? 1 : 0; }
API int      boot_h_sends(const uint8_t *frame, uint16_t n) { return boot_sends(frame, n) ? 1 : 0; }
API int      boot_h_terminates(void)    { return boot_terminates() ? 1 : 0; }
API int      boot_h_app_valid(void)     { return boot_app_valid() ? 1 : 0; }
API uint32_t boot_h_erases(void)        { return s_erases; }
API uint32_t boot_h_programs(void)      { return s_programs; }
API uint32_t boot_h_writes(void)        { return s_writes; }
API const char *boot_h_said(void)       { return s_said; }
API void     boot_h_fail_program(uint32_t address) { s_fail_program_at = address; }
API uint32_t boot_h_crc32(const uint8_t *data, uint32_t n)
{
  return boot_crc32(0xFFFFFFFFU, data, n) ^ 0xFFFFFFFFU;
}
