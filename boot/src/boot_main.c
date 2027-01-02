/** boot_main.c - Bootloader hardware: pins, clocks, USARTs, flash, RTU loop, jump. */
#include "boot.h"
#include "boot_hw.h"
#include "boot_map.h"
#include "cmd.h"
#include "modbus_rtu.h"
#include "modbus_slave.h"
#include "stm32h7xx.h"

#include <string.h>

/* -- what this bootloader is built for ------------------------------------- */

#ifndef BOOT_BOARD
#define BOOT_BOARD  BOOT_TYPE_COAXIAL_63100
#endif

#define TICKS_PER_US          BOOT_TICKS_PER_US
#define TICKS_PER_MS          BOOT_TICKS_PER_MS

#define BOOT_BAUD             10000000U
#define CONSOLE_BAUD          115200U     /**< the ST-Link's port: Modbus, as the application's */
#define PORTS                 3U          /**< two RS485 segments and the ST-Link's port */

/** The bootloader's own windows. */
#define HOLD_MS               300U    /**< a valid application waits this long for a hold */
#define GO_SETTLE_MS          20U     /**< after go: the last reply out, then the jump */

/** The flash controller: the bank keys, the sector size, the bank split. */
#define FLASH_KEY1            0x45670123U
#define FLASH_KEY2            0xCDEF89ABU
#define FLASH_BANK_BYTES      0x100000U
#define FLASH_SECTOR_BYTES    BOOT_SECTOR_BYTES
#define FLASH_SR_ERRORS       (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR \
                               | FLASH_SR_INCERR | FLASH_SR_OPERR | FLASH_SR_RDPERR \
                               | FLASH_SR_RDSERR | FLASH_SR_SNECCERR | FLASH_SR_DBECCERR)
#define FLASH_WORD_U32        (BOOT_WORD_BYTES / 4U)
/** The longest one flash operation may take, ms, by the DWT clock, set between two limits.
    Below: a 128 KB sector's erase at the word parallelism FLASH_CR_PSIZE_1 sets (RM0433 Rev 8, FLASH_CR
    PSIZE 10), t_ERASE128KB max 2.2 s for x32 in DS12117 Rev 10 Table 139 for device revision V (Table 42,
    revision Y's copy, the same), guaranteed by characterization at TJ -40 to 125 C; a word's program,
    t_prog max 260 us there, is far inside it. Measured on this board: 1.0 s a sector.
    Above: the host's whole persist, 15 s (coaxial/devices/boot.py SEAL_S 3 + PERSIST_S 12), less the work
    before its last wait at the worst - the largest image's three sectors erased at 2.2 s each and its
    288 KB and seal programmed at 260 us a 32-byte word, 9.0 s: 6.0 s, so a failing reply still reaches it.
    The bound splits that span evenly by ratio, sqrt(2.2 s x 6.0 s): 1.65 times over the maximum and
    under the host's limit alike. On HSI, should the PLL not lock, the count runs 2.5 times longer, but the
    UARTs' rates are then wrong too and no host asks for a write. */
#define FLASH_OP_MS           3634U

/** The MCU's unique id, three words. */
#define UID_WORDS             3U

#define board_of              boot_board_of
#define ticks                 boot_ticks
#define elapsed_ms            boot_elapsed_ms
#define dwt_init              boot_dwt_init
#define clocks_up             boot_clocks_up
#define clocks_down           boot_clocks_down
#define pin_set               boot_pin_set
#define pins_up               boot_pins_up
#define usart_up              boot_usart_up
#define usart_send            boot_usart_send
#define usart_drop_echo       boot_usart_drop_echo

_Static_assert(((uint32_t)BOOT_BOARD == BOOT_TYPE_COAXIAL_63100)
               || ((uint32_t)BOOT_BOARD == BOOT_TYPE_COAXIAL_63020),
               "boot_main.c has pin tables for coaxial_63100 and coaxial_63020 only");

/* -- the state ------------------------------------------------------------- */

/** The handover slot, in section .boot_hand: each image, this and the application, keeps its own (boot.h's type). */
__attribute__((section(".boot_hand")))
static boot_hand_t boot_hand;

static struct
{
  const board_t   *board;
  mb_slave_t       slave;
  mb_data_model_t  model;
  mb_rtu_t         rtu[PORTS];
  USART_TypeDef   *usart[PORTS];
  boot_layout_t    layout;
  uint8_t          flash_word[BOOT_WORD_BYTES];
  uint32_t         go_at;
  bool             going;
} s;

/* -- the console ----------------------------------------------------------- */

/** The ST-Link's port carries Modbus, so a line of text would land inside a
    host's frame: the core's words go nowhere here; `state` says it all. */
static void say(void *ctx, const char *line)
{
  (void)ctx;
  (void)line;
}

/* -- the flash controller -------------------------------------------------- */

typedef struct
{
  volatile uint32_t *keyr;
  volatile uint32_t *cr;
  volatile uint32_t *sr;
  volatile uint32_t *ccr;
  uint32_t           base;
} bank_t;

static bank_t bank_of(uint32_t address)
{
  bank_t b;

  if (address < (FLASH_BANK1_BASE + FLASH_BANK_BYTES))
  {
    b.keyr = &FLASH->KEYR1;
    b.cr = &FLASH->CR1;
    b.sr = &FLASH->SR1;
    b.ccr = &FLASH->CCR1;
    b.base = FLASH_BANK1_BASE;
  }
  else
  {
    b.keyr = &FLASH->KEYR2;
    b.cr = &FLASH->CR2;
    b.sr = &FLASH->SR2;
    b.ccr = &FLASH->CCR2;
    b.base = FLASH_BANK2_BASE;
  }
  return b;
}

static void bank_unlock(const bank_t *b)
{
  if ((*b->cr & FLASH_CR_LOCK) != 0U)
  {
    *b->keyr = FLASH_KEY1;
    *b->keyr = FLASH_KEY2;
  }
}

/** Waits for the bank, FLASH_OP_MS at most by the DWT clock, then answers
    whether the operation was clean; every error flag is cleared on the way,
    so the next one starts fresh. */
static bool bank_done(const bank_t *b)
{
  const uint32_t since = ticks();
  bool late = false;

  while (((*b->sr & (FLASH_SR_QW | FLASH_SR_BSY)) != 0U) && !late)
  {
    late = elapsed_ms(since, FLASH_OP_MS);
  }
  const bool busy = ((*b->sr & (FLASH_SR_QW | FLASH_SR_BSY)) != 0U);
  const bool clean = !busy && ((*b->sr & FLASH_SR_ERRORS) == 0U);

  *b->ccr = FLASH_SR_ERRORS | FLASH_SR_EOP;
  return clean;
}

static bool sector_erase(uint32_t address)
{
  const bank_t b = bank_of(address);
  const uint32_t sector = (address - b.base) / FLASH_SECTOR_BYTES;
  bool ok = false;

  bank_unlock(&b);
  if (bank_done(&b))
  {
    *b.cr = FLASH_CR_SER | FLASH_CR_PSIZE_1 | (sector << FLASH_CR_SNB_Pos);
    *b.cr |= FLASH_CR_START;
    __DSB();
    ok = bank_done(&b);
  }
  *b.cr = FLASH_CR_LOCK;
  return ok;
}

/** boot_port_t.erase: every sector the range touches. */
static bool flash_erase(void *ctx, uint32_t address, uint32_t bytes)
{
  const uint32_t last = (address + (bytes - 1U)) & ~(FLASH_SECTOR_BYTES - 1U);
  const uint32_t first = address & ~(FLASH_SECTOR_BYTES - 1U);
  const uint32_t sectors = (bytes != 0U) ? (((last - first) / FLASH_SECTOR_BYTES) + 1U) : 0U;
  bool ok = true;

  (void)ctx;
  for (uint32_t k = 0U; ok && (k < sectors); k++)
  {
    ok = sector_erase(first + (k * FLASH_SECTOR_BYTES));
  }
  return ok;
}

/** Reads one 256-bit flash word at `base` with data BusFaults ignored under
    FAULTMASK, returning false and clearing ECC/bus fault flags if a torn
    write or erase raised a double-bit ECC error (RM0433 4.3.9). */
static bool flash_probe(uint32_t base, uint32_t *words)
{
  const bank_t b = bank_of(base);
  const volatile uint32_t *src = boot_words_at(base);
  const uint32_t ccr = SCB->CCR;

  *b.ccr = FLASH_SR_ERRORS;
  SCB->CCR = ccr | SCB_CCR_BFHFNMIGN_Msk;
  __DSB();
  __ISB();
  __set_FAULTMASK(1);
  for (uint32_t i = 0U; i < FLASH_WORD_U32; i++)
  {
    words[i] = src[i];
  }
  __DSB();
  __ISB();
  __set_FAULTMASK(0);
  SCB->CCR = ccr;

  const bool clean = ((*b.sr & (FLASH_SR_DBECCERR | FLASH_SR_RDSERR | FLASH_SR_RDPERR)) == 0U);

  if (!clean)
  {
    *b.ccr = FLASH_SR_ERRORS;
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;
  }
  return clean;
}

#define FLASH_ERASED 0xFFFFFFFFU   /* a word of the flash nothing was programmed in */

/** The 256-bit `word` programmed at `address`, which reads erased. */
static bool word_programmed(uint32_t address, const uint8_t *word)
{
  const bank_t b = bank_of(address);
  volatile uint32_t *dst = boot_words_at(address);
  uint32_t src[FLASH_WORD_U32];
  bool ok = false;

  (void)memcpy((uint8_t *)src, word, sizeof(src));
  bank_unlock(&b);
  if (bank_done(&b))
  {
    *b.cr = FLASH_CR_PG | FLASH_CR_PSIZE_1;
    for (uint32_t i = 0U; i < FLASH_WORD_U32; i++)
    {
      dst[i] = src[i];
    }
    __DSB();
    ok = bank_done(&b);
  }
  *b.cr = FLASH_CR_LOCK;
  return ok;
}

/** boot_port_t.program: one 256-bit word, at a word-aligned address that
    reads erased - the controller programs a word once, and the core never
    asks twice, but the harness refuses the second write and so does this. */
static bool flash_program(void *ctx, uint32_t address, const uint8_t *word)
{
  uint32_t existing[FLASH_WORD_U32] = {0};
  const bool read = ((address % BOOT_WORD_BYTES) == 0U) && flash_probe(address, existing);
  uint32_t erased = read ? FLASH_ERASED : 0U;

  (void)ctx;
  for (uint32_t i = 0U; i < FLASH_WORD_U32; i++)
  {
    erased &= existing[i];
  }
  return (erased == FLASH_ERASED) && word_programmed(address, word);
}

static const uint8_t *flash_read(void *ctx, uint32_t address)
{
  const uint32_t base = address & ~(BOOT_WORD_BYTES - 1U);
  uint32_t words[FLASH_WORD_U32];

  (void)ctx;
  if (!flash_probe(base, words))
  {
    (void)memset(s.flash_word, 0, sizeof(s.flash_word));
  }
  else
  {
    (void)memcpy(s.flash_word, (const uint8_t *)words, sizeof(s.flash_word));
  }
  return &s.flash_word[address & (BOOT_WORD_BYTES - 1U)];
}

/* -- RAM, where the image runs --------------------------------------------- */

static bool in_slot(uint32_t address, uint32_t bytes, uint32_t base, uint32_t span)
{
  return (address >= base) && (bytes <= span) && ((address - base) <= (span - bytes));
}

static bool in_run(uint32_t address)
{
  return (address >= BOOT_RUN_BASE) && (address < (BOOT_RUN_BASE + BOOT_RUN_BYTES));
}

static bool in_writable_flash(uint32_t address, uint32_t bytes)
{
  return in_slot(address, bytes, BOOT_STORE_BASE, BOOT_STORE_BYTES)
         || in_slot(address, bytes, BOOT_RECORD_BASE, BOOT_RECORD_BYTES);
}

/** boot_port_t.erase: RAM to 0xFF, whole words; flash by the sector. */
static bool mem_erase(void *ctx, uint32_t address, uint32_t bytes)
{
  const uint32_t span = (bytes + BOOT_WORD_BYTES - 1U) & ~(BOOT_WORD_BYTES - 1U);
  bool ok = false;

  if (in_slot(address, span, BOOT_RUN_BASE, BOOT_RUN_BYTES))
  {
    (void)memset(boot_bytes_at(address), 0xFF, span);
    ok = true;
  }
  else if (in_writable_flash(address, bytes))
  {
    ok = flash_erase(ctx, address, bytes);
  }
  else
  {
    /* Neither the run slot nor flash the bootloader may write. */
  }
  return ok;
}

static bool mem_program(void *ctx, uint32_t address, const uint8_t *word)
{
  bool ok = false;

  if (in_slot(address, BOOT_WORD_BYTES, BOOT_RUN_BASE, BOOT_RUN_BYTES))
  {
    (void)memcpy(boot_bytes_at(address), word, BOOT_WORD_BYTES);
    ok = true;
  }
  else if (in_writable_flash(address, BOOT_WORD_BYTES))
  {
    ok = flash_program(ctx, address, word);
  }
  else
  {
    /* Neither the run slot nor flash the bootloader may write. */
  }
  return ok;
}

static const uint8_t *mem_read(void *ctx, uint32_t address)
{
  return !in_run(address) ? flash_read(ctx, address) : boot_bytes_at(address);
}

/* -- the RTU seam ---------------------------------------------------------- */

/** 0x6E device 11, and nothing else: the shell serves one device. */
static mb_exception_t user_function(void *ctx, uint8_t fc, const uint8_t *req,
                                    size_t req_len, uint8_t *rsp, size_t rsp_cap,
                                    size_t *rsp_len)
{
  (void)ctx;
  const int n = (fc == CMD_DEVICE) ? boot_pdu(req, req_len, rsp, rsp_cap) : BOOT_PDU_FOREIGN;
  mb_exception_t ex = MB_EX_SERVER_DEVICE_FAILURE;

  if (n == BOOT_PDU_SILENT)
  {
    ex = MB_NO_REPLY;
  }
  else if (n == BOOT_PDU_FOREIGN)
  {
    ex = MB_EX_ILLEGAL_FUNCTION;
  }
  else if (n >= 0)
  {
    *rsp_len = (size_t)n;
    ex = MB_EX_NONE;
  }
  else
  {
    /* the reply did not fit: SERVER DEVICE FAILURE */
  }
  return ex;
}

static void rtu_up(void)
{
  (void)memset(&s.model, 0, sizeof(s.model));
  s.model.user_function = user_function;
  mb_slave_init(&s.slave, &s.model);
  s.usart[0] = s.board->rs485[0];
  s.usart[1] = s.board->rs485[1];
  s.usart[2] = s.board->console;
  for (uint32_t i = 0U; i < PORTS; i++)
  {
    mb_rtu_init(&s.rtu[i], &s.slave, BOOT_UNIT, (i < 2U) ? BOOT_BAUD : CONSOLE_BAUD, 10U,
                TICKS_PER_US);
  }
}

#define ECHOING_PORTS 2U   /* the RS485 ones, the first: what one sends comes back in */

/** One pass over one port: the bytes in, the errors, the reply out. */
static void rtu_poll(uint32_t i)
{
  USART_TypeDef *u = s.usart[i];
  mb_rtu_t *rtu = &s.rtu[i];
  const uint8_t *reply;

  for (uint32_t k = 0U; (k < BOOT_RX_TAKE_CAP) && ((u->ISR & USART_ISR_RXNE_RXFNE) != 0U); k++)
  {
    const uint32_t now = ticks();
    const uint32_t errors = u->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE);
    const uint8_t byte = (uint8_t)u->RDR;

    if (errors != 0U)
    {
      u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
      mb_rtu_on_error(rtu, now);
    }
    else
    {
      mb_rtu_on_byte(rtu, byte, now);
    }
  }
  if ((u->ISR & USART_ISR_ORE) != 0U)
  {
    u->ICR = USART_ICR_ORECF;              /* an overrun with nothing behind it */
    mb_rtu_on_error(rtu, ticks());
  }
  const size_t n = mb_rtu_service(rtu, ticks(), &reply);

  const bool sends = (n != 0U) && boot_sends(reply, n);

  if (sends)
  {
    usart_send(u, reply, n);
  }
  if (sends && (i < ECHOING_PORTS))
  {
    usart_drop_echo(u);
  }
}

/** What the core decided this pass: the unit both segments answer to, the
    termination, and whether a go stands. */
static void follow_core(void)
{
  const uint8_t unit = boot_unit();

  for (uint32_t i = 0U; i < PORTS; i++)
  {
    s.rtu[i].unit_id = unit;
  }
  pin_set(s.board->term_port, s.board->term_pin, boot_terminates());
  if (boot_wants_go() != s.going)
  {
    s.going = !s.going;          /* a go taken back within its settling jumps nowhere */
    s.go_at = ticks();
  }
}

/* -- the jump -------------------------------------------------------------- */

/** The pins stay as they are - the safe levels driven, the USART pins at
    their alternate function with the peripherals in reset, so nothing floats
    in the microseconds before the application's init takes them. */
static void jump(void)
{
  const uint32_t *vectors = boot_read_at(BOOT_RUN_BASE);

  boot_hand_over(&boot_hand);
  clocks_down();
  SCB->VTOR = BOOT_RUN_BASE;
  __DSB();
  __ISB();
  __asm volatile ("msr msp, %0\n\tbx %1" : : "r" (vectors[0]), "r" (vectors[1]) : "memory");
  for (;;) {}
}

/* -- main ------------------------------------------------------------------ */

static void layout_up(void)
{
  const uint32_t *uid = boot_read_at(UID_BASE);

  s.layout.app_base = BOOT_RUN_BASE;
  s.layout.app_bytes = BOOT_RUN_BYTES;
  s.layout.store_base = BOOT_STORE_BASE;
  s.layout.store_bytes = BOOT_STORE_BYTES;
  s.layout.record_base = BOOT_RECORD_BASE;
  s.layout.record_bytes = BOOT_RECORD_BYTES;
  s.layout.type = BOOT_BOARD;
  for (uint32_t i = 0U; i < UID_WORDS; i++)
  {
    s.layout.uid[4U * i]          = (uint8_t)(uid[i] & 0xFFU);
    s.layout.uid[(4U * i) + 1U] = (uint8_t)((uid[i] >> 8) & 0xFFU);
    s.layout.uid[(4U * i) + 2U] = (uint8_t)((uid[i] >> 16) & 0xFFU);
    s.layout.uid[(4U * i) + 3U] = (uint8_t)((uid[i] >> 24) & 0xFFU);
  }
}

int main(void)
{
  static const boot_port_t PORT = { mem_erase, mem_program, mem_read, say };

  s.board = board_of(BOOT_BOARD);
  dwt_init();
  pins_up(s.board);            /* on HSI: a crystal that never starts leaves the gates driven */
  clocks_up();
  usart_up(s.board->rs485[0], BOOT_BAUD, true);
  usart_up(s.board->rs485[1], BOOT_BAUD, true);
  usart_up(s.board->console, CONSOLE_BAUD, false);
  layout_up();
  boot_init(&PORT, NULL, &s.layout);
  rtu_up();

  /* The gate (docs/BOOT.md): RAM still whole with the image the slot names,
     or the store's sealed copy verified into RAM - then a window for a hold;
     asked to stay, or nothing to run, and the node waits for the master. */
  const bool asked_to_stay = (boot_hand.stay == BOOT_STAY_MAGIC);
  const bool warm = (boot_hand.magic == BOOT_HAND_MAGIC);
  const bool ready = boot_ready(warm ? boot_hand.bytes : 0U, warm ? boot_hand.crc : 0U);
  const uint32_t started = ticks();

  boot_hand.stay = 0U;
  for (;;)
  {
    for (uint32_t i = 0U; i < PORTS; i++)
    {
      rtu_poll(i);
    }
    follow_core();

    if (s.going && elapsed_ms(s.go_at, GO_SETTLE_MS))
    {
      jump();
    }
    if (ready && !asked_to_stay && (boot_state() == BOOT_BLANK)
        && elapsed_ms(started, HOLD_MS))
    {
      jump();
    }
  }
}
