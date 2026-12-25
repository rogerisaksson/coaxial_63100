/** boot_core.c - Device 11: the bootloader's ops, over a port of four calls. */
#include "boot.h"

#include <stddef.h>
#include <string.h>

/** A chunk's index masks to a byte and a bit of the bitmap. */
#define BITS_PER_BYTE   8U
/** The IEEE polynomial, reflected, bit by bit: a table is 1 K the bootloader
    has no reason to carry for a sum it takes once. */
#define CRC32_POLY      0xEDB88320U
#define CRC32_INIT      0xFFFFFFFFU
/** A thumb address is odd. */
#define THUMB_BIT       1U
/** Bit 7 of a reply's function code says exception (Modbus Application Protocol 1.1b3, 7). */
#define EXCEPTION_BIT   0x80U

static struct
{
  const boot_port_t  *port;
  void               *ctx;
  boot_layout_t       layout;
  boot_state_t        state;
  uint32_t            session;
  uint8_t             unit;
  uint8_t             position;
  uint8_t             flags;
  uint32_t            size;              /**< the image's, from erase */
  uint32_t            crc;               /**< the image's, from erase */
  uint16_t            chunks;            /**< the image's, from erase */
  uint32_t            held;              /**< chunks landed */
  uint8_t             bitmap[BOOT_BITMAP_BYTES];
  uint8_t             first[BOOT_WORD_BYTES];   /**< the word written last */
  bool                first_held;
  uint8_t             record[BOOT_RECORD_MAX];
  uint16_t            record_bytes;
  bool                go;                /**< a go heard since the seal */
  uint32_t            run_bytes;         /**< the image RAM holds verified, 0 for none */
  uint32_t            run_crc;
} s;

/* -- the state ------------------------------------------------------------- */

/* The one way into a state. A go stands only while the node stays sealed: whatever takes the
   node out of there takes the go back, and nothing jumps into RAM that is being written. */
static void enter(boot_state_t state)
{
  s.state = state;
  s.go = false;
}

/* Whether RAM holds, whole, the image offered: the state alone says so. */
static bool verified(void)
{
  return s.state >= BOOT_VERIFIED;
}

/* -- the wire's shorthand -------------------------------------------------- */

static bool bit(uint16_t index)
{
  return (s.bitmap[index / BITS_PER_BYTE] & (uint8_t)(1U << (index % BITS_PER_BYTE))) != 0U;
}

static void set_bit(uint16_t index)
{
  s.bitmap[index / BITS_PER_BYTE] |= (uint8_t)(1U << (index % BITS_PER_BYTE));
}

static uint32_t read_u32(uint32_t address)
{
  const uint8_t *p = s.port->read(s.ctx, address);

  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

/* Whether the first `bits` of the request's prefix are this node's. */
static bool prefix_fits(uint8_t bits, const uint8_t *prefix)
{
  const uint8_t whole = bits / BITS_PER_BYTE;
  const uint8_t rest = bits % BITS_PER_BYTE;
  bool fits = false;

  if ((bits <= BOOT_UID_BITS) && (memcmp(prefix, s.layout.uid, whole) == 0))
  {
    if (rest == 0U)
    {
      fits = true;
    }
    else
    {
      const uint8_t mask = (uint8_t)(0xFFU << (BITS_PER_BYTE - rest));

      fits = ((prefix[whole] ^ s.layout.uid[whole]) & mask) == 0U;
    }
  }
  return fits;
}

/* CRC over `size` bytes of the image as it will stand in RAM: the first
   word as held back until seal, the rest where it landed. */
static uint32_t image_crc(uint32_t size)
{
  uint32_t crc = CRC32_INIT;

  crc = boot_crc32(crc, s.first_held ? s.first : s.port->read(s.ctx, s.layout.app_base),
                   BOOT_WORD_BYTES);
  crc = boot_crc32(crc, s.port->read(s.ctx, s.layout.app_base + BOOT_WORD_BYTES),
                   size - BOOT_WORD_BYTES);
  return crc ^ CRC32_INIT;
}

/* The four tests on an image read at `at` - RAM, or the store's copy - whose
   vectors point into RAM either way, since that is where it runs. */
static bool shape_ok(uint32_t at)
{
  const uint32_t stack = read_u32(at);
  const uint32_t reset = read_u32(at + 4U);
  const uint32_t magic = read_u32(at + BOOT_HEADER_OFFSET);
  const uint32_t size = read_u32(at + BOOT_HEADER_OFFSET + offsetof(boot_header_t, bytes));
  const uint32_t type = read_u32(at + BOOT_HEADER_OFFSET + offsetof(boot_header_t, type));
  const uint32_t end = s.layout.app_base + s.layout.app_bytes;

  return (stack > BOOT_STACK_BASE) && (stack <= (BOOT_STACK_BASE + BOOT_STACK_BYTES))
         && ((reset & THUMB_BIT) != 0U)
         && (reset > s.layout.app_base) && (reset < end)
         && (magic == BOOT_HEADER_MAGIC) && (type == s.layout.type)
         && (size > BOOT_HEADER_OFFSET) && (size <= s.layout.app_bytes);
}

/* Whether the image in RAM is valid and is, byte for byte, the one an
   erase offers - the header's size and the crc over it. */
static bool image_held(uint32_t size, uint32_t crc)
{
  return boot_app_valid()
         && (read_u32(s.layout.app_base + BOOT_HEADER_OFFSET + offsetof(boot_header_t, bytes)) == size)
         && (image_crc(size) == crc);
}

/* -- the store: flash, the seal word first and the image behind it ---------- */

static uint32_t store_image(void)
{
  return s.layout.store_base + BOOT_WORD_BYTES;
}

/* One flash word from `from`, clipped to the image's size and padded 0xFF. */
static void word_of(uint32_t from, uint32_t offset, uint32_t size, uint8_t *word)
{
  const uint32_t have = ((size - offset) < BOOT_WORD_BYTES) ? (size - offset) : BOOT_WORD_BYTES;

  (void)memset(word, 0xFF, BOOT_WORD_BYTES);
  (void)memcpy(word, s.port->read(s.ctx, from + offset), have);
}

/* CRC over `size` bytes in the flash store, one 256-bit flash word at a time. */
static uint32_t store_crc(uint32_t size)
{
  uint32_t crc = CRC32_INIT;
  uint8_t word[BOOT_WORD_BYTES];

  for (uint32_t offset = 0U; offset < size; offset += BOOT_WORD_BYTES)
  {
    const uint32_t have = ((size - offset) < BOOT_WORD_BYTES) ? (size - offset) : BOOT_WORD_BYTES;

    word_of(store_image(), offset, size, word);
    crc = boot_crc32(crc, word, have);
  }
  return crc ^ CRC32_INIT;
}

/* The image the store's seal names, its size and crc - checked against the
   bytes behind it, so a seal over a torn or foreign copy names nothing. */
static bool store_sealed(uint32_t *bytes, uint32_t *crc)
{
  const uint32_t at = s.layout.store_base;
  const uint32_t size = read_u32(at + offsetof(boot_seal_t, bytes));
  const uint32_t sum = read_u32(at + offsetof(boot_seal_t, crc));
  const bool sealed = (read_u32(at + offsetof(boot_seal_t, magic)) == BOOT_SEAL_MAGIC)
                      && (read_u32(at + offsetof(boot_seal_t, type)) == s.layout.type)
                      && (size > BOOT_HEADER_OFFSET) && (size <= s.layout.app_bytes)
                      && shape_ok(store_image())
                      && (store_crc(size) == sum);

  if (sealed)
  {
    *bytes = size;
    *crc = sum;
  }
  return sealed;
}

static bool store_holds(uint32_t size, uint32_t crc)
{
  uint32_t bytes = 0U;
  uint32_t sum = 0U;

  return store_sealed(&bytes, &sum) && (bytes == size) && (sum == crc);
}

/* The store's copy into RAM, word for word. */
static bool to_run(uint32_t size)
{
  uint8_t word[BOOT_WORD_BYTES];
  bool ok = s.port->erase(s.ctx, s.layout.app_base, size);

  for (uint32_t offset = 0U; ok && (offset < size); offset += BOOT_WORD_BYTES)
  {
    word_of(store_image(), offset, size, word);
    ok = s.port->program(s.ctx, s.layout.app_base + offset, word);
  }
  return ok;
}

/* RAM's image into the store, the seal programmed last - unless the store
   already holds it, which writes nothing: the checksum is the gate. */
static bool persist(void)
{
  const boot_seal_t seal = { BOOT_SEAL_MAGIC, s.size, s.crc, s.layout.type };
  uint8_t word[BOOT_WORD_BYTES];
  bool ok = true;

  if (!store_holds(s.size, s.crc))
  {
    ok = s.port->erase(s.ctx, s.layout.store_base, BOOT_WORD_BYTES + s.size);
    for (uint32_t offset = 0U; ok && (offset < s.size); offset += BOOT_WORD_BYTES)
    {
      word_of(s.layout.app_base, offset, s.size, word);
      ok = s.port->program(s.ctx, store_image() + offset, word);
    }
    if (ok)
    {
      (void)memset(word, 0xFF, sizeof(word));
      (void)memcpy(word, (const uint8_t *)&seal, sizeof(seal));
      ok = s.port->program(s.ctx, s.layout.store_base, word);
    }
  }
  return ok;
}

/* One flash word of the record as `seal` would program it: the bytes, then
   0xFF to the word's end. */
static void record_word(uint32_t offset, uint8_t *word)
{
  const uint32_t have = ((s.record_bytes - offset) < BOOT_WORD_BYTES)
                        ? (s.record_bytes - offset) : BOOT_WORD_BYTES;

  (void)memset(word, 0xFF, BOOT_WORD_BYTES);
  (void)memcpy(word, &s.record[offset], have);
}

/* Whether the record's sector already holds every word `seal` would program
   - then it is not erased and not programmed. */
static bool record_held(void)
{
  uint8_t word[BOOT_WORD_BYTES];
  bool held = true;

  for (uint32_t offset = 0U; held && (offset < s.record_bytes); offset += BOOT_WORD_BYTES)
  {
    record_word(offset, word);
    held = (memcmp(s.port->read(s.ctx, s.layout.record_base + offset), word, sizeof(word)) == 0);
  }
  return held;
}

/* -- the ops --------------------------------------------------------------- */

static boot_answer_t h_boot_hold(rd_t *in, wr_t *out)
{
  const uint32_t session = rd_u32(in);

  (void)out;
  if (rd_ok(in))
  {
    if (s.state == BOOT_BLANK)
    {
      enter(BOOT_HELD);
    }
    s.session = session;
  }
  return BOOT_SILENT;
}

static boot_answer_t h_boot_who(rd_t *in, wr_t *out)
{
  const uint8_t bits = rd_u8(in);
  boot_answer_t answer = BOOT_SILENT;

  if (rd_ok(in) && (bits <= BOOT_UID_BITS))
  {
    const uint8_t *prefix = rd_bytes(in, (uint16_t)(((uint32_t)bits + BITS_PER_BYTE - 1U) / BITS_PER_BYTE));

    if (rd_ok(in) && ((bits == 0U) || (prefix != NULL)) && prefix_fits(bits, prefix))
    {
      wr_bytes(out, s.layout.uid, BOOT_UID_BYTES);
      wr_u8(out, s.layout.type);
      wr_u8(out, (uint8_t)s.state);
      wr_u8(out, s.unit);
      answer = BOOT_REPLY;
    }
  }
  return answer;
}

static boot_answer_t h_boot_assign(rd_t *in, wr_t *out)
{
  const uint8_t *uid = rd_bytes(in, BOOT_UID_BYTES);
  const uint8_t unit = rd_u8(in);
  const uint8_t position = rd_u8(in);
  const uint8_t flags = rd_u8(in);
  boot_answer_t answer = BOOT_SILENT;

  if (rd_ok(in) && (memcmp(uid, s.layout.uid, BOOT_UID_BYTES) == 0))
  {
    if ((unit != 0U) && (unit < BOOT_UNIT))
    {
      s.unit = unit;
      s.position = position;
      s.flags = flags;
      enter(BOOT_ASSIGNED);
      wr_took(out, NULL);
    }
    else
    {
      wr_took(out, "a unit is 1..246 - 0 is broadcast and 247 is every blank node");
    }
    answer = BOOT_REPLY;
  }
  return answer;
}

/* The image an erase offers, taken as the node's: held whole already, or
   erased and waiting for every chunk. */
static void offered(uint32_t size, uint32_t crc, uint16_t chunks, bool held)
{
  s.size = size;
  s.crc = crc;
  s.chunks = chunks;
  s.held = held ? (uint32_t)chunks : 0U;
  (void)memset(s.bitmap, held ? 0xFF : 0x00, sizeof(s.bitmap));
  (void)memset(s.first, 0xFF, sizeof(s.first));
  s.first_held = false;
  s.record_bytes = 0U;
  enter(held ? BOOT_VERIFIED : BOOT_ERASED);
}

static boot_answer_t h_boot_erase(rd_t *in, wr_t *out)
{
  const uint8_t type = rd_u8(in);
  const uint32_t size = rd_u32(in);
  const uint32_t crc = rd_u32(in);
  const uint16_t chunks = rd_u16(in);

  (void)out;
  /* Another type's image, or nobody's yet, is not this node's. */
  if (rd_ok(in) && (type == s.layout.type) && (s.state >= BOOT_ASSIGNED))
  {
    if ((size > s.layout.app_bytes) || (chunks > BOOT_MAX_CHUNKS)
        || (size < BOOT_WORD_BYTES)
        || (chunks != (size + BOOT_CHUNK_BYTES - 1U) / BOOT_CHUNK_BYTES))
    {
      s.port->say(s.ctx, "boot: an erase named an image that does not fit");
    }
    else if (image_held(size, crc))
    {
      /* The image offered is the one in RAM: kept whole, every chunk of the
         stream a repeat, and verify will say so. */
      offered(size, crc, chunks, true);
      s.port->say(s.ctx, "boot: the image offered is the one held - kept");
    }
    else if (store_holds(size, crc) && to_run(size))
    {
      offered(size, crc, chunks, true);
      s.port->say(s.ctx, "boot: the image offered is the one stored - copied");
    }
    else if (!s.port->erase(s.ctx, s.layout.app_base, size))
    {
      enter(BOOT_ASSIGNED);       /* what RAM holds now is nobody's image */
      s.port->say(s.ctx, "boot: RAM did not erase");
    }
    else
    {
      offered(size, crc, chunks, false);
    }
  }
  return BOOT_SILENT;
}

/* One chunk's words programmed in place - the image's first word kept in RAM
   instead, and the tail of the last chunk clipped to the size. */
static bool program_chunk(uint16_t index, const uint8_t *data, uint16_t len)
{
  const uint32_t at = (uint32_t)index * BOOT_CHUNK_BYTES;
  uint8_t word[BOOT_WORD_BYTES];
  bool ok = (at < s.size);
  const uint32_t rem = s.size - at;
  const uint32_t take = ((uint32_t)len > rem) ? rem : (uint32_t)len;

  for (uint32_t offset = 0U; ok && (offset < take); offset += BOOT_WORD_BYTES)
  {
    const uint32_t have = ((take - offset) < BOOT_WORD_BYTES) ? (take - offset) : BOOT_WORD_BYTES;

    (void)memset(word, 0xFF, sizeof(word));
    (void)memcpy(word, &data[offset], have);
    if ((at + offset) == 0U)
    {
      (void)memcpy(s.first, word, sizeof(s.first));
      s.first_held = true;
    }
    else
    {
      ok = s.port->program(s.ctx, s.layout.app_base + at + offset, word);
    }
  }
  return ok;
}

static boot_answer_t h_boot_chunk(rd_t *in, wr_t *out)
{
  const uint16_t index = rd_u16(in);
  const uint16_t len = rd_left(in);
  const uint8_t *data = rd_bytes(in, len);

  const uint32_t at = (uint32_t)index * BOOT_CHUNK_BYTES;
  const uint32_t expected = ((s.size - at) < BOOT_CHUNK_BYTES) ? (s.size - at) : BOOT_CHUNK_BYTES;

  (void)out;
  /* A short chunk, or a repeat - flash is not written twice - is dropped. */
  if (rd_ok(in) && (data != NULL) && ((s.state == BOOT_ERASED) || (s.state == BOOT_VERIFIED))
      && (index < s.chunks) && (len != 0U) && (len <= BOOT_CHUNK_BYTES)
      && ((uint32_t)len >= expected) && !bit(index))
  {
    if (program_chunk(index, data, len))
    {
      set_bit(index);
      s.held++;
    }
    else
    {
      s.port->say(s.ctx, "boot: a chunk did not program");
    }
  }
  return BOOT_SILENT;
}

static boot_answer_t h_boot_missing(rd_t *in, wr_t *out)
{
  const uint16_t bytes = (uint16_t)((s.chunks + BITS_PER_BYTE - 1U) / BITS_PER_BYTE);

  (void)in;
  wr_u16(out, 0U);
  wr_u16(out, s.chunks);
  wr_bytes(out, s.bitmap, bytes);
  return BOOT_REPLY;
}

static boot_answer_t h_boot_verify(rd_t *in, wr_t *out)
{
  uint8_t ok = 0U;
  uint32_t crc = 0U;

  (void)in;
  if ((s.state >= BOOT_ERASED) && (s.held == s.chunks))
  {
    crc = image_crc(s.size);
    ok = (crc == s.crc) ? 1U : 0U;
    /* The state follows the answer where the two disagree: a no takes back a seal too - that
       image does not run -, a yes takes nothing back. */
    if ((ok != 0U) != verified())
    {
      enter((ok != 0U) ? BOOT_VERIFIED : BOOT_ERASED);
    }
  }
  wr_u8(out, ok);
  wr_u32(out, crc);
  return BOOT_REPLY;
}

static boot_answer_t h_boot_record(rd_t *in, wr_t *out)
{
  const uint16_t offset = rd_u16(in);
  const uint16_t len = rd_left(in);
  const uint8_t *data = rd_bytes(in, len);

  if (!rd_ok(in) || ((len > 0U) && (data == NULL)))
  {
    wr_took(out, "truncated record frame");
  }
  else if (s.state < BOOT_ASSIGNED)
  {
    wr_took(out, "a record goes to an assigned node - assign first");
  }
  else if (((uint32_t)offset + len) > sizeof(s.record))
  {
    wr_took(out, "the record is at most 2048 bytes");
  }
  else
  {
    if (len > 0U)
    {
      (void)memcpy(&s.record[offset], data, len);
    }
    if ((offset + len) > s.record_bytes)
    {
      s.record_bytes = (uint16_t)(offset + len);
    }
    if (s.state == BOOT_SEALED)
    {
      enter(BOOT_VERIFIED);       /* a record told after the seal is owed one more */
    }
    wr_took(out, NULL);
  }
  return BOOT_REPLY;
}

/* The record's words programmed into its sector, padded to whole words. */
static bool program_record(void)
{
  uint8_t word[BOOT_WORD_BYTES];
  bool ok = s.port->erase(s.ctx, s.layout.record_base, s.layout.record_bytes);

  for (uint32_t offset = 0U; ok && (offset < s.record_bytes); offset += BOOT_WORD_BYTES)
  {
    record_word(offset, word);
    ok = s.port->program(s.ctx, s.layout.record_base + offset, word);
  }
  return ok;
}

static boot_answer_t h_boot_seal(rd_t *in, wr_t *out)
{
  const uint8_t flags = (rd_left(in) > 0U) ? rd_u8(in) : 0U;

  if (!rd_ok(in) || (rd_left(in) > 0U))
  {
    wr_took(out, "seal takes at most one flags byte");
  }
  else if (!verified())
  {
    wr_took(out, "the image is not verified - verify first, and it must say ok");
  }
  else if ((s.record_bytes != 0U) && !record_held() && !program_record())
  {
    wr_took(out, "the record's sector did not program");
  }
  else if (s.first_held && !s.port->program(s.ctx, s.layout.app_base, s.first))
  {
    wr_took(out, "the first word did not program - the image stays invalid");
  }
  else
  {
    s.first_held = false;
    if (((flags & BOOT_SEAL_PERSIST) != 0U) && !persist())
    {
      wr_took(out, "the store did not program - seal again, or without persist to run "
                   "from RAM alone");
    }
    else
    {
      s.run_bytes = s.size;
      s.run_crc = s.crc;
      enter(BOOT_SEALED);
      wr_took(out, NULL);
    }
  }
  return BOOT_REPLY;
}

static boot_answer_t h_boot_go(rd_t *in, wr_t *out)
{
  const uint32_t session = rd_u32(in);

  (void)out;
  if (rd_ok(in) && (session == s.session) && (s.state == BOOT_SEALED))
  {
    s.go = boot_app_valid();
  }
  else
  {
    s.port->say(s.ctx, "boot: not sealed - staying");
  }
  return BOOT_SILENT;
}

static boot_answer_t h_boot_state(rd_t *in, wr_t *out)
{
  (void)in;
  wr_u8(out, (uint8_t)s.state);
  wr_u8(out, s.layout.type);
  wr_u8(out, s.unit);
  wr_u8(out, s.position);
  wr_u32(out, s.held);
  wr_u32(out, s.chunks);
  wr_u8(out, boot_app_valid() ? 1U : 0U);
  wr_bytes(out, s.layout.uid, BOOT_UID_BYTES);
  wr_u32(out, s.run_bytes);
  wr_u32(out, s.run_crc);
  wr_u8(out, s.flags);
  wr_u8(out, (uint8_t)BOOT_VERSION);
  return BOOT_REPLY;
}

static boot_answer_t h_boot_dump(rd_t *in, wr_t *out)
{
  const uint16_t offset = rd_u16(in);
  const uint32_t left = (rd_ok(in) && (offset < s.layout.record_bytes))
                        ? (s.layout.record_bytes - offset) : 0U;
  const uint16_t page = (uint16_t)((left < BOOT_CHUNK_BYTES) ? left : BOOT_CHUNK_BYTES);
  uint16_t at = 0U;

  wr_u16(out, offset);
  while (at < page)
  {
    const uint16_t rem = (uint16_t)(page - at);
    const uint16_t word_rem = (uint16_t)(BOOT_WORD_BYTES - ((offset + (uint32_t)at) & (BOOT_WORD_BYTES - 1U)));
    const uint16_t step = (rem < word_rem) ? rem : word_rem;

    wr_bytes(out, s.port->read(s.ctx, s.layout.record_base + offset + (uint32_t)at), step);
    at = (uint16_t)(at + step);
  }
  return BOOT_REPLY;
}

static boot_answer_t h_boot_stay(rd_t *in, wr_t *out)
{
  (void)in;
  wr_took(out, "this node is in its bootloader already");
  return BOOT_REPLY;
}

/* -- the seam -------------------------------------------------------------- */

void boot_init(const boot_port_t *port, void *ctx, const boot_layout_t *layout)
{
  (void)memset(&s, 0, sizeof(s));
  s.port = port;
  s.ctx = ctx;
  s.layout = *layout;
  s.unit = BOOT_UNIT;
  (void)memset(s.first, 0xFF, sizeof(s.first));
}

boot_answer_t boot_op(uint8_t op, rd_t *in, wr_t *out)
{
  boot_answer_t answer;

  switch (op)
  {
    case BOOT_OP_HOLD:    answer = h_boot_hold(in, out);    break;
    case BOOT_OP_WHO:     answer = h_boot_who(in, out);     break;
    case BOOT_OP_ASSIGN:  answer = h_boot_assign(in, out);  break;
    case BOOT_OP_ERASE:   answer = h_boot_erase(in, out);   break;
    case BOOT_OP_CHUNK:   answer = h_boot_chunk(in, out);   break;
    case BOOT_OP_MISSING: answer = h_boot_missing(in, out); break;
    case BOOT_OP_VERIFY:  answer = h_boot_verify(in, out);  break;
    case BOOT_OP_RECORD:  answer = h_boot_record(in, out);  break;
    case BOOT_OP_SEAL:    answer = h_boot_seal(in, out);    break;
    case BOOT_OP_GO:      answer = h_boot_go(in, out);      break;
    case BOOT_OP_STATE:   answer = h_boot_state(in, out);   break;
    case BOOT_OP_DUMP:    answer = h_boot_dump(in, out);    break;
    case BOOT_OP_STAY:    answer = h_boot_stay(in, out);    break;
    default:
      wr_took(out, "no such boot op - PROTOCOL.md lists 0..12");
      answer = BOOT_REPLY;
      break;
  }
  return answer;
}

int boot_pdu(const uint8_t *req, size_t req_len, uint8_t *rsp, size_t rsp_cap)
{
  rd_t in;
  wr_t out;
  int n = BOOT_PDU_FOREIGN;

  if ((req_len >= 2U) && (req[0] == DEVICE_BOOT))
  {
    rd_init(&in, &req[2], (uint16_t)(req_len - 2U));
    wr_init(&out, rsp, (uint16_t)rsp_cap);
    if (boot_op(req[1], &in, &out) == BOOT_SILENT)
    {
      n = BOOT_PDU_SILENT;
    }
    else
    {
      n = wr_ok(&out) ? (int)wr_len(&out) : BOOT_PDU_OVERFLOW;
    }
  }
  return n;
}

bool boot_app_valid(void)
{
  return shape_ok(s.layout.app_base);
}

bool boot_ready(uint32_t hand_bytes, uint32_t hand_crc)
{
  uint32_t bytes = hand_bytes;
  uint32_t crc = hand_crc;
  bool ready = true;

  if ((bytes == 0U) || !image_held(bytes, crc))
  {
    ready = store_sealed(&bytes, &crc) && to_run(bytes) && image_held(bytes, crc);
  }
  if (ready)
  {
    s.run_bytes = bytes;
    s.run_crc = crc;
  }
  return ready;
}

void boot_hand_over(boot_hand_t *slot)
{
  const bool warm = (slot->magic == BOOT_HAND_MAGIC);

  if (s.state >= BOOT_ASSIGNED)
  {
    slot->unit = s.unit;
    slot->position = s.position;
    slot->flags = s.flags;
  }
  else if (!warm)
  {
    slot->unit = 0U;
    slot->position = 0U;
    slot->flags = 0U;
  }
  else
  {
    /* A warm slot keeps the identity it holds. */
  }
  slot->magic = BOOT_HAND_MAGIC;
  slot->stay = 0U;
  slot->boot = (uint8_t)BOOT_VERSION;
  slot->told = BOOT_TOLD_MAGIC;
  slot->bytes = s.run_bytes;
  slot->crc = s.run_crc;
}

boot_state_t boot_state(void)
{
  return s.state;
}

uint8_t boot_unit(void)
{
  return s.unit;
}

bool boot_wants_go(void)
{
  return s.go;
}

bool boot_terminates(void)
{
  return (s.flags & BOOT_FLAG_TERMINATE) != 0U;
}

bool boot_sends(const uint8_t *frame, size_t n)
{
  return (s.unit != BOOT_UNIT) || (n < 2U) || ((frame[1] & EXCEPTION_BIT) == 0U);
}

uint32_t boot_crc32(uint32_t crc, const uint8_t *data, size_t len)
{
  uint32_t sum = crc;

  for (size_t i = 0U; i < len; i++)
  {
    sum ^= data[i];
    for (uint8_t k = 0U; k < BITS_PER_BYTE; k++)
    {
      sum = (sum >> 1) ^ (((sum & 1U) != 0U) ? CRC32_POLY : 0U);
    }
  }
  return sum;
}
