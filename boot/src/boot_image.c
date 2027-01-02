/** boot_image.c - An image's shape and CRC in RAM, and the store's sealed copy of it. */
#include "boot_image.h"

#include <string.h>

/** The IEEE polynomial, reflected, bit by bit: a table is 1 K the bootloader
    has no reason to carry for a sum it takes once. */
#define CRC32_POLY 0xEDB88320U
#define CRC32_INIT 0xFFFFFFFFU
#define CRC32_BITS 8U
/** A thumb address is odd. */
#define THUMB_BIT  1U

static uint32_t read_u32(const boot_media_t *m, uint32_t address)
{
  const uint8_t *p = m->port->read(m->ctx, address);

  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

bool boot_image_sized(const boot_media_t *m, uint32_t at, uint32_t size)
{
  const uint32_t stack = read_u32(m, at);
  const uint32_t reset = read_u32(m, at + 4U);
  const uint32_t magic = read_u32(m, at + BOOT_HEADER_OFFSET);
  const uint32_t hdr_size = read_u32(m, at + BOOT_HEADER_OFFSET + offsetof(boot_header_t, bytes));
  const uint32_t type = read_u32(m, at + BOOT_HEADER_OFFSET + offsetof(boot_header_t, type));
  const uint32_t end = m->layout.app_base + m->layout.app_bytes;

  return (stack > BOOT_STACK_BASE) && (stack <= (BOOT_STACK_BASE + BOOT_STACK_BYTES))
         && ((reset & THUMB_BIT) != 0U)
         && (reset > m->layout.app_base) && (reset < end)
         && (magic == BOOT_HEADER_MAGIC) && (type == m->layout.type)
         && (hdr_size > BOOT_HEADER_OFFSET) && (hdr_size <= m->layout.app_bytes)
         && ((size == 0U) || (hdr_size == size));
}

bool boot_image_fits(const boot_media_t *m, uint32_t at)
{
  return boot_image_sized(m, at, 0U);
}

uint32_t boot_image_crc(const boot_media_t *m, const uint8_t *first, uint32_t size)
{
  uint32_t crc = CRC32_INIT;

  crc = boot_crc32(crc, (first != NULL) ? first : m->port->read(m->ctx, m->layout.app_base), BOOT_WORD_BYTES);
  crc = boot_crc32(crc, m->port->read(m->ctx, m->layout.app_base + BOOT_WORD_BYTES), size - BOOT_WORD_BYTES);
  return crc ^ CRC32_INIT;
}

bool boot_image_held(const boot_media_t *m, const uint8_t *first, uint32_t size, uint32_t crc)
{
  return boot_image_sized(m, m->layout.app_base, size)
         && (boot_image_crc(m, first, size) == crc);
}

/* The store is flash: the seal word first, the image behind it. */
static uint32_t store_image(const boot_media_t *m)
{
  return m->layout.store_base + BOOT_WORD_BYTES;
}

/* One flash word from `from`, clipped to the image's size and padded 0xFF. */
static void word_of(const boot_media_t *m, uint32_t from, uint32_t offset, uint32_t size, uint8_t *word)
{
  const uint32_t have = ((size - offset) < BOOT_WORD_BYTES) ? (size - offset) : BOOT_WORD_BYTES;

  (void)memset(word, 0xFF, BOOT_WORD_BYTES);
  (void)memcpy(word, m->port->read(m->ctx, from + offset), have);
}

/* CRC over `size` bytes in the flash store, one 256-bit flash word at a time. */
static uint32_t store_crc(const boot_media_t *m, uint32_t size)
{
  uint32_t crc = CRC32_INIT;

  for (uint32_t offset = 0U; offset < size; offset += BOOT_WORD_BYTES)
  {
    const uint32_t have = ((size - offset) < BOOT_WORD_BYTES) ? (size - offset) : BOOT_WORD_BYTES;

    crc = boot_crc32(crc, m->port->read(m->ctx, store_image(m) + offset), have);
  }
  return crc ^ CRC32_INIT;
}

bool boot_store_sealed(const boot_media_t *m, uint32_t *bytes, uint32_t *crc)
{
  const uint32_t at = m->layout.store_base;
  const uint32_t size = read_u32(m, at + offsetof(boot_seal_t, bytes));
  const uint32_t sum = read_u32(m, at + offsetof(boot_seal_t, crc));
  const bool sealed = (read_u32(m, at + offsetof(boot_seal_t, magic)) == BOOT_SEAL_MAGIC)
                      && (read_u32(m, at + offsetof(boot_seal_t, type)) == m->layout.type)
                      && (size > BOOT_HEADER_OFFSET) && (size <= m->layout.app_bytes)
                      && boot_image_sized(m, store_image(m), size)
                      && (store_crc(m, size) == sum);

  if (sealed)
  {
    *bytes = size;
    *crc = sum;
  }
  return sealed;
}

bool boot_store_holds(const boot_media_t *m, uint32_t size, uint32_t crc)
{
  uint32_t bytes = 0U;
  uint32_t sum = 0U;

  return boot_store_sealed(m, &bytes, &sum) && (bytes == size) && (sum == crc);
}

bool boot_store_run(const boot_media_t *m, uint32_t size)
{
  uint8_t word[BOOT_WORD_BYTES];
  bool ok = m->port->erase(m->ctx, m->layout.app_base, size);

  for (uint32_t offset = 0U; ok && (offset < size); offset += BOOT_WORD_BYTES)
  {
    word_of(m, store_image(m), offset, size, word);
    ok = m->port->program(m->ctx, m->layout.app_base + offset, word);
  }
  return ok;
}

bool boot_store_written(const boot_media_t *m, uint32_t size, uint32_t crc)
{
  const boot_seal_t seal = { BOOT_SEAL_MAGIC, size, crc, m->layout.type };
  uint8_t word[BOOT_WORD_BYTES];
  bool ok = m->port->erase(m->ctx, m->layout.store_base, BOOT_WORD_BYTES + size);

  for (uint32_t offset = 0U; ok && (offset < size); offset += BOOT_WORD_BYTES)
  {
    word_of(m, m->layout.app_base, offset, size, word);
    ok = m->port->program(m->ctx, store_image(m) + offset, word);
  }
  if (ok)
  {
    (void)memset(word, 0xFF, sizeof(word));
    (void)memcpy(word, (const uint8_t *)&seal, sizeof(seal));
    ok = m->port->program(m->ctx, m->layout.store_base, word);
  }
  return ok;
}

uint32_t boot_crc32(uint32_t crc, const uint8_t *data, size_t len)
{
  uint32_t sum = crc;

  for (size_t i = 0U; i < len; i++)
  {
    sum ^= data[i];
    for (uint32_t k = 0U; k < CRC32_BITS; k++)
    {
      sum = (sum >> 1) ^ (((sum & 1U) != 0U) ? CRC32_POLY : 0U);
    }
  }
  return sum;
}
