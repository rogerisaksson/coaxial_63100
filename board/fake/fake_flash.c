/** fake_flash.c - The record sector on the host: RAM, erased at first sight, kept while loaded. */
#include "board/flash.h"

#include <stddef.h>
#include <string.h>

#define FAKE_SECTOR_BYTES 4096U

/* The sector laid as the flash maps it: the record at its start, the rest of its bytes after. */
static struct
{
  bool ready;
  struct
  {
    board_cal_t record;
    uint8_t     rest[FAKE_SECTOR_BYTES - sizeof(board_cal_t)];
  } sector;
} s;

/* The sector's bytes, erased at first sight. */
static uint8_t *fake_sector(void)
{
  if (!s.ready)
  {
    (void)memset(&s.sector, 0xFF, sizeof s.sector);
    s.ready = true;
  }
  return (uint8_t *)&s.sector;
}

const board_cal_t *Board_FlashRecord(void)
{
  (void)fake_sector();
  return &s.sector.record;
}

bool Board_FlashRecordWrite(const uint8_t *image, uint32_t bytes)
{
  uint8_t *cells = fake_sector();
  bool     written = false;

  if ((image != NULL) && ((bytes % BOARD_FLASH_WORD_BYTES) == 0U) && (bytes <= sizeof s.sector))
  {
    (void)memset(cells, 0xFF, sizeof s.sector);
    (void)memcpy(cells, image, bytes);
    written = true;
  }
  return written;
}
