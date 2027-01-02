/** board_flash.c - The calibration record's sector: bank 2, sector 7, 0x081E0000..0x081FFFFF. */
#include "board.h"
#include "board_hw.h"

#include <stddef.h>
#include <string.h>

#define FLASH_WORD_U32  (BOARD_FLASH_WORD_BYTES / 4U)
#define FLASH_PROBE_WORDS (((sizeof(board_cal_t) + (2U * BOARD_FLASH_WORD_BYTES) - 1U) / \
                            BOARD_FLASH_WORD_BYTES))
#define FLASH_PROBE_BYTES (FLASH_PROBE_WORDS * BOARD_FLASH_WORD_BYTES)
#define FLASH_ECC_ERRORS  (FLASH_SR_DBECCERR | FLASH_SR_RDSERR | FLASH_SR_RDPERR)
#define FLASH_CLR_ERRORS  (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR \
                           | FLASH_SR_INCERR | FLASH_SR_OPERR | FLASH_SR_RDPERR \
                           | FLASH_SR_RDSERR | FLASH_SR_SNECCERR | FLASH_SR_DBECCERR)

/* Probes one 256-bit bank-2 flash word ignoring data BusFaults on ECC errors (RM0433 4.3.9). */
static bool probe_word(uint32_t addr, uint32_t *words)
{
  /* misra-deviation(11.4): fixed hardware address in flash bank 2 */
  const volatile uint32_t *src = (const volatile uint32_t *)addr;
  const uint32_t ccr = SCB->CCR;

  FLASH->CCR2 = FLASH_CLR_ERRORS;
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

  const bool clean = ((FLASH->SR2 & FLASH_ECC_ERRORS) == 0U);

  if (!clean)
  {
    FLASH->CCR2 = FLASH_CLR_ERRORS;
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;
  }
  return clean;
}

const board_cal_t *Board_FlashRecord(void)
{
  static _Alignas(board_cal_t) uint8_t s_image[FLASH_PROBE_BYTES];
  bool ok = true;

  for (uint32_t w = 0U; ok && (w < FLASH_PROBE_WORDS); w++)
  {
    uint32_t words[FLASH_WORD_U32];
    const uint32_t off = w * BOARD_FLASH_WORD_BYTES;

    ok = probe_word(BOOT_RECORD_BASE + off, words);
    if (ok)
    {
      (void)memcpy(&s_image[off], (const uint8_t *)words, sizeof(words));
    }
  }
  if (!ok)
  {
    (void)memset(s_image, 0xFF, sizeof(s_image));
  }
  /* misra-deviation(11.3): aligned static staging buffer matching board_cal_t */
  return (const board_cal_t *)s_image;
}

bool Board_FlashRecordWrite(const uint8_t *image, uint32_t bytes)
{
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t sector_error = 0U;
  bool     ok = false;

  if ((image != NULL) && (bytes != 0U) && (bytes <= BOOT_RECORD_BYTES) &&
      ((bytes % BOARD_FLASH_WORD_BYTES) == 0U) && !Board_PwmIsEnabled() &&
      (HAL_FLASH_Unlock() == HAL_OK))
  {
    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase.Banks        = FLASH_BANK_2;
    erase.Sector       = FLASH_SECTOR_7;
    erase.NbSectors    = 1U;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    Board_StoKeepalive();
    ok = (HAL_FLASHEx_Erase(&erase, &sector_error) == HAL_OK);
    Board_StoKeepalive();

    for (uint32_t at = 0U; ok && (at < bytes); at += BOARD_FLASH_WORD_BYTES)
    {
      /* On H7 the third argument is the ADDRESS of the 32-byte source, not the data.
         misra-deviation(11.4): the HAL takes that address as a word */
      const uint32_t source = (uint32_t)(uintptr_t)&image[at];

      ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, BOOT_RECORD_BASE + at, source) == HAL_OK) && ok;
      Board_StoKeepalive();
    }

    (void)HAL_FLASH_Lock();
  }
  return ok;
}
