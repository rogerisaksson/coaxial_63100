/** board_flash.c - The calibration record's sector: bank 2, sector 7, 0x081E0000..0x081FFFFF. */
#include "board.h"
#include "board_hw.h"

#include <stddef.h>

const board_cal_t *Board_FlashRecord(void)
{
  /* misra-deviation(11.4): a fixed hardware address, the record's sector in flash bank 2 */
  return (const board_cal_t *)BOOT_RECORD_BASE;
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

      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, BOOT_RECORD_BASE + at, source) != HAL_OK)
      {
        ok = false;
      }
      Board_StoKeepalive();
    }

    (void)HAL_FLASH_Lock();
  }
  return ok;
}
