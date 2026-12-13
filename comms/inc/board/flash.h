/** board/flash.h - the calibration record's flash sector, for board_cal.c; included by board.h. */
#ifndef COMMS_BOARD_FLASH_H
#define COMMS_BOARD_FLASH_H

#include <stdbool.h>
#include <stdint.h>
#include "board/cal.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Bytes programmed at a time (one 256-bit H7 flash word); an image is a multiple. */
#define BOARD_FLASH_WORD_BYTES 32U

/** The record sector as mapped, read as the record; an erased cell reads 0xFF. */
const board_cal_t *Board_FlashRecord(void);

/** Erase the sector and program `bytes` of `image`, a multiple of BOARD_FLASH_WORD_BYTES. */
bool Board_FlashRecordWrite(const uint8_t *image, uint32_t bytes);

#ifdef __cplusplus
}
#endif

#endif /* COMMS_BOARD_FLASH_H */
