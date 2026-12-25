/** board_imu_internal.h - The BNO08X's pins, its link's waits, drains and retries, and its loop's record. */
#ifndef BOARD_IMU_INTERNAL_H
#define BOARD_IMU_INTERNAL_H

#include "board.h"
#include "board_hw.h"

/* PB12 (SPI2_NSS in the .ioc) as a GPIO: CS stays low across header and cargo. */
#define IMU_CS_PORT GPIOB
#define IMU_CS_PIN  GPIO_PIN_12

/* Both active low, and CubeMX drives both low at boot: MX_GPIO_Init writes
   GPIO_PIN_RESET to PD10|PD11. */
/* SPI2_SCK. Re-initialised with a pull-up - see Board_ImuInit. */
#define IMU_SCK_PORT GPIOB
#define IMU_SCK_PIN  GPIO_PIN_13

/* H_INTN, pin 14. */
#define IMU_INTN_PORT GPIOD
#define IMU_INTN_PIN  GPIO_PIN_8

/* How the part is woken again when it does not answer a wake: WAKE released
   for IMU_WAKE_RELEASE_MS and asserted again, IMU_WAKE_RETRIES times, then a
   reset with its advertisement drained. */
#define IMU_WAKE_RETRIES     3U
#define IMU_WAKE_RELEASE_MS  2U
#define IMU_RESET_DRAIN      16U
#define IMU_WRITE_DRAIN      8U      /**< reads before a write speaks */
#define IMU_SPI_TIMEOUT_MS   100U
#define IMU_WAKE_TEST_DRAIN  16U      /**< reads before the wake test asks */
#define IMU_QUIET_EMPTIES    3U       /**< empties in a row that mean quiet */
#define IMU_WAKE_NOT_READY   0xFFFFU  /**< the wake test's two answers that */
#define IMU_WAKE_BUSY        0xFFFEU  /**< are not a time */
#define IMU_WAKE_CAP         1000U
/* PS0/WAKE, pin 6. */
#define IMU_WAKE_PORT GPIOD
#define IMU_WAKE_PIN  GPIO_PIN_9

#define IMU_RST_PORT  GPIOD
#define IMU_RST_PIN   GPIO_PIN_10
#define IMU_BOOT_PORT GPIOD
#define IMU_BOOT_PIN  GPIO_PIN_11

/** `err` into the loop's record: the count of faults, and the last one kept. */
void imu_note(board_imu_state_t *rec, uint8_t err);

/** The reports of a cargo on `channel` into the record: the rotation vector, the three-axis ones. */
void imu_absorb(board_imu_state_t *rec, uint8_t channel, const uint8_t *cargo, uint16_t len);

/** The record of a part that lost its supply: none of its readings stands. A joint told the last ones for the
    robot's now. */
void imu_forget(board_imu_state_t *rec);

#endif /* BOARD_IMU_INTERNAL_H */
