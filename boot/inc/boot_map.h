/** boot_map.h - The bootloader's fixed addresses as typed pointers: flash, the run slot, the id. */
#ifndef BOOT_MAP_H
#define BOOT_MAP_H

#include <stdint.h>

/** The words at `address` on the bus: a flash word probed under FAULTMASK, or one programmed. */
static inline volatile uint32_t *boot_words_at(uint32_t address)
{
  /* misra-deviation(11.4): a fixed hardware address, a flash word */
  return (volatile uint32_t *)address;
}

/** The bytes at `address` in the run slot, the RAM the application runs from. */
static inline uint8_t *boot_bytes_at(uint32_t address)
{
  /* misra-deviation(11.4): a fixed hardware address, the run slot's */
  return (uint8_t *)address;
}

/** The words at `address`, read: the application's vector table, the MCU's unique id. */
static inline const uint32_t *boot_read_at(uint32_t address)
{
  /* misra-deviation(11.4): a fixed hardware address, the vector table's or UID_BASE's */
  return (const uint32_t *)address;
}

#endif /* BOOT_MAP_H */
