/** board_boot.c - The image header, the DTCM handover slot, the way back to boot. */
#include "board.h"
#include "board/mem.h"
#include "boot.h"
#include "main.h"
#include "modbus_map.h"
#include "version.h"

/** How long the reply to `stay` has to leave the wire before the reset: a
    frame at 115 200 is two milliseconds; this covers any link. */
#define BOOT_STAY_DELAY_MS   50U

/** The MCU's unique id: three words at UID_BASE. */
#define UID_WORDS            3U

extern uint32_t g_pfnVectors[];   /* misra-deviation(8.11): the startup's vector table, sized there */
/* The linker's .itcm: its image in flash, its start and end. */
extern uint32_t _siitcm[];        /* misra-deviation(8.11): a linker symbol, sized by the linker */
extern uint32_t _sitcm[];         /* misra-deviation(8.11): a linker symbol, sized by the linker */
extern uint32_t _eitcm[];         /* misra-deviation(8.11): a linker symbol, sized by the linker */
extern uint32_t _app_size;   /* the linker: the image's bytes */

/** The image's header, which the boot loader reads by its section, not by its name. */
__attribute__((section(".app_header"), used))
static const boot_header_t app_header =
{
  BOOT_HEADER_MAGIC,
  /* misra-deviation(11.4): a linker symbol, its address the image's size */
  (uint32_t)&_app_size,
  ((uint32_t)FW_VERSION_MAJOR << 16) | ((uint32_t)FW_VERSION_MINOR << 8) | FW_VERSION_PATCH,
  BOARD_BOOT_TYPE,
};

/** The slot both images share, at the top of DTCM: NOLOAD, so it is exactly
    what the last image left; each image its own name for it, the section the same. */
__attribute__((section(".boot_hand")))
static boot_hand_t boot_hand;

static struct
{
  bool     stay;
  uint32_t stay_at;
} s;

/* Before .itcm is copied, nothing may call memcpy, laid in ITCM (MEM_OWN). */
MEM_OWN void Board_Early(void)
{
  /* misra-deviation(11.4): a linker symbol, .itcm's start */
  const uintptr_t start = (uintptr_t)_sitcm;
  /* misra-deviation(11.4): a linker symbol, .itcm's end */
  const uintptr_t end = (uintptr_t)_eitcm;
  const uint32_t  words = (end > start) ? (uint32_t)((end - start) / sizeof(uint32_t)) : 0U;

  SCB->VTOR = (uint32_t)(uintptr_t)g_pfnVectors;
  for (uint32_t i = 0U; i < words; i++)
  {
    _sitcm[i] = _siitcm[i];
  }
  __DSB();
  __ISB();
}

void Board_BootInit(void)
{
  if (boot_hand.magic == BOOT_HAND_MAGIC)   /* else no bootloader assigned anything */
  {
    (void)modbus_map_set_unit_id(boot_hand.unit);   /* 0, nobody assigned one: refused, the map's own stays */
    Board_SetTermination((boot_hand.flags & BOOT_FLAG_TERMINATE) != 0U);
  }
}

board_identity_t Board_Identity(void)
{
  board_identity_t id;

  id.assigned = (boot_hand.magic == BOOT_HAND_MAGIC);
  id.type = BOARD_BOOT_TYPE;
  id.unit = modbus_map_unit_id();
  id.position = id.assigned ? boot_hand.position : 0U;
  id.flags = id.assigned ? boot_hand.flags : 0U;
  id.boot = (id.assigned && (boot_hand.told == BOOT_TOLD_MAGIC)) ? boot_hand.boot : 0U;
  id.image_bytes = id.assigned ? boot_hand.bytes : 0U;
  id.image_crc = id.assigned ? boot_hand.crc : 0U;
  return id;
}

void Board_Uid(uint8_t *out)
{
  /* misra-deviation(11.4): a fixed hardware address, the MCU's unique id at UID_BASE */
  const uint32_t *word = (const uint32_t *)UID_BASE;

  for (uint32_t i = 0U; i < UID_WORDS; i++)
  {
    out[4U * i]          = (uint8_t)(word[i] & 0xFFU);
    out[(4U * i) + 1U] = (uint8_t)((word[i] >> 8) & 0xFFU);
    out[(4U * i) + 2U] = (uint8_t)((word[i] >> 16) & 0xFFU);
    out[(4U * i) + 3U] = (uint8_t)((word[i] >> 24) & 0xFFU);
  }
}

void Board_BootStay(void)
{
  s.stay = true;
  s.stay_at = HAL_GetTick();
}

void Board_BootPoll(void)
{
  if (s.stay && ((HAL_GetTick() - s.stay_at) >= BOOT_STAY_DELAY_MS))
  {
    boot_hand.stay = BOOT_STAY_MAGIC;
    NVIC_SystemReset();
  }
}
