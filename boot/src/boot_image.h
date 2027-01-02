/** boot_image.h - An image where it lies: its shape, its CRC and the store's sealed copy. */
#ifndef BOOT_IMAGE_H
#define BOOT_IMAGE_H

#include "boot.h"

#include <stddef.h>

/* Every answer is reckoned from what the port reads; no state is kept. */

/** Where an image is read and written: the port's calls, the context they are handed, and where everything lies. */
typedef struct
{
  const boot_port_t *port;
  void              *ctx;
  boot_layout_t      layout;
} boot_media_t;

/** The four tests on an image read at `at` - RAM, or the store's copy - whose
    vectors point into RAM either way, since that is where it runs. */
bool boot_image_fits(const boot_media_t *m, uint32_t at);

/** Whether an image at `at` passes `boot_image_fits` and declares `size` bytes. */
bool boot_image_sized(const boot_media_t *m, uint32_t at, uint32_t size);

/** CRC over `size` bytes of the image as it will stand in RAM: the first
    word as held back until seal in `first`, NULL where RAM has it, the rest where it landed. */
uint32_t boot_image_crc(const boot_media_t *m, const uint8_t *first, uint32_t size);

/** Whether the image in RAM is valid and is, byte for byte, the one an
    erase offers - the header's size and the crc over it. */
bool boot_image_held(const boot_media_t *m, const uint8_t *first, uint32_t size, uint32_t crc);

/** The image the store's seal names, its size and crc - checked against the
    bytes behind it, so a seal over a torn or foreign copy names nothing. */
bool boot_store_sealed(const boot_media_t *m, uint32_t *bytes, uint32_t *crc);

/** Whether the store's image is the one of `size` bytes and this `crc`. */
bool boot_store_holds(const boot_media_t *m, uint32_t size, uint32_t crc);

/** The store's copy into RAM, word for word. */
bool boot_store_run(const boot_media_t *m, uint32_t size);

/** RAM's image written into the store, the seal programmed last. */
bool boot_store_written(const boot_media_t *m, uint32_t size, uint32_t crc);

#endif
