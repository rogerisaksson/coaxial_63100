/** board/mem.h - the board's memcpy and memset, board_mem.c's: the C library's names. */
#ifndef COMMS_BOARD_MEM_H
#define COMMS_BOARD_MEM_H

#include <stddef.h>

/** A function whose loops GCC is not to turn into calls of memcpy or memset: the board's own (they would call
    themselves), and what runs before .itcm is copied, where the two are laid - GCC 13 made Board_Early's copy of
    .itcm a call of memcpy, which ran ITCM's zeros to its end at 0x10000 when the image was started by its
    bootloader (an image Renode laid itself had .itcm laid with it). */
#define MEM_OWN __attribute__((optimize("no-tree-loop-distribute-patterns")))

/* misra-deviation(21.2): the C library's own name, the board's memcpy laid in ITCM in its place */
void *memcpy(void *restrict dst, const void *restrict src, size_t n);
/* misra-deviation(21.2): the C library's own name, the board's memset laid in ITCM in its place */
void *memset(void *dst, int c, size_t n);

#endif /* COMMS_BOARD_MEM_H */
