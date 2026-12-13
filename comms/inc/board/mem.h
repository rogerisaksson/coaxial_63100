/** board/mem.h - the board's memcpy and memset, board_mem.c's: the C library's names. */
#ifndef COMMS_BOARD_MEM_H
#define COMMS_BOARD_MEM_H

#include <stddef.h>

/* misra-deviation(21.2): the C library's own name, the board's memcpy laid in ITCM in its place */
void *memcpy(void *restrict dst, const void *restrict src, size_t n);
/* misra-deviation(21.2): the C library's own name, the board's memset laid in ITCM in its place */
void *memset(void *dst, int c, size_t n);

#endif /* COMMS_BOARD_MEM_H */
