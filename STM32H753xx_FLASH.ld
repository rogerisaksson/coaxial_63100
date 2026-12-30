/* File : LinkerScript.ld Author : STM32CubeMX Abstract : Linker script for
   STM32H753VITx series 2048Kbytes FLASH and 1056Kbytes RAM Set heap size,
   stack size and stack location according to application requirements. */

/* Entry Point */
ENTRY(Reset_Handler)

/* THE APPLICATION RUNS FROM D2 SRAM (docs/BOOT.md): the bootloader streams
   it there, or copies the sealed copy flash keeps at 0x08020000. */
MEMORY
{
DTCMRAM (xrw)      : ORIGIN = 0x20000000, LENGTH = 128K
RAM (xrw)      : ORIGIN = 0x24000000, LENGTH = 512K
RAM_D3 (xrw)      : ORIGIN = 0x38000000, LENGTH = 64K
ITCMRAM (xrw)      : ORIGIN = 0x00000000, LENGTH = 64K
IMAGE (rx)      : ORIGIN = 0x30000000, LENGTH = 288K
}

/* THE HANDOVER SLOT: the top 32 bytes of DTCM, above the stack, which the
   bootloader's script places at the same address. */
_Boot_Hand_Size = 32;

/* Highest address of the user mode stack */
_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM) - _Boot_Hand_Size;
_sstack = _estack - _Min_Stack_Size;
/* Generate a link error if heap and stack don't fit into RAM */
_Min_Heap_Size = 0x200;      /* required amount of heap  */
/* The stack: more than the deepest it can go (host/tools/dev/stacked.py: main's deepest chain, the
   calls through pointers followed, and every handler nested once). */
_Min_Stack_Size = 0x4000; /* required amount of stack */

/* Define output sections */
SECTIONS
{
  /* The startup code goes first into the image */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector)) /* Startup code */
    . = ALIGN(4);
  } >IMAGE

  /* THE HEADER the bootloader validates before it jumps: magic, size,
     version, type, 0x400 into the image behind the vector table
     (board/src/board_boot.c fills it; boot.h names the offset). */
  .app_header ORIGIN(IMAGE) + 0x400 :
  {
    KEEP(*(.app_header))
  } >IMAGE

  /* THE SAMPLE PATH RUNS FROM ITCM. */
  _siitcm = LOADADDR(.itcm);
  .itcm :
  {
    . = ALIGN(4);
    _sitcm = .;
    *drive/src/*.c.obj(.text .text.*)
    *filter/src/filter.c.obj(.text .text.*)
    *ctrl/src/ctrl.c.obj(.text .text.*)
    *ctrl/src/ctrl_loop.c.obj(.text .text.*)
    *daq/src/daq.c.obj(.text .text.*)
    *daq/src/daq_tone.c.obj(.text .text.*)
    *board/src/board_daq.c.obj(.text .text.*)
    *board/src/board_drive.c.obj(.text .text.*)
    *board/src/board_ctrl.c.obj(.text .text.*)
    *board/src/board_sync.c.obj(.text .text.*)
    *board/src/board_pwm.c.obj(.text .text.*)
    *board/src/board_clock.c.obj(.text .text.*)
    *board/src/board_log.c.obj(.text .text.*)
    *board/src/board_mem.c.obj(.text .text.*)
    *(.text.Board_AdcInjectedSlot)
    *(.text.Board_DigitalMask)
    *(.text.Board_DigitalCount)
    /* And what the sample's interrupt calls outside them, each behind a long branch's veneer
       from D2 SRAM until here (tools/target/hot.py). */
    *(.text.ADC3_IRQHandler)
    *(.text.Board_AdcPhaseSlot)
    *(.text.Board_AdcDifferential)
    *(.text.Board_AfeOn)
    *(.text.Board_CalApply)
    *(.text.Board_AngleState)
    *(.text.Board_JointTick)
    *(.text.Board_IrqRelease)
    *stm32h7xx_hal_adc.c.obj(.text .text.*)
    *stm32h7xx_hal_adc_ex.c.obj(.text .text.*)
    . = ALIGN(4);
    _eitcm = .;
  } >ITCMRAM AT> IMAGE

  /* The program code and other data goes into the image */
  .text :
  {
    . = ALIGN(4);
    *(.text)           /* .text sections (code) */
    *(.text*)          /* .text* sections (code) */
    *(.glue_7)         /* glue arm to thumb code */
    *(.glue_7t)        /* glue thumb to arm code */
    *(.eh_frame)

    KEEP (*(.init))
    KEEP (*(.fini))

    . = ALIGN(4);
    _etext = .;        /* define a global symbols at end of code */
  } >IMAGE

  /* Constant data goes into the image */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)         /* .rodata sections (constants, strings, etc.) */
    *(.rodata*)        /* .rodata* sections (constants, strings, etc.) */
    . = ALIGN(4);
  } >IMAGE

  .ARM.extab (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >IMAGE

  .ARM (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >IMAGE

  .preinit_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
    . = ALIGN(4);
  } >IMAGE

  .init_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
    . = ALIGN(4);
  } >IMAGE

  .fini_array (READONLY) : /* The "READONLY" keyword is only supported in GCC11 and later, remove it if using GCC10 or earlier. */
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    . = ALIGN(4);
  } >IMAGE

  /* used by the startup to initialize data */
  _sidata = LOADADDR(.data);

  /* Initialized data sections goes into RAM, load LMA copy after code */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;        /* create a global symbol at data start */
    *(.data)           /* .data sections */
    *(.data*)          /* .data* sections */
    *(.RamFunc)        /* .RamFunc sections */
    *(.RamFunc*)       /* .RamFunc* sections */

    . = ALIGN(4);
  } >DTCMRAM AT> IMAGE

 /* Initialized TLS data section */
  .tdata : ALIGN(4)
  {
    *(.tdata .tdata.* .gnu.linkonce.td.*)
    . = ALIGN(4);
    _edata = .;        /* define a global symbol at data end */
    PROVIDE(__data_end = .);
    PROVIDE(__tdata_end = .);
  } >DTCMRAM AT> IMAGE

  PROVIDE( __tdata_start = ADDR(.tdata) );
  PROVIDE( __tdata_size = __tdata_end - __tdata_start );

  PROVIDE( __data_start = ADDR(.data) );
  PROVIDE( __data_size = __data_end - __data_start );

  PROVIDE( __tdata_source = LOADADDR(.tdata) );
  PROVIDE( __tdata_source_end = LOADADDR(.tdata) + SIZEOF(.tdata) );
  PROVIDE( __tdata_source_size = __tdata_source_end - __tdata_source );

  PROVIDE( __data_source = LOADADDR(.data) );
  PROVIDE( __data_source_end = __tdata_source_end );
  PROVIDE( __data_source_size = __data_source_end - __data_source );

  /* The image's bytes, for the header: from the vector table to the
     end of the last section loaded, which is .tdata's copy. */
  _app_size = __tdata_source_end - ORIGIN(IMAGE);
  /* Uninitialized data section */
  .tbss (NOLOAD) : ALIGN(4)
  {
     /* This is used by the startup in order to initialize the .bss secion */
    _sbss = .;         /* define a global symbol at bss start */
    __bss_start__ = _sbss;
    *(.tbss .tbss.*)
    . = ALIGN(4);
    PROVIDE( __tbss_end = . );
  } >DTCMRAM

  PROVIDE( __tbss_start = ADDR(.tbss) );
  PROVIDE( __tbss_size = __tbss_end - __tbss_start );
  PROVIDE( __tbss_offset = ADDR(.tbss) - ADDR(.tdata) );

  PROVIDE( __tls_base = __tdata_start );
  PROVIDE( __tls_end = __tbss_end );
  PROVIDE( __tls_size = __tls_end - __tls_base );
  PROVIDE( __tls_align = MAX(ALIGNOF(.tdata), ALIGNOF(.tbss)) );
  PROVIDE( __tls_size_align = (__tls_size + __tls_align - 1) & ~(__tls_align - 1) );
  PROVIDE( __arm32_tls_tcb_offset = MAX(8, __tls_align) );
  PROVIDE( __arm64_tls_tcb_offset = MAX(16, __tls_align) );

  .bss (NOLOAD) : ALIGN(4)
  {
    *(.bss)
    *(.bss*)
    *(COMMON)

      . = ALIGN(4);
    _ebss = .;         /* define a global symbol at bss end */
    __bss_end__ = _ebss;
      PROVIDE( __bss_end = .);
  } >DTCMRAM
  PROVIDE( __non_tls_bss_start = ADDR(.bss) );

  PROVIDE( __bss_start = __tbss_start );
  PROVIDE( __bss_size = __bss_end - __bss_start );

  /* User_heap_stack section, used to check that there is enough RAM left */
  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE ( end = . );
    PROVIDE ( _end = . );
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >DTCMRAM

  .boot_hand _estack (NOLOAD) :
  {
    KEEP(*(.boot_hand))
  } >DTCMRAM

  /* THE BIG BUFFERS, in the 512 K of AXI SRAM that was standing empty while
     the acquisition ring made do with 16 K of DTCM. */
  .buffers (NOLOAD) : ALIGN(8)
  {
    *(.buffers)
    *(.buffers*)
    . = ALIGN(8);
  } >RAM



  /* Remove information from the standard libraries */
  /DISCARD/ :
  {
    libc.a:* ( * )
    libm.a:* ( * )
    libgcc.a:* ( * )
  }

}
