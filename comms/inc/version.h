/** version.h - Firmware and protocol versions. */
#ifndef VERSION_H
#define VERSION_H

#define FW_VERSION_MAJOR 1U
#define FW_VERSION_MINOR 8U
#define FW_VERSION_PATCH 0U

#define FW_VERSION_STRING "1.8.0"

/* The build's one stamp, compiled in one unit (cmd_board.c) as `fw_build`:
   two units a second apart held two, and one commit built twice was two
   images. The stamp's clock is $SOURCE_DATE_EPOCH where the build sets one:
   the newest commit of the firmware's sources (tools/target/
   build_and_flash.py). One commit on one toolchain is then one image; a
   board's build is told by its size and CRC, and the loads' record names
   its commit. */
#define FW_BUILD_STRING (__DATE__ " " __TIME__)

/** The build stamp, FW_BUILD_STRING as its one unit compiled it. */
extern const char fw_build[sizeof FW_BUILD_STRING];

#define FW_DEVICE_NAME "coaxial_63100"
#define FW_MCU_NAME    "STM32H753VIT6"

/* One word, so a host can group a bus by it: the node that is not an
   inverter is the one worth seeing in a list. */
#define FW_DEVICE_TYPE "bldc_inverter"

/* A name is not a description: "coaxial_63100" picks a codec and says
   nothing about what is on the other end. */
#define FW_DEVICE_DESCRIPTION   "Three-phase BLDC inverter, 63 V / 100 A, PCB mounted coaxially behind an "   "outrunner's stator. Gate stage armed on request; drive written, unproven on a motor."

#endif /* VERSION_H */
