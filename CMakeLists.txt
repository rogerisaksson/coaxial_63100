cmake_minimum_required(VERSION 3.22)

# This file is generated only once, and is not re-generated if converter is
# called multiple times.

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME coaxial_63100)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# A call with no declaration in scope stops every target's build: MISRA C:2012
# Rule 17.3, held by the compiler (docs/MISRA.md).
add_compile_options($<$<COMPILE_LANGUAGE:C>:-Werror=implicit-function-declaration>)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Modbus over Serial Line (RTU) server.
    modbus/src/modbus_crc.c
    modbus/src/modbus_slave.c
    modbus/src/modbus_rtu.c
    comms/src/modbus_map.c

    # SHTP: the BNO08X transport.
    shtp/src/shtp.c

    # Thermal: the lumped-node observer.
    thermal/src/thermal.c
    thermal/src/thermal_power.c
    thermal/src/thermal_ident.c
    thermal/src/thermal_ident_shadow.c
    thermal/src/thermal_app.c
    thermal/src/thermal_run.c

    # DAQ: the acquisition engine - the ring, the summing window, the
    # anti-alias ladder, the tone and the live accumulator.
    daq/src/daq.c
    daq/src/daq_tone.c

    # Drive: the control law.
    drive/src/drive.c
    drive/src/drive_mode.c
    drive/src/drive_rotor.c
    drive/src/drive_set.c
    drive/src/drive_math.c
    drive/src/drive_model.c
    drive/src/drive_observer.c
    drive/src/drive_thermal.c
    # Filter: the decimating anti-alias chain.
    filter/src/filter.c
    # Ctrl: machine.rig.parts and a feedback, the board's loop.
    ctrl/src/ctrl.c
    ctrl/src/ctrl_loop.c
    # Wbc: the robot's chain on its static model, and the loop over it.
    wbc/src/wbc_body.c
    wbc/src/wbc_stack.c
    wbc/src/wbc_stack_lay.c
    wbc/src/wbc_solve.c
    wbc/src/wbc_solve_level.c
    wbc/src/wbc_solve_dual.c
    wbc/src/wbc_wrench.c
    wbc/src/wbc_wrench_maps.c
    wbc/src/wbc_cone.c
    wbc/src/wbc_shrunk.c
    wbc/src/wbc_model.c
    wbc/src/wbc_libm.c
    # Aero: a frame's core, flown from a compiled intent.
    aero/src/aero.c
    aero/src/aero_turn.c
    aero/src/aero_learn.c
    aero/src/aero_share.c

    # Board layer: this hardware, behind comms/inc/board.h.
    board/src/board_imu.c
    board/src/board_imu_record.c
    board/src/board_angle.c
    board/src/board_adc.c
    board/src/board_adc_burst.c
    board/src/board_clock.c
    board/src/board_selftest.c
    board/src/board_io.c
    board/src/board_cal.c
    board/src/board_flash.c
    board/src/board_pwm.c
    board/src/board_pwm_dt.c
    board/src/board_sync.c
    board/src/board_sto.c
    board/src/board_log.c
    board/src/board_daq.c
    board/src/board_thermal.c
    board/src/board_thermal_cal.c
    board/src/board_power.c
    board/src/board_drive.c
    board/src/board_ctrl.c
    board/src/board_joint.c
    board/src/board_boot.c
    board/src/board_mem.c
    board/src/board_console.c

    # Comms stack: cmd (request/response) over proto (Modbus) over dev (USART3).
    comms/src/console.c
    comms/src/wire.c
    comms/src/dev_uart.c
    comms/src/cmd.c
    comms/src/cmd_length.c
    comms/src/cmd_board.c
    comms/src/cmd_test.c
    comms/src/cmd_imu.c
    comms/src/cmd_angle.c
    comms/src/cmd_link.c
    comms/src/cmd_device.c
    comms/src/cmd_cal.c
    comms/src/cmd_gate_drivers.c
    comms/src/cmd_log.c
    comms/src/cmd_daq.c
    comms/src/cmd_time.c
    comms/src/cmd_thermal.c
    comms/src/cmd_power.c
    comms/src/cmd_drive.c
    comms/src/cmd_ctrl.c
    comms/src/cmd_wbc.c
    comms/src/cmd_aero.c
    comms/src/cmd_boot.c
    comms/src/testrig.c
    comms/src/link.c
    comms/src/link_report.c
    comms/src/say.c
)

# Warnings on our own sources only.
set(COAXIAL_SOURCES
    modbus/src/modbus_crc.c modbus/src/modbus_slave.c modbus/src/modbus_rtu.c
    comms/src/modbus_map.c
    shtp/src/shtp.c

    # Thermal: the lumped-node observer.
    thermal/src/thermal.c
    thermal/src/thermal_power.c
    thermal/src/thermal_ident.c
    thermal/src/thermal_ident_shadow.c
    thermal/src/thermal_app.c
    thermal/src/thermal_run.c
    daq/src/daq.c
    daq/src/daq_tone.c
    drive/src/drive.c drive/src/drive_mode.c drive/src/drive_rotor.c drive/src/drive_set.c drive/src/drive_math.c
    drive/src/drive_model.c
    drive/src/drive_observer.c drive/src/drive_thermal.c
    filter/src/filter.c ctrl/src/ctrl.c ctrl/src/ctrl_loop.c
    wbc/src/wbc_body.c wbc/src/wbc_stack.c wbc/src/wbc_stack_lay.c wbc/src/wbc_solve.c wbc/src/wbc_solve_level.c
    wbc/src/wbc_solve_dual.c
    wbc/src/wbc_wrench.c wbc/src/wbc_wrench_maps.c
    wbc/src/wbc_cone.c wbc/src/wbc_shrunk.c wbc/src/wbc_model.c wbc/src/wbc_libm.c
    aero/src/aero.c aero/src/aero_turn.c aero/src/aero_learn.c aero/src/aero_share.c
    board/src/board_adc.c board/src/board_adc_burst.c board/src/board_clock.c board/src/board_selftest.c
    board/src/board_io.c board/src/board_imu.c board/src/board_imu_record.c board/src/board_angle.c
    board/src/board_cal.c board/src/board_flash.c
    board/src/board_pwm.c board/src/board_pwm_dt.c
    board/src/board_sync.c
    board/src/board_sto.c board/src/board_log.c
    board/src/board_daq.c
    board/src/board_thermal.c board/src/board_thermal_cal.c
    board/src/board_power.c
    board/src/board_drive.c board/src/board_ctrl.c board/src/board_joint.c board/src/board_boot.c board/src/board_mem.c
    board/src/board_console.c
    comms/src/console.c comms/src/wire.c comms/src/dev_uart.c
    comms/src/cmd.c comms/src/cmd_board.c comms/src/cmd_test.c
    comms/src/cmd_imu.c comms/src/cmd_angle.c comms/src/cmd_device.c
    comms/src/cmd_link.c comms/src/cmd_length.c
    comms/src/cmd_cal.c comms/src/cmd_gate_drivers.c comms/src/cmd_log.c
    comms/src/cmd_daq.c comms/src/cmd_time.c
    comms/src/cmd_power.c
    comms/src/cmd_drive.c comms/src/cmd_ctrl.c comms/src/cmd_wbc.c comms/src/cmd_boot.c
    comms/src/cmd_aero.c
    comms/src/testrig.c comms/src/link.c comms/src/link_report.c comms/src/say.c
)
set_source_files_properties(${COAXIAL_SOURCES} PROPERTIES
                            COMPILE_OPTIONS "-Wextra;-Wshadow")

# The build stamp's one unit compiles again when the stamp's clock moves (comms/inc/version.h): the build
# writes the clock here and hands the compiler the same as $SOURCE_DATE_EPOCH (tools/target/build_and_flash.py).
set(COAXIAL_STAMPED ${CMAKE_BINARY_DIR}/stamped)
if(NOT EXISTS ${COAXIAL_STAMPED})
    file(WRITE ${COAXIAL_STAMPED} "")
endif()
set_source_files_properties(comms/src/cmd_board.c PROPERTIES OBJECT_DEPENDS ${COAXIAL_STAMPED})

# -Wconversion, on exactly the files that include no HAL header.
set_source_files_properties(
    modbus/src/modbus_crc.c modbus/src/modbus_slave.c modbus/src/modbus_rtu.c
    comms/src/modbus_map.c
    shtp/src/shtp.c

    # Thermal: the lumped-node observer.
    thermal/src/thermal.c
    thermal/src/thermal_power.c
    thermal/src/thermal_ident.c
    thermal/src/thermal_ident_shadow.c
    thermal/src/thermal_app.c
    thermal/src/thermal_run.c
    daq/src/daq.c
    daq/src/daq_tone.c
    drive/src/drive.c drive/src/drive_mode.c drive/src/drive_rotor.c drive/src/drive_set.c drive/src/drive_math.c
    drive/src/drive_model.c
    drive/src/drive_observer.c drive/src/drive_thermal.c
    filter/src/filter.c
    wbc/src/wbc_body.c wbc/src/wbc_stack.c wbc/src/wbc_stack_lay.c wbc/src/wbc_solve.c wbc/src/wbc_solve_level.c
    wbc/src/wbc_solve_dual.c
    wbc/src/wbc_wrench.c wbc/src/wbc_wrench_maps.c
    wbc/src/wbc_cone.c wbc/src/wbc_shrunk.c wbc/src/wbc_model.c wbc/src/wbc_libm.c
    comms/src/cmd_aero.c
    comms/src/wire.c comms/src/cmd.c comms/src/cmd_board.c
    comms/src/cmd_test.c comms/src/cmd_imu.c comms/src/cmd_length.c comms/src/cmd_cal.c
    comms/src/cmd_gate_drivers.c
    comms/src/cmd_log.c comms/src/cmd_daq.c comms/src/cmd_time.c
    comms/src/cmd_power.c
    comms/src/cmd_drive.c comms/src/cmd_ctrl.c comms/src/cmd_wbc.c comms/src/cmd_boot.c
    comms/src/link.c comms/src/link_report.c comms/src/say.c
    PROPERTIES COMPILE_OPTIONS "-Wextra;-Wshadow;-Wconversion")

# The interrupt path the drive runs on, optimised whatever the preset.
set_source_files_properties(
    drive/src/drive.c drive/src/drive_mode.c drive/src/drive_rotor.c drive/src/drive_math.c drive/src/drive_model.c
    drive/src/drive_observer.c drive/src/drive_thermal.c
    # filter.c runs ONCE PER CONVERTER SAMPLE, which is the fastest thing on
    # this board - the boxcar's single add is the whole point of the first
    # stage, and at -O0 it is not a single add.
    filter/src/filter.c
    daq/src/daq.c
    daq/src/daq_tone.c
    # ctrl.c ticks inside the drive's sample.
    ctrl/src/ctrl.c ctrl/src/ctrl_loop.c
    wbc/src/wbc_body.c wbc/src/wbc_stack.c wbc/src/wbc_stack_lay.c wbc/src/wbc_solve.c wbc/src/wbc_solve_level.c
    wbc/src/wbc_solve_dual.c
    wbc/src/wbc_wrench.c wbc/src/wbc_wrench_maps.c
    wbc/src/wbc_cone.c wbc/src/wbc_shrunk.c wbc/src/wbc_model.c
    PROPERTIES COMPILE_OPTIONS "-O2;-fno-math-errno;-Wextra;-Wshadow;-Wconversion")
# Bit-exact elementary functions: no multiply fused into an add.
set_source_files_properties(
    wbc/src/wbc_libm.c
    PROPERTIES COMPILE_OPTIONS "-O2;-fno-math-errno;-ffp-contract=off;-Wextra;-Wshadow;-Wconversion")
# The frame's core as its host twin computes it, to the bit: no multiply fused into an add.
set_source_files_properties(
    aero/src/aero.c aero/src/aero_turn.c aero/src/aero_learn.c aero/src/aero_share.c
    PROPERTIES COMPILE_OPTIONS
    "-O2;-fno-math-errno;-ffp-contract=off;-Wextra;-Wshadow;-Wconversion")
set_source_files_properties(
    board/src/board_drive.c board/src/board_ctrl.c board/src/board_sync.c board/src/board_daq.c
    board/src/board_mem.c
    PROPERTIES COMPILE_OPTIONS "-O2;-fno-math-errno;-Wextra;-Wshadow")
# The thermal observer, in main() between the STO keepalive's edges: at -O0 a slice of its
# identification held main() 236 us, past what the chain's pump carries.
set_source_files_properties(
    thermal/src/thermal.c thermal/src/thermal_power.c
    thermal/src/thermal_ident.c thermal/src/thermal_ident_shadow.c
    thermal/src/thermal_app.c
    thermal/src/thermal_run.c
    PROPERTIES COMPILE_OPTIONS "-O2;-fno-math-errno;-Wextra;-Wshadow;-Wconversion")
# And the HAL in front of it: HAL_ADC_IRQHandler is every flag check in the
# peripheral before the callback runs, fifty thousand times a second.
set_source_files_properties(
    drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc.c
    drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc_ex.c
    DIRECTORY cmake/stm32cubemx
    PROPERTIES COMPILE_OPTIONS "-O2")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    modbus/inc
    daq/inc
    thermal/inc
    drive/inc
    filter/inc
    ctrl/inc
    wbc/inc
    aero/inc
    shtp/inc
    comms/inc
    board/inc
    boot/inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# The test ops (gate op 12, the stall) in the Debug image alone - Renode's and the bench's test image -,
# never in Release: test_emulator's census holds the Release ELF to no handler and no length row of one.
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CMD_TEST_OPS)
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# THE LINKER SCRIPT IS A DEPENDENCY OF THE LINK.
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES
    LINK_DEPENDS ${CMAKE_SOURCE_DIR}/STM32H753xx_FLASH.ld)

# The bootloader, the second image: sector 0, the shell the application arrives
# through (docs/BOOT.md).
add_subdirectory(boot)
