#-------------------------------------------------------------------------------
# Zephyr Example Application
#
# Copyright (c) 2021 Nordic Semiconductor ASA
# SPDX-License-Identifier: Apache-2.0
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
set(BOARD stm32h750vb_bldc)

cmake_minimum_required(VERSION 3.13.1)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(app LANGUAGES C)

# Verify that this sample is built through sysbuild to ensure MCUboot is
# automatically included and that sample specific MCUboot configurations are
# used when building MCUboot.
test_sysbuild()

target_sources(app PRIVATE
    src/main.c

    # platform
    src/platform/qspi_fixup.c
    src/platform/itcm_load.c

    # config: persistent parameters
    src/config/param_store.c
    src/config/board_info.c
    src/config/mps_calib.c
    src/config/motor_params.c

    # sensors
    src/sensors/as5047p.c
    src/sensors/as5047p_abi.c
    src/sensors/as5047p_shell.c
    src/sensors/adc_manager.c
    src/sensors/adc_shell.c

    # motor
    src/motor/pwm_timer.c
    src/motor/pwm_timer_shell.c
    src/motor/drv8334.c
    src/motor/drv8334_shell.c
    src/motor/foc_controller.c
    src/motor/foc_shell.c
    src/motor/motor_safety.c
    src/motor/motor_ident.c
    src/motor/motor_shell.c

    # comm
    src/comm/tja1043.c
    src/comm/tja1043_shell.c
    src/comm/lan8742.c
    src/comm/lan8742_shell.c
)

target_sources_ifdef(CONFIG_APP_AS5047P_CALIB app PRIVATE
    src/sensors/as5047p_calib.c
)

target_include_directories(app PRIVATE
    src/platform
    src/config
    src/sensors
    src/motor
    src/comm
)
