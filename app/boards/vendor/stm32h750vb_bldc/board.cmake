# SPDX-License-Identifier: Apache-2.0

board_runner_args(dfu-util "--pid=0483:df11" "--alt=0" "--dfuse")
board_runner_args(jlink "--device=STM32H735IG" "--speed=4000")
#board_runner_args(openocd --target-handle=_CHIPNAME.cpu0)
#board_runner_args(openocd --cmd-pre-init "source [find interface/stlink.cfg]")
#board_runner_args(openocd --cmd-pre-init "source [find target/stm32h7x.cfg]")
board_runner_args(stm32cubeprogrammer "--port=swd" "--reset-mode=hw")
board_runner_args(stm32cubeprogrammer "--extload=/home/paul/zephyrproject/STM32H750VB_DRV8334/W25Q128_STM32H750VBT.stldr")
board_runner_args(openocd --config "${CMAKE_CURRENT_LIST_DIR}/support/openocd.cfg")


include(${ZEPHYR_BASE}/boards/common/stm32cubeprogrammer.board.cmake)
include(${ZEPHYR_BASE}/boards/common/dfu-util.board.cmake)
include(${ZEPHYR_BASE}/boards/common/openocd.board.cmake)
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)

set(BOARD_FLASH_RUNNER openocd)


