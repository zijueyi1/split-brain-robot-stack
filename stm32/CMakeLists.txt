# Firmware build for the STM32F407VET6 control board.
#
# Layout is split into board/ (CubeMX bring-up), app/ (control, bus, sense,
# console, tasks) and vendor/ (ST HAL, CMSIS, FreeRTOS, SEGGER RTT).
#
#
# Target: robot_mcu.elf, plus .bin/.hex, with a size report after every build.

cmake_minimum_required(VERSION 3.22)

project(robot_mcu VERSION 0.1.0 LANGUAGES C ASM)

if(NOT CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR "This is firmware: configure with --preset release so the arm-none-eabi toolchain file is used.")
endif()


# ---------------------------------------------------------------------------
# Compile/link interface shared by every translation unit
# ---------------------------------------------------------------------------
add_library(mcu_target INTERFACE)

target_compile_options(mcu_target INTERFACE
  -mcpu=cortex-m4
  -mthumb
  -mfpu=fpv4-sp-d16
  -mfloat-abi=hard
  -ffunction-sections
  -fdata-sections
  -fno-common
  -Wall
  -Wextra
  -Wno-unused-parameter
  $<$<CONFIG:Release>:-Os>
  $<$<CONFIG:Debug>:-Og;-g3>
)

target_compile_definitions(mcu_target INTERFACE
  USE_HAL_DRIVER
  STM32F407xx
)

target_include_directories(mcu_target INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/board
  ${CMAKE_CURRENT_SOURCE_DIR}/app/calib
  ${CMAKE_CURRENT_SOURCE_DIR}/app/control
  ${CMAKE_CURRENT_SOURCE_DIR}/app/bus
  ${CMAKE_CURRENT_SOURCE_DIR}/app/sense
  ${CMAKE_CURRENT_SOURCE_DIR}/app/console
  ${CMAKE_CURRENT_SOURCE_DIR}/app
  ${CMAKE_CURRENT_SOURCE_DIR}/app/tasks
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/st/Inc
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/cmsis/Device/ST/STM32F4xx/Include
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/cmsis/Include
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/rtos/include
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/rtos/portable/GCC/ARM_CM4F
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/rtos/CMSIS_RTOS_V2
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/segger
)

target_link_options(mcu_target INTERFACE
  -mcpu=cortex-m4
  -mthumb
  -mfpu=fpv4-sp-d16
  -mfloat-abi=hard
  -T${MCU_LINKER_SCRIPT}
  -Wl,--gc-sections
  -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/robot_mcu.map
  -Wl,--print-memory-usage
  -Wl,--no-warn-rwx-segments
  --specs=nano.specs
  --specs=nosys.specs
)

# ---------------------------------------------------------------------------
# Startup + board bring-up
# ---------------------------------------------------------------------------
set(BOARD_SOURCES
  board/startup_stm32f407xx.s
  board/system_stm32f4xx.c
  board/main.c
  board/bsp_it.c
  board/bsp_msp.c
  board/timebase.c
  board/clock.c
  board/fault.c
  board/bsp_gpio.c
  board/bsp_tim.c
  board/bsp_can.c
  board/bsp_i2c.c
)

# ---------------------------------------------------------------------------
# Application modules
# ---------------------------------------------------------------------------
set(APP_SOURCES
  app/app_boot.c
  app/tasks/tasks.c
  app/tasks/task_motor.c
  app/tasks/task_imu.c
  app/tasks/task_can_tx.c
  app/tasks/task_cmd.c
  app/tasks/task_house.c
  app/bus/can_io.c
  app/bus/can_selftest.c
  app/bus/can_codec.c
  app/control/motor.c
  app/control/pid.c
  app/control/encoder.c
  app/sense/imu.c
  app/sense/madgwick.c
  app/console/cli.c
  app/console/cli_cmds.c
  app/console/tlm.c
  vendor/segger/SEGGER_RTT.c
  vendor/segger/SEGGER_RTT_printf.c
)

# ---------------------------------------------------------------------------
# Vendor: ST HAL subset, FreeRTOS kernel, CMSIS-RTOS2 wrapper
# ---------------------------------------------------------------------------
set(HAL_SOURCES
  vendor/st/Src/stm32f4xx_hal.c
  vendor/st/Src/stm32f4xx_hal_cortex.c
  vendor/st/Src/stm32f4xx_hal_rcc.c
  vendor/st/Src/stm32f4xx_hal_rcc_ex.c
  vendor/st/Src/stm32f4xx_hal_gpio.c
  vendor/st/Src/stm32f4xx_hal_dma.c
  vendor/st/Src/stm32f4xx_hal_can.c
  vendor/st/Src/stm32f4xx_hal_i2c.c
  vendor/st/Src/stm32f4xx_hal_i2c_ex.c
  vendor/st/Src/stm32f4xx_hal_pwr.c
  vendor/st/Src/stm32f4xx_hal_pwr_ex.c
  vendor/st/Src/stm32f4xx_hal_tim.c
  vendor/st/Src/stm32f4xx_hal_tim_ex.c
  vendor/st/Src/stm32f4xx_hal_flash.c
  vendor/st/Src/stm32f4xx_hal_flash_ex.c
  vendor/st/Src/stm32f4xx_hal_flash_ramfunc.c
)

set(RTOS_SOURCES
  vendor/rtos/tasks.c
  vendor/rtos/queue.c
  vendor/rtos/list.c
  vendor/rtos/timers.c
  vendor/rtos/event_groups.c
  vendor/rtos/stream_buffer.c
  vendor/rtos/croutine.c
  vendor/rtos/portable/GCC/ARM_CM4F/port.c
  vendor/rtos/portable/MemMang/heap_4.c
  vendor/rtos/CMSIS_RTOS_V2/cmsis_os2.c
)

# ---------------------------------------------------------------------------
# Targets
# ---------------------------------------------------------------------------
add_library(hal STATIC ${HAL_SOURCES})
target_link_libraries(hal PUBLIC mcu_target)

add_library(rtos STATIC ${RTOS_SOURCES})
target_link_libraries(rtos PUBLIC mcu_target)

add_executable(robot_mcu ${BOARD_SOURCES} ${APP_SOURCES})
target_link_libraries(robot_mcu PRIVATE hal rtos)
set_target_properties(robot_mcu PROPERTIES OUTPUT_NAME robot_mcu SUFFIX ".elf")

add_custom_command(TARGET robot_mcu POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:robot_mcu> ${CMAKE_CURRENT_BINARY_DIR}/robot_mcu.bin
  COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:robot_mcu> ${CMAKE_CURRENT_BINARY_DIR}/robot_mcu.hex
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:robot_mcu>
  COMMENT "robot_mcu: text/data/bss"
)
