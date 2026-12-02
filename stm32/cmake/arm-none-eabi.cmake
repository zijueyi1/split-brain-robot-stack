# CMake toolchain for the STM32F407 target (arm-none-eabi, bare metal).
#
# Use via CMakePresets.json or -DCMAKE_TOOLCHAIN_FILE=stm32/cmake/arm-none-eabi.cmake
# The compiler must have newlib; the Homebrew arm-none-eabi-gcc 16.x build does not.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Compiler checks must link nothing: there is no libc startup for the host here.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(TOOLCHAIN_PREFIX arm-none-eabi- CACHE STRING "Cross toolchain prefix")

set(CMAKE_C_COMPILER   ${TOOLCHAIN_PREFIX}gcc)
set(CMAKE_ASM_COMPILER ${TOOLCHAIN_PREFIX}gcc)
set(CMAKE_CXX_COMPILER ${TOOLCHAIN_PREFIX}g++)
set(CMAKE_AR           ${TOOLCHAIN_PREFIX}ar)
set(CMAKE_ASM_AR       ${TOOLCHAIN_PREFIX}ar)
set(CMAKE_RANLIB       ${TOOLCHAIN_PREFIX}ranlib)
set(CMAKE_OBJCOPY      ${TOOLCHAIN_PREFIX}objcopy)
set(CMAKE_OBJDUMP      ${TOOLCHAIN_PREFIX}objdump)
set(CMAKE_SIZE         ${TOOLCHAIN_PREFIX}size)

# Linker script is passed through MCU_LINKER_SCRIPT so the same toolchain file can
# serve more than one board later.
set(MCU_LINKER_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/stm32f407ve_flash.ld"
    CACHE FILEPATH "Linker script for the firmware image")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
