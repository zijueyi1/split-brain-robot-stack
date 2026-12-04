# Build notes

Environment measured on macOS arm64.

## Host side (ROS 2 packages)

- No native ROS 2 on macOS; there is no official Humble build for arm64 macOS.
- `colima` + `docker` are available with the `ros:humble-ros-base` image (arm64).
- **Mount caveat:** Colima only shares `$HOME` by default. Binding `<external-volume>/...` into the
  container yields an empty directory, so the build runs on a copy under `$HOME`:

  ```sh
  rsync -a . "$HOME/.cache/rk3588-ws/" && \
  docker run --rm -v "$HOME/.cache/rk3588-ws:/ws" -w /ws ros:humble-ros-base \
    bash -lc "source /opt/ros/humble/setup.bash && colcon build --base-paths app/src --packages-select robot_can_gateway robot_bringup robot_sim"
  ```

- Running with `--base-paths app/src --continue-on-error` reproduces the expected
  configure failure of `robot_ai` alongside the three buildable packages.

### Result per package

Measured in `ros:humble-ros-base` on a clean copy under `$HOME`:

| package | result | what blocks it |
|---|---|---|
| `robot_can_gateway` | **builds** (5.16 s) | — needs CAN hardware to *run*, not to build |
| `robot_bringup` | **builds** (0.38 s) | data-only package (launch, params, URDF, map) |
| `robot_sim` | **builds** (0.44 s) | data-only package (world, description) |
| `robot_ai` | **fails at configure** (0.56 s) | `find_package(vision_msgs)`, then `find_library(rknnrt)` |

`robot_ai` fails in two stages, in this order, and both are real:

1. `vision_msgs` and `cv_bridge` are not in the base image. They are installable
   (`apt-get install ros-humble-vision-msgs ros-humble-cv-bridge` from `packages.ros.org`),
   and after installing them the failure moves on to:
2. `Could not find RKNN_LIB using the following names: rknnrt, /usr/lib`. `librknnrt` is the
   Rockchip NPU runtime; it is in no Ubuntu or ROS archive, and the RKNN model blob is not
   carried here either. This one is not fixable in a container.

No stub `librknnrt.so` was created to make the build green: linking against a stub proves
nothing about the inference path and hides the dependency that actually matters.

For `robot_ai` and the STM32 application modules, `sh tests/host/run.sh` builds and runs
host behavioral suites (Clang `-std=c11` / `-std=c++17 -Wall -Wextra -Werror` with
`-fsanitize=address,undefined`) directly against `stm32/app/bus/{can_io.c,can_codec.c}`,
`stm32/app/control/{motor.c,encoder.c,pid.c}`, `stm32/app/sense/madgwick.c`,
`app/src/robot_ai/src/postproc/{decode.cpp,nms.cpp,yolo_postprocess.cpp}`, and
`app/src/robot_ai/include/robot_ai/keepout_projection.hpp`. Temporary test binaries are
built in a scratch directory and removed automatically on exit via `trap`.
`app/src/robot_ai/src/nodes/keepout_publisher.cpp` also passes `-std=c++17 -fsyntax-only`
against ROS 2 Humble headers when a minimal `vision_msgs` message declaration is supplied.

## MCU side (STM32F407VET6 firmware)

- Toolchain: `arm-none-eabi-gcc` 14.2.1 from
  `~/opt/arm-gnu-toolchain-14.2.rel1-darwin-arm64-arm-none-eabi` (has newlib). The Homebrew
  `arm-none-eabi-gcc` 16.2.0 is **not** usable — it ships without newlib and fails on
  `<stdint.h>`.
- **STM32CubeMX is not installed.** The two `.ioc` files are kept as the device description of
  record, but they cannot be regenerated here, so everything CubeMX normally emits
  (clock tree, MSP, IRQ table, peripheral handles) is checked in as hand-maintained source.
  See the next section for what that implies and how to reproduce it with CubeMX.
- The original MDK-ARM project layout shipped **no linker script and no GCC-assembler startup
  file**: only an armcc startup file and an untracked `.uvprojx` existed, giving no
  reproducible GCC firmware build. Both are supplied here — with their provenance stated
  below, because "it builds" is not the same claim as "both files are vendor-generated".

## Provenance of the two files that had to be supplied

### Startup file: `stm32/board/startup_stm32f407xx.s` — CMSIS template, not hand-written

It is the unmodified **CMSIS GCC template** (`Templates/gcc/startup_stm32f407xx.s` from the
STM32F4xx CMSIS Device pack, identical modulo CRLF line endings). Nothing was hand-written.
The original MDK-ARM build used the armcc variant (`AREA`/`EQU`/`SPACE` syntax, ~28 KB)
which `arm-none-eabi-gcc` cannot assemble; using the CMSIS GCC template is a toolchain
selection rather than new code.

### Linker script: `stm32/cmake/stm32f407ve_flash.ld` — written from the datasheet

Stated plainly: **this file is not from CubeMX and not from a Keil scatter file.** No `.ld`,
`.sct`, or `.uvprojx` existed on disk to transcribe from. The memory map comes from the
STM32F407VE device datasheet:

| region | origin | length | source |
|---|---|---|---|
| FLASH | `0x08000000` | 512 KiB | STM32F407VET6 = 512 KiB flash |
| RAM | `0x20000000` | 128 KiB | SRAM1 112 KiB + SRAM2 16 KiB, contiguous |
| CCMRAM | `0x10000000` | 64 KiB | core-coupled RAM, not DMA-visible, unused by this build |

Confidence: the device part number and package are confirmed by the `.ioc`
(`Mcu.UserName=STM32F407VETx`, `Mcu.Package=LQFP100`) and the flash size by the part number.
The section set (`.isr_vector`, `.text`, `.rodata`, `.data >RAM AT> FLASH`, `.bss`,
`.ARM.exidx`, init/fini arrays, a `._user_heap_stack` floor, `/DISCARD/ libc.a libm.a`) matches
what the CMSIS GCC startup expects and what a CubeMX-generated `.ld` for this family contains.

Uncertainty worth knowing: **this script has never been validated against CubeMX, and
nothing in it has been checked on hardware.** There is no board here. A CubeMX regeneration
(see below) produces a `.ld` that should be diffed against this one, and the flash/RAM split
is the thing to compare — if CubeMX reports a different SRAM layout for this exact part, its
answer wins.

## CubeMX generation, for anyone who has it

1. open `stm32/board/prj.ioc` — MDK-ARM V5.27 project, `STM32F407VETx` LQFP100, 168 MHz from
   8 MHz HSE, CAN1 + I2C1 + TIM1/2/3/4/8 + TIM6 as the HAL time base, FreeRTOS CMSIS-V2 with
   one default task;
2. set `Project Manager -> Toolchain/IDE` to `CMake`, and `Code Generator -> Generated files:
   keep user code` so the `USER CODE` blocks survive;
3. generate into a **scratch directory**, never over `stm32/board/`, then diff.

What a regeneration would overwrite, and what it would not touch:

| would be overwritten by CubeMX | would be kept (USER CODE / not CubeMX-owned) |
|---|---|
| `board/main.c` (the `USER CODE` blocks survive) | `board/clock.c`, `board/fault.c`, `board/timebase.c` — moved out of `main.c`, so CubeMX would re-emit duplicates in `main.c`; the diff tells you which to delete |
| `board/bsp_gpio.c`, `bsp_tim.c`, `bsp_can.c`, `bsp_i2c.c` and their headers | `stm32/app/**`, `stm32/cmake/**`, `CMakePresets.json` |
| `board/bsp_it.c`, `board/bsp_it.h`, `board/bsp_msp.c`, `board/main.h`, `board/stm32f4xx_hal_conf.h` | `stm32/vendor/**` (not a CubeMX output directory) |
| `board/FreeRTOSConfig.h`, `board/system_stm32f4xx.c` | `board/startup_stm32f407xx.s` if the toolchain is set to CMake+GCC (it re-emits the same CMSIS template) |

`prj_baremetal.ioc` is the same board without FreeRTOS. It is kept because it is the only
record of the peripheral set before the RTOS was added; nothing here builds from it.

Regenerating would also want to restore the armcc startup and the `MDK-ARM/` project files;
this repository does not need them and does not track them (`.gitignore` also drops `*.sct`).

## Build output (the numbers in `docs/firmware-size.md` come from here)

```sh
export PATH="$HOME/opt/arm-gnu-toolchain-14.2.rel1-darwin-arm64-arm-none-eabi/bin:$PATH"
cmake --preset release && cmake --build --preset release
```

```text
-- The C compiler identification is GNU 14.2.1
-- Detecting C compiler ABI info - done
-- Check for working C compiler: .../bin/arm-none-eabi-gcc - skipped
[61/61] Linking C executable stm32/robot_mcu.elf; robot_mcu: text/data/bss
Memory region         Used Size  Region Size  %age Used
           FLASH:       59216 B       512 KB     11.29%
             RAM:       36728 B       128 KB     28.02%
          CCMRAM:           0 B        64 KB      0.00%

   text    data     bss     dec     hex  filename
  58720     484   36252   95456   174e0  .../build/release/stm32/robot_mcu.elf
```

`text + data` = 59 204 B; the linker reports `FLASH: 59216 B` because `.text` and `.rodata`
alignment leave 12 bytes of padding in flash (8 B after `.isr_vector` from `0x08000188` to
`0x08000190`, and 4 B before `.rodata` from `0x0800cf14` to `0x0800cf18`). Linker `RAM` used
is `.data` (`476 B`) + `.bss` (`34 716 B`) + `._user_heap_stack` (`1 536 B`) = `36 728 B`,
while `.init_array` (`4 B`) and `.fini_array` (`4 B`) occupy flash only even though `size`
sums them into `data` (`484 B`). Both sets of numbers are real: `size` reports ELF sections,
while `--print-memory-usage` reports physical region reservations.

The `debug` preset (`-Og -g3`) compiles and links cleanly as well: `text = 64 212`,
`data = 484`, `bss = 36 260` (`FLASH: 64 708 B / 12.34%`, `RAM: 36 736 B / 28.03%`).

## Missing items (explicit list)

| item | why it matters | workaround used here |
|---|---|---|
| STM32CubeMX | cannot re-emit `board/` from the `.ioc` | board sources checked in and maintained by hand |
| `armcc` / Keil MDK | original MDK project files not present | GCC toolchain file + linker script + CMSIS GCC startup |
| FreeRTOS **GCC** port | initial drop included RVDS port only | GCC/ARM_CM4F port files from FreeRTOS V10.6.x (see `NOTICE`) |
| RKNN runtime (`librknnrt`) | `robot_ai` links against it | package fails to configure here; failure recorded in `docs/scope-and-limits.md` |
| `vision_msgs`, `cv_bridge` | `robot_ai` includes both | installable in the container, but the package still stops at `librknnrt` |
| Orbbec / Slamtec drivers | needed to actually drive sensors | external dependencies, never vendored here |
| CAN transceiver, IMU, motors | needed to run the firmware | nothing in this tree has been executed on hardware |

## Reproducing the firmware build from scratch

```sh
export PATH="$HOME/opt/arm-gnu-toolchain-14.2.rel1-darwin-arm64-arm-none-eabi/bin:$PATH"
cmake --preset release          # -DCMAKE_TOOLCHAIN_FILE=stm32/cmake/arm-none-eabi.cmake
cmake --build --preset release
arm-none-eabi-size build/release/stm32/robot_mcu.elf
```

Size numbers across milestones are recorded in `docs/firmware-size.md`.

## Two build-blocking gaps closed in configuration

1. **No GCC startup / linker script.** See the provenance section above: the startup is the
   unmodified CMSIS GCC template, and the linker script is written from the datasheet (not
   CubeMX-validated).
2. **The RVDS-only FreeRTOS port.** See `NOTICE`; the GCC port also exposed a tick-width
   mismatch (`configTICK_TYPE_WIDTH_IN_BITS` was set, while the `TICK_TYPE_WIDTH_*` symbols it
   compares against did not exist in the V10.3.1 kernel headers), which made `TickType_t`
   16-bit. The three missing symbols are defined in `stm32/board/FreeRTOSConfig.h`.

Other items seen during linking, and why they are left as-is:

- `_write`, `_read`, `_fstat`, `_isatty`, `_close`, `_kill`, `_getpid`, `_lseek` come from
  `--specs=nosys.specs` and are never called: the firmware writes through SEGGER RTT, not stdio.
- `LOAD segment with RWX permissions` is the normal shape of a Cortex-M image (`.data` is
  copied from flash into RAM at startup); suppressed with `-Wl,--no-warn-rwx-segments` so the
  console output stays readable.

## State of the tree

`stm32/board/` separates CubeMX peripheral setup (`bsp_gpio.c`, `bsp_tim.c`, `bsp_can.c`,
`bsp_i2c.c`, `bsp_it.*`, `bsp_msp.c`) from the `main.c` entry point (`clock.c`, `fault.c`,
`timebase.c` in their own translation units). `stm32/board/stm32f4xx_hal_conf.h` preserves its
original CRLF line endings untouched; `git status` is clean with no stashed or untracked files.

## Known gaps and implementation notes

1. **Attitude filter wiring vs hardware tuning.** `madgwick_update()` and
   `madgwick_get_attitude()` are wired into `task_imu.c` at 250 Hz (clamped `HAL_GetTick()`
   `dt`, 20 Hz AK8963 magnetometer fusion, degenerate-norm and `asinf` clamping in
   `madgwick.c`, mutex-protected `g_attitude` snapshot in `tlm.c`), so `madgwick.o` is linked
   and `tlm imu` emits computed Euler angles rather than `{0,0,0}`. Filter gain tuning
   (`MADGWICK_BETA = 0.1f`, magnetometer mounting alignment) still requires real hardware.
2. **`clamp_i` in `app/src/robot_ai/src/postproc/decode.cpp` is dead.** `clang++ -Wall -Wextra`
   warns about `-Wunused-function` on line 33; kept untouched rather than changing dead helper
   declarations while hardening `process_branch_fp32()` DFL channel bounds.
3. **`HAL_TIM_PeriodElapsedCallback` is load-bearing.** It is the only call to `HAL_IncTick()`
   in the image (`stm32/board/timebase.c:150`), so without it `HAL_GetTick()` never advances
   and every `HAL_Delay()` in the IMU bring-up spins forever — a silent hang with no error, no
   fault, and no log line. Because `stm32f4xx_hal_tim.c` declares the callback `__weak`,
   omitting it from `timebase.c` links cleanly with zero warnings while shrinking `text` by 32 B.
   The size ledger in `docs/firmware-size.md` and `arm-none-eabi-nm` symbol checks exist to
   catch regressions where a `text` figure shrinks unexpectedly during a refactor.
4. **`stm32f4xx_hal_conf.h` keeps its template header comment.** Line 4 still reads
   `@file stm32f4xx_hal_conf_template.h` inside the 495-line header; left untouched so the
   CubeMX-owned file keeps its exact vendor structure and CRLF line endings.
5. **CRLF is preserved, not normalised.** 57 of 329 tracked files use CRLF, including the
   CubeMX-emitted board files, `.ioc` descriptors, and the `stm32/vendor/rtos/` drop. There
   is no `.gitattributes`; line endings stay untouched.
6. **`bsp_tim.c` is 547 lines and is intentionally unsplit.** It holds CubeMX's generated shape
   (one init function per timer plus the five MSP callbacks), so any future CubeMX regeneration
   produces a minimal diff instead of conflicting across split files.
