# Design Q&A — the trade-off log

Architectural and memory-map trade-offs behind the split-brain robot stack. Every
claim below points to a file path, byte count, symbol lookup, or build output on
the current tree; where an answer rests on reasoning or still awaits physical
hardware, that boundary is stated explicitly.

---

## Q1. Why do the MCU firmware and the ROS 2 packages share a repository but not a build system?

Because they are two artefacts with two toolchains, two target machines, and two
failure modes; the only interface they genuinely share is the 9-ID classic CAN
contract.

The top-level file states this boundary and adds exactly one subdirectory
(`CMakeLists.txt:1-11,23`). `stm32/CMakeLists.txt:13-15` refuses to configure at
all when not cross-compiling — a guard against being swept into a host build
and producing a binary for the wrong architecture. The ROS side is not a CMake
subdirectory: `colcon` walks `app/src` via `ament_cmake`, and nothing in
`CMakeLists.txt` mentions it.

Why not unify: mixing the two in one CMake tree produces include paths that are
wrong for both (`CMakeLists.txt:7-9`), and it would couple the bare-metal
firmware build to a `ros:humble-ros-base` container image needed only for the
Linux packages (`docs/BUILD-NOTES.md:5-19`).

**What it costs.** Two commands, two build stories, and asymmetric verification on
macOS:

- `robot_can_gateway` (5.16 s), `robot_bringup` (0.38 s), and `robot_sim`
  (0.44 s) build cleanly in `ros:humble-ros-base` (`docs/BUILD-NOTES.md:21-30`).
- `robot_ai` stops at `find_package(vision_msgs)` / `find_library(RKNN_LIB rknnrt)`
  in the container, so its pure-C++ post-processing (`decode.cpp`, `nms.cpp`,
  `yolo_postprocess.cpp`) and pixel-projection math (`keepout_projection.hpp`,
  shared with `keepout_publisher.cpp`) are verified on host via `sh tests/host/run.sh`
  under `-fsanitize=address,undefined` (`docs/scope-and-limits.md`), while the
  ROS 2 node wrappers in `robot_ai` remain unlinked without `vision_msgs` and `librknnrt`.

**One-line answer.** One repository, two artefacts: a bare-metal firmware build
on the host toolchain and a ROS 2 package set in a container, kept apart so
neither toolchain breaks the other.

---

## Q2. Why is `stm32/vendor/` kept untouched while application and board files are separated by responsibility?

Because third-party vendor drops should be inspectable against their origin
without diff noise, whereas board configuration and application modules benefit
from clean unit boundaries.

The one addition inside `stm32/vendor/rtos/` is a compiler port rather than a
modification: the FreeRTOS drop originally shipped only the RVDS (`armcc`) port,
which `arm-none-eabi-gcc` cannot assemble, so the matching GCC/ARM_CM4F port
(`port.c`, `portmacro.h`) from FreeRTOS V10.6.x was placed alongside it with no
FreeRTOS kernel file edited (`NOTICE:37-44`).

**What it costs.** Roughly 93.9 % of the repository line count lives in
`stm32/vendor/` and is third-party code (`245 646` lines out of `261 648` lines
across the tree, checkable with `find stm32/vendor -type f -print0 | xargs -0 wc -l | tail -1`
and `find . -type f -not -path './.git/*' -print0 | xargs -0 wc -l | tail -1`).
Keeping the unused RVDS port beside the GCC port avoids deleting files inside
a vendor directory; the only provenance record needed for those files is `NOTICE`.

**One-line answer.** Keep vendor code byte-identical so `NOTICE` settles its
provenance, and restrict modular splits to `stm32/board/`, `stm32/app/`, and
`app/src/`.

---

## Q3. What do `text 58 720 / data 484 / bss 36 252` actually consist of?

They are three different memory classes behind one summary line, and the section
table plus linker region usage explain every byte:

```sh
arm-none-eabi-size build/release/stm32/robot_mcu.elf
#    text    data     bss     dec     hex  filename
#   58720     484   36252   95456   174e0  build/release/stm32/robot_mcu.elf
arm-none-eabi-objdump -h build/release/stm32/robot_mcu.elf
```

| `size` column | built from | bytes |
|---|---|---:|
| `text` 58 720 | `.isr_vector` 392 + `.text` 52 612 + `.rodata` 5 708 + `.ARM` 8 | 58 720 |
| `data` 484 | `.data` 476 + `.init_array` 4 + `.fini_array` 4 | 484 |
| `bss` 36 252 | `.bss` 34 716 + `._user_heap_stack` 1 536 | 36 252 |

`text` lives in flash; `data` is initialised RAM whose load image also sits in
flash; `bss` is zeroed RAM occupying no space in flash. The sum `text + data`
is `59 204 B`, while `--print-memory-usage` reports `FLASH: 59 216 B` (11.29 % of
512 KiB). Those 12 bytes come from two alignment gaps visible in `objdump -h`:
8 B after `.isr_vector` (`0x08000188` -> `.text` at `0x08000190`) and 4 B before
`.rodata` (`0x0800cf14` -> `0x0800cf18`), placing the end of `.data`'s LMA at
`0x0800e750`.

In SRAM, `data + bss` in `size` is `36 736 B`, while `--print-memory-usage`
reports `RAM: 36 728 B` (28.02 % of 128 KiB, `0x20008f78 - 0x20000000`). The
8-byte difference is `.init_array` (4 B) + `.fini_array` (4 B), which live only
in flash (`LMA = VMA`) while `size` groups them under `data`. Both figures are
documented in `docs/BUILD-NOTES.md:148-155`.

What the totals hide is that `bss` is largely one configuration constant:

```sh
arm-none-eabi-nm --size-sort -S build/release/stm32/robot_mcu.elf | grep " [bB] " | tail -10
# 20008124 00000400 b Timer_Stack.0      1024   <- from ucHeap, counted once
# 20001621 00000400 b _acUpBuffer        1024   <- SEGGER RTT up-buffer
# 20001b6c 00000460 b pxReadyTasksLists  1120
# 20000664 00000908 b rx_ring            2312   <- CAN RX ring (64 x 36 + 8)
# 20002124 00006000 b ucHeap            24576   <- configTOTAL_HEAP_SIZE (FreeRTOSConfig.h:71)
```

Nearly 68 % of `bss` (`67.8 %`) is `ucHeap`, and all five task stacks
(`768 + 1024 + 768 + 1024 + 768 = 4 352 B`, `stm32/app/tasks/tasks.c:33-69`) are
allocated out of that pool rather than adding on top of it. `rx_ring` measures
`2 312 B` because `CanFrame` holds `CAN_RxHeaderTypeDef` (seven `uint32_t` fields,
28 B, `stm32/vendor/st/Inc/stm32f4xx_hal_can.h:183-207`) plus `data[8]` = 36 B,
giving `64 × 36 + 8 = 2 312 B` (`stm32/app/bus/can_bus.h:53-64`).

**One-line answer.** `text` is flash code/rodata, `data` includes 8 B of
flash-only init arrays alongside 476 B of RAM, and 67.8 % of `bss` is the
single FreeRTOS `heap_4` pool.

---

## Q4. Why is three-quarters of a kilobyte of newlib locale and stdio in the image, for one telemetry line?

Because that line is the only CPU-load measurement the firmware has, and newlib's
`sprintf` is the cheapest way to format it — cheap, not free.

The link map (`build/release/stm32/robot_mcu.map`) pulls in `libc_a-findfp.o`,
`libc_a-locale.o`, `libc_a-impure.o`, and `_svfprintf_r` because `tasks.c` /
`task_house.c` link `sprintf` via `vTaskGetRunTimeStats(rt_buf)`:

| symbol | section | bytes | owner |
|---|---|---:|---|
| `__global_locale` | `.data` | 364 | newlib `libc_a-locale.o` |
| `__sf` | `.bss` | 312 | newlib `libc_a-findfp.o` |
| `_impure_data` | `.data` | 76 | newlib `libc_a-impure.o` |
| `__sglue` | `.data` | 12 | newlib `libc_a-findfp.o` |
| `_impure_ptr` | `.data` | 4 | newlib `libc_a-impure.o` |

That totals `768 B` of RAM — `456 B` of the `476 B` `.data` in Q3 plus `312 B`
in `.bss` — alongside `_svfprintf_r` in flash. `task_house.c:39` calls
`vTaskGetRunTimeStats(rt_buf)` every 500 ms and prints the result as a key-value
line (`task_house.c:22-42`), enabled by `configGENERATE_RUN_TIME_STATS 1` and
`configUSE_STATS_FORMATTING_FUNCTIONS 1` (`stm32/board/FreeRTOSConfig.h:87-88`).
Everything else in console output uses `SEGGER_RTT_printf`, and CLI parsing uses
`sscanf`, `atoi`, and `atof` (`stm32/app/console/cli.c:36-61`).

**What it costs, and what the alternatives cost.** `768 B` of `128 KiB` (0.59 %)
plus the `printf` core in flash. Disabling `configUSE_STATS_FORMATTING_FUNCTIONS`
deletes `vTaskGetRunTimeStats`; formatting percentages manually into RTT would
avoid `sprintf`, at the cost of writing custom task-list formatting. The
run-time counter itself is also coarse: `portGET_RUN_TIME_COUNTER_VALUE()` maps
to `xTaskGetTickCount()` (`FreeRTOSConfig.h:90`), the 1 kHz kernel tick, so a
task running under 1 ms per 500 ms window can round to 0 % until a finer timer
is wired and checked on hardware.

**One-line answer.** The 768 B is the RAM cost of an on-target `top` line:
newlib's `sprintf` pulls in stdio/locale state, and removing it means either
dropping runtime stats or hand-formatting the table.

---

## Q5. Why are the linker script's stack and heap floors 0x400 and 0x200, when FreeRTOS already owns 24 576 B?

Because they are a link-time tripwire rather than the actual runtime pools: they
turn RAM exhaustion into a linker error instead of silent stack corruption at the
first interrupt.

`_estack = ORIGIN(RAM) + LENGTH(RAM)` puts the main stack pointer at `0x20020000`,
the top of the 128 KiB SRAM region, and `._user_heap_stack` reserves `0x200`
(512 B) + `0x400` (1 024 B) at the end of `.bss`
(`stm32/cmake/stm32f407ve_flash.ld:15-18,118-126`). Because `.bss` ends at
`0x20008978` (already 8-byte aligned), `._user_heap_stack` measures `0x600`
(`1 536 B`), placing `_end` of reserved RAM at `0x20008f78` (`36 728 B`, 28.02 %).
From `0x20008f78` up to `_estack` (`0x20020000`) remain `94 344 B` (~92.1 KiB)
for MSP. Meanwhile `libc.a` is discarded (`stm32/cmake/stm32f407ve_flash.ld:128-132`)
and FreeRTOS uses `heap_4` in `.bss`, so the 512 B heap floor exists purely to
enforce headroom at link time (`:113-117`).

Two device facts in the same file are worth noting: `RAM (xrw) : LENGTH = 128K`
combines contiguous SRAM1 (112 KiB) + SRAM2 (16 KiB), and `CCMRAM 64K` is
declared and currently unused (`0 B`). CCM is not DMA-visible — so CAN or I2C
DMA buffers cannot move there — though the FreeRTOS heap could if SRAM pressure
ever rose above 28 %.

**What it costs.** A hand-written linker script carries no vendor authority until
checked against CubeMX or hardware. The part number and package match `.ioc`
(`Mcu.UserName=STM32F407VETx`, `Mcu.Package=LQFP100`, `stm32/board/prj.ioc:36,72`),
as stated in `docs/BUILD-NOTES.md:79-101`, while pre-scheduler MSP peak depth
against the `1 024 B` floor remains unmeasured without an STM32 board (unlike
task watermarks in `task_house.c:27-32`, which cover FreeRTOS task stacks only).

**One-line answer.** The two constants are a link-time headroom guard, the real
MSP uses the ~92.1 KiB above them, and the memory layout awaits CubeMX diffing
and board boot verification.

---

## Q6. Why is there no top-level `LICENSE`, and what does that decision forbid?

Because a licence is a claim of ownership, and this tree mixes code written here,
vendor libraries from ST/Arm/Amazon/SEGGER, and logic written around an
unlicensed source tree.

That source tree's README shows an MIT badge without shipping a `LICENSE` file
(`docs/scope-and-limits.md:7-9`), so default copyright ("all rights reserved")
applies to it. Two consequences follow (`docs/scope-and-limits.md:5-14`): this
repository is not a redistribution of that source tree, and it is published as a
capability sample with no release engineering, no packaging, and no commercial
distribution (`README.md:3-9`, `NOTICE:64-68`).

Adding a permissive top-level `LICENSE` would claim rights the repository does
not hold: `stm32/vendor/` already carries ST's BSD-3-Clause, Arm's Apache-2.0,
Amazon's MIT, and SEGGER's permissive terms (`NOTICE:25-52`), and a tree built
around an unlicensed source cannot be relicensed at the root.

**What it costs.** Any reviewer or downstream user who needs explicit OSI licence
terms across the whole repo cannot adopt it as a library without obtaining
rights from the original author. The same boundary keeps `ros2_astra_camera`
out of this tree because its `package.xml` reads `TODO: License declaration`
(`docs/scope-and-limits.md:33`).

**This is a judgement; the basis is** the per-component licence inventory in
`NOTICE` and the absence of any `LICENSE` file in the original source tree: a
README badge does not substitute for a `LICENSE` file, so the repository stays
conservative in the direction that protects third-party rights rather than
over-claiming.

**One-line answer.** You can only license what you own; `NOTICE` documents
provenance per component, and the repository states plainly that it is not for
sale.

---

## Q7. Why is `rknn_api.h` kept verbatim, and why are the 16 634-line and 37 308-line drivers absent?

Because a vendor ABI header and an external sensor driver fail in opposite
directions: the header is needed verbatim to type-check call sites, whereas the
drivers belong in their own source trees.

`app/src/robot_ai/include/robot_ai/rknn_api.h` is 792 lines of Rockchip
proprietary declarations kept untouched (`docs/scope-and-limits.md:43-45`).
Reformatting or trimming it without a live RK3588 NPU toolchain would risk
diverging from the binary ABI of `librknnrt`.

The two absent driver trees are external ROS 2 packages: `robot_rplidar`
(16 634 lines, `Copyright (c) 2009-2014 RoboPeak Team` / `(c) 2014-2018 Shanghai
Slamtec Co., Ltd.`) and `ros2_astra_camera` (37 308 lines, `TODO: License
declaration` in `astra_camera/package.xml`, `docs/scope-and-limits.md:32-33`).
Together they account for over 54 000 lines, none written here, and bundling or
reformatting code whose terms are unclear would cross the boundary explained in
Q6 against sensors that are not even attached here.

**What it costs.** The repository cannot drive lidar or depth hardware out of
the box: those drivers are external runtime dependencies (`NOTICE:9-20`,
`README.md:19-26`), leaving this tree focused on the STM32 control loop, the
CAN gateway, and the RKNN node/post-processing interface.

**One-line answer.** Keep `rknn_api.h` verbatim because it is the NPU ABI, and
leave external sensor drivers out so no third-party driver is misattributed or
shipped under unclear terms.

---

## Q8. Why maintain a milestone size ledger alongside `arm-none-eabi-nm` symbol checks — and what did they catch?

Because `--gc-sections` can discard a silent regression with zero compiler
warnings, making an unexpected `text` *shrink* a diagnostic rather than a win.

When `timebase.c` was separated from `main.c` (`HAL_InitTick`,
`HAL_SuspendTick`, `HAL_ResumeTick`), an early cut omitted
`HAL_TIM_PeriodElapsedCallback` — the sole caller of `HAL_IncTick()` in the
firmware (`stm32/board/timebase.c:150`). Because the HAL declares
`HAL_TIM_PeriodElapsedCallback` as `__weak`
(`stm32/vendor/st/Src/stm32f4xx_hal_tim.c:5657`), the empty weak implementation
satisfied the linker with zero errors or warnings while shrinking `text` by 32 B.
Without `HAL_IncTick()`, `HAL_GetTick()` would freeze and every `HAL_Delay()`
during IMU bring-up (`imu_init()`) would hang indefinitely (`docs/BUILD-NOTES.md:218-224`).

Checking `arm-none-eabi-nm` caught the address pointing at the weak stub instead
of `timebase.c`. Moving the callback next to `htim6` restored the single strong
definition verified on the current ELF:

```sh
arm-none-eabi-nm build/release/stm32/robot_mcu.elf | grep HAL_TIM_PeriodElapsedCallback
# 08000e50 00000014 T HAL_TIM_PeriodElapsedCallback
```

Conversely, when `madgwick_update()` and `madgwick_get_attitude()` were later
wired into `task_imu.c` alongside the 200 ms watchdog and CAN/IMU guards, the
expected jump (`+4 500 B` flash in `docs/firmware-size.md`) confirmed that
`madgwick.c.obj` and `libm` float math were genuinely linked instead of dead-stripped.

**One-line answer.** Size drops during pure structural moves signal missing
strong symbols, so tracking milestones in `docs/firmware-size.md` and checking
`arm-none-eabi-nm` guards against silent `__weak` regressions.

---

## Q9. If the tree were started again tomorrow, what would change?

Six concrete changes, in order of impact:

1. **Generate the linker script from CubeMX, not from the datasheet.** The memory
   map in `stm32/cmake/stm32f407ve_flash.ld` comes from the STM32F407VE datasheet
   and `.ioc` metadata (`docs/BUILD-NOTES.md:79-101`). Running CubeMX into a
   scratch directory and diffing its `.ld` (`docs/BUILD-NOTES.md:103-120`) would
   settle the SRAM split immediately.
2. **Power the board before locking documentation numbers.** MSP peak usage,
   task stack high-water marks, `vTaskGetRunTimeStats()` 1 ms granularity, and
   `MADGWICK_BETA` tuning all require one live RTT session.
3. **Wire safety watchdogs and host sanitizer harnesses alongside the module splits.**
   Splitting `motor.c`, `can_codec.c`, `imu.c`, `task_imu.c`, and `decode.cpp`
   earlier without runtime bounds checks left dead-stripped AHRS code and missing
   DLC/watchdog guards; adding the 200 ms `motor_cmd_watchdog_feed()`, dynamic
   `can_fault_code()`, `CanFrame` zero-init, steady-clock `dt` integration, and
   host Clang ASAN/UBSAN checks on `decode.cpp` closed those gaps.
4. **Add a pinned container check for `robot_ai`'s failure boundary.** Keeping
   `librknnrt` un-stubbed is right (`docs/BUILD-NOTES.md:41-42`), and pairing it
   with `sh tests/host/run.sh` ensures the pure-C++ decode/NMS/projection path
   and STM32 safety guards stay sanitizer-clean even without target hardware.
5. **Use `CCMRAM` deliberately or remove the unused region.** Declaring `64K`
   of CCM at `0 B` usage reads like an unfinished thought (`ucHeap` could live
   there if SRAM grew tight, whereas DMA buffers cannot).
6. **Re-derive prose numbers from the current ELF and map after every build edit.**
   Every figure in Q3–Q5 and `docs/firmware-size.md` was re-measured after the
   safety and AHRS pass so prose and linker output cannot drift apart.

What would stay unchanged: the milestone size accounting and `arm-none-eabi-nm`
symbol check (Q2, Q8), which caught the silent `__weak` tick regression.

**One-line answer.** Generate the `.ld` from CubeMX, run host sanitizer tests
and safety guards from day one, and re-measure every size figure from the live
ELF after each code change.

---

## Open questions / hardware measurements owed

Each item below cannot be settled without STM32CubeMX or physical hardware:

1. **Linker script vs CubeMX.** Does a CubeMX-generated `.ld` for
   `stm32/board/prj.ioc` (`STM32F407VETx`, LQFP100) match the flash/RAM layout
   and `.data` / `_estack` (`0x20020000`) setup? Requires CubeMX generation and
   target boot.
2. **MSP high-water mark.** Does the `1 024 B` `_Min_Stack_Size` reserve
   (`stm32/cmake/stm32f407ve_flash.ld:18`) cover pre-scheduler init
   (`Reset_Handler` -> `HAL_Init` -> clocks -> `app_init`)? `uxTaskGetStackHighWaterMark`
   reports task stacks only.
3. **Task stack headroom.** Do the `768 B` / `1 024 B` task stacks
   (`stm32/app/tasks/tasks.c:33-69`) retain comfortable margin at 1 kHz under
   full CAN + IMU + RTT load? Requires reading `task_house.c:27-32` on hardware.
4. **Runtime-stats timer resolution.** With `portGET_RUN_TIME_COUNTER_VALUE()`
   bound to the 1 ms tick (`stm32/board/FreeRTOSConfig.h:90`), does the 2 Hz CPU
   line resolve short 1 kHz tasks or read 0 %? Needs an on-target RTT capture.
5. **Newlib static footprint (Q4).** Does setting
   `configUSE_STATS_FORMATTING_FUNCTIONS 0` remove all 768 B (`__sf`,
   `__global_locale`, `_impure_data`, `__sglue`, `_impure_ptr`), or do `sscanf` /
   `atof` retain parts of `locale.o` / `impure.o`? Can be tested by a one-line
   build comparison.
6. **CAN RX ring depth under saturation (Q3).** `CAN_RX_RING_DEPTH 64`
   (`2 312 B`, `stm32/app/bus/can_bus.h:49-64`) assumes up to 600 frames/s bursts
   against a 1 kHz drain; sustained bus-error bursts require bench CAN traffic to
   validate.
7. **200 ms watchdog & 250 Hz Madgwick tuning.** Confirm on the STM32 + MPU9250
   chassis that `kMotorCmdTimeoutMs` (`200 ms`), `FAULT_BIT_CMD_TIMEOUT` /
   `FAULT_BIT_IMU_INIT` reporting over `0x206`, and `MADGWICK_BETA = 0.1f` with
   20 Hz magnetometer alignment behave cleanly on the real drivetrain.
