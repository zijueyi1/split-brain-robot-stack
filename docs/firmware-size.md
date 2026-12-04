# Firmware and ROS 2 build size accounting

Every firmware row below is a clean-tree `arm-none-eabi-size` run on the release
preset (`-Os`, GNU Arm 14.2.1 with newlib). `flash (sections)` is `text + data`;
`RAM (sections)` is `data + bss`. The linker `--print-memory-usage` output reports
exact region spans in `FLASH` and `RAM`.

Device: STM32F407VET6, 512 KiB (`524 288 B`) flash, 128 KiB (`131 072 B`) SRAM,
64 KiB (`65 536 B`) CCM.

## Firmware image milestones

| change | description | `text` | `data` | `bss` | `text+data` | RAM (`data+bss`) | delta (`text+data`) |
|---|---|---:|---:|---:|---:|---:|---:|
| base | initial HAL + RTOS CMake build baseline | 54 244 | 484 | 36 228 | 54 728 | 36 712 | baseline |
| boot | extract `app_boot.c` from `main()` | 54 260 | 484 | 36 228 | 54 744 | 36 712 | +16 |
| calib | extract `wheel_calib.h` calibration table | 54 292 | 484 | 36 228 | 54 776 | 36 712 | +32 |
| logfmt | switch console formatting to key-value lines | 53 988 | 484 | 36 228 | 54 472 | 36 712 | −304 |
| bsp | rename `board/bsp_*` support files | 53 996 | 484 | 36 228 | 54 480 | 36 712 | +8 |
| can | split CAN layer (`can_io` / `can_codec`) | 54 012 | 484 | 36 228 | 54 496 | 36 712 | +16 |
| console | split console (`cli` / `cli_cmds` / `tlm`) | 54 188 | 484 | 36 228 | 54 672 | 36 712 | +176 |
| probe | move CAN loopback probe to `can_selftest.c` | 54 220 | 484 | 36 228 | 54 704 | 36 712 | +32 |
| safety | wire Madgwick AHRS, 200 ms watchdog, fault bits, CAN/IMU guards | **58 720** | **484** | **36 252** | **59 204** | **36 736** | **+4 500** |

Measured final image (`release`, `-Os`):

- `arm-none-eabi-size`: `text = 58 720`, `data = 484`, `bss = 36 252` (`dec = 95 456 B`, `0x174e0`).
- Linker `--print-memory-usage`:
  - `FLASH`: **59 216 B** / 512 KB (**11.29%**) — `text + data` (`59 204 B`) plus 12 B of
    section alignment padding (8 B after `.isr_vector` `0x08000188 -> 0x08000190`, 4 B
    before `.rodata` `0x0800cf14 -> 0x0800cf18`);
  - `RAM`: **36 728 B** / 128 KB (**28.02%**) — `.data` (`476 B`) + `.bss` (`34 716 B`) +
    `._user_heap_stack` (`1 536 B` = `0x600`). `.init_array` (`4 B`) and `.fini_array` (`4 B`)
    live only in flash, although `arm-none-eabi-size` groups them into `data` (`484 B`);
  - `CCMRAM`: **0 B** / 64 KB (**0.00%**).
- Debug preset (`-Og -g3`): `text = 64 212`, `data = 484`, `bss = 36 260`, linker
  `FLASH = 64 708 B` (**12.34%**), `RAM = 36 736 B` (**28.03%**).

`bss` (`36 252 B` in `size`) is dominated by the FreeRTOS `heap_4` pool
(`ucHeap`, `configTOTAL_HEAP_SIZE = 24 576 B`, 67.8 % of `bss`), from which all five
task stacks (`768 + 1024 + 768 + 1024 + 768 = 4 352 B`) are allocated so they are counted
once. Everything else in static RAM — `rx_ring` (`64 × 36 B + 8 B = 2 312 B`),
`pxReadyTasksLists` (`1 120 B`), SEGGER RTT `_acUpBuffer` (`1 024 B`), `Timer_Stack`
(`1 024 B`), `g_motors` (`528 B`), `scope_motor_buf` / `scope_imu_buf` (`2 × 512 B`),
`rt_buf` (`512 B`), and newlib's `__sf` (`312 B`) — is a smaller share alongside it.

## Where the size moved, and why

- **boot (+16 B)** — extracting `app_boot.c` prevents `app_init()` from folding
  into `main()`.
- **calib (+32 B)** — moving drivetrain constants into `wheel_calib.h` turns folded
  literals into named static constants (`kWheelFf`, `kLoopGainK*`).
- **logfmt (−304 B)** — shortening serial console output to key-value lines removes
  conversion strings.
- **console (+176 B)** — splitting the console puts the command table in `cli_cmds.c`,
  preventing the router from inlining every handler.
- **probe (+32 B)** — making `can_self_test()` an external call out of `can_io.c`.
- **safety (+4 500 B flash, +24 B bss)** — wiring `madgwick_update()` and
  `madgwick_get_attitude()` into `task_imu.c` stops `--gc-sections` from discarding
  `madgwick.c.obj` and pulls in `libm` float `sqrtf`/`asinf`/`atan2f` routines;
  together with the 200 ms `motor_cmd_watchdog_feed()` timeout logic (`motor.c`),
  `can_fault_code()` (`FAULT_BIT_*`, `can_codec.c`), CAN DLC/NaN guards, and IMU
  register readback verification (`imu.c`).

Pure unit splits (`bsp_it.*`/`bsp_msp.c`, `clock.c`, `fault.c`, `timebase.c`, `task_*.c`)
remained size-neutral because `--ffunction-sections` and `--gc-sections` link by
function and data symbol rather than source file (`docs/BUILD-NOTES.md` explains how the
ledger caught the dropped `HAL_TIM_PeriodElapsedCallback` during the `timebase.c` split).

## ROS 2 package build artefacts

Measured in `ros:humble-ros-base` (arm64) with the repository copied under `$HOME`
(Colima shares `$HOME` and leaves `<external-volume>/...` empty inside the container):

```sh
colcon build --base-paths app/src --packages-select robot_can_gateway robot_bringup robot_sim
```

| package | `--packages-select` 3-pkg build | `--continue-on-error` 4-pkg build | `install/` size | note |
|---|---|---|---|---|
| `robot_can_gateway` | **builds** (5.16 s) | **builds** (4.96 s) | 5.7 MB | needs SocketCAN hardware to run, not to build |
| `robot_bringup` | **builds** (0.38 s) | **builds** (0.38 s) | 172 KB | data-only: launch, params, URDF, map |
| `robot_sim` | **builds** (0.44 s) | **builds** (0.49 s) | 128 KB | data-only: world, description |
| `robot_ai` | skipped | **fails at configure** (0.56 s) | 20 KB (`share/` only) | `find_package(vision_msgs)`, then `find_library(rknnrt)` |

Total wall time in the base container: **5.62 s** for the three buildable packages
(0 errors), **5.42 s** with `--continue-on-error` across all four. `install/` sizes are
dominated by exported C++ headers and share assets.
