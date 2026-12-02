# split-brain robot stack — MCU real-time loop + Linux CAN bridge

[![CI](https://github.com/zijueyi1/split-brain-robot-stack/actions/workflows/ci.yml/badge.svg)](https://github.com/zijueyi1/split-brain-robot-stack/actions/workflows/ci.yml)

**Licence status: this repository has no top-level LICENSE and is therefore not for sale.**
Its source is an unlicensed tree (whose README mentions MIT without shipping a
`LICENSE` file), so default copyright applies to that source — and it applies here
too, because I can only license what I own. This repository is therefore a
capability sample, not a redistributable distribution: no release engineering, no
packaging, no variant builds. Read the next section before using anything here
commercially.

## 1. What this repository is, and what it is not

Four ROS 2 packages, one STM32F407VET6 bare-metal FreeRTOS firmware image, and the
CMake/colcon build configuration that keeps the control, bus, and vision logic
readable end to end. Third-party lidar and depth-camera drivers and vendor BSP
dumps from the broader robot workspace are **not** imported here (see `NOTICE` and
`docs/scope-and-limits.md`).

Deliberately out of scope:

- `robot_rplidar` (Slamtec / RoboPeak, `Copyright (c) 2009-2014 RoboPeak Team` /
  `Copyright (c) 2014-2018 Shanghai Slamtec Co., Ltd.`) — third-party, untouched, not imported;
- `ros2_astra_camera` (Orbbec, `package.xml` declares `TODO: License declaration`) —
  third-party, untouched, not imported;
- vendor BSP dumps (`sdk/rk3588_sdk`, `tools/npu`, `targets/rk3588`) — not imported;
- any live SLAM / Nav2 runtime claim — navigation configs and URDFs are carried as data only.

Vendor libraries compiled into the MCU image (STM32F4 HAL, CMSIS Core/Device,
FreeRTOS kernel + CMSIS-RTOS2 wrapper, SEGGER RTT) stay unmodified under
`stm32/vendor/` with per-component licence boundaries recorded in `NOTICE`.
Likewise, `app/src/robot_ai/include/robot_ai/rknn_api.h` (792 lines) is kept
byte-for-byte as the Rockchip proprietary ABI header.

## 2. Architecture and safety hardening

The MCU (`stm32/`) and Linux host (`app/src/`) run separate toolchains and share
only the 9-ID classic CAN contract (`0x101–0x103` commands, `0x201–0x206`
telemetry):

- **STM32 control and IMU loop (`stm32/app/`)**:
  - **200 ms drive-command watchdog** (`kMotorCmdTimeoutMs`, `stm32/app/control/motor.c`):
    if armed motion receives no fresh `0x101` setpoint within 200 ms, `motor_tick()`
    ramps/stops all four wheels and raises `FAULT_BIT_CMD_TIMEOUT` (`0x01`).
  - **Dynamic health aggregation** (`can_fault_code()`, `stm32/app/bus/can_codec.c`):
    `0x206` status and fault byte dynamically combine `FAULT_BIT_CMD_TIMEOUT` and
    `FAULT_BIT_IMU_INIT` (`0x02`, set on MPU9250/AK8963 I2C or readback verification
    failure in `imu_init()`) so boot-time IMU faults cannot be cleared by `can_codec_reset()`.
  - **250 Hz Madgwick AHRS attitude loop** (`stm32/app/tasks/task_imu.c`,
    `stm32/app/sense/madgwick.c`): computes clamped `dt` from `HAL_GetTick()`,
    fuses 6-axis gyro/accel at 250 Hz and AK8963 magnetometer at 20 Hz, guards
    degenerate norms/`asinf` bounds, and publishes mutex-protected `g_attitude`
    snapshots for `tlm.c`.
  - **CAN RX/TX boundary checks** (`can_io.c`, `can_codec.c`, `pid.c`, `motor.c`):
    zero-initializes `CanFrame` before `HAL_CAN_GetRxMessage`, enforces DLC checks
    on `0x101` (`== 8`), `0x102` (`>= 1`), and `0x103` (`>= 6`), and validates
    finite non-negative PID/FF tuning values (`[0, 1e4]`).
- **ROS 2 gateway and vision nodes (`app/src/`)**:
  - **`robot_can_gateway`**: lock-free SPSC `CanFrameRing` carries `StampedCanFrame`
    steady-clock timestamps so `0x201` odometry integrates real clamped `dt`
    (`1e-6`–`0.05` s) instead of assuming fixed `1/125` s; CAN read loop retries
    transient `ENOBUFS`/`EINTR`/`EAGAIN`/`EWOULDBLOCK` errors with throttled
    counters and latches `enter_safe_halt()` (`0x102` halt + suppress `0x101`) on
    fatal socket errors.
  - **`robot_ai`**: `decode.cpp` validates tensor pointers, positive grid sizes,
    and `dfl_len <= 16` (`4 * dfl_len <= 64`) before filling the `std::array` DFL
    buffer and guards `exp_sum > 0`; `keepout_publisher.cpp` delegates pixel
    mapping, depth-window sampling, and pinhole back-projection to the pure header
    `app/src/robot_ai/include/robot_ai/keepout_projection.hpp`, using live
    `CameraInfo` intrinsics/resolution and checking depth payload length and
    finite box centers.

## 3. Build and verification

### MCU firmware (`arm-none-eabi-gcc` 14.2.1 with newlib)

The Homebrew `arm-none-eabi-gcc` 16.2.0 build lacks newlib and fails on `<stdint.h>`;
use the Arm GNU Toolchain 14.2.1 distribution:

```sh
export PATH="$HOME/opt/arm-gnu-toolchain-14.2.rel1-darwin-arm64-arm-none-eabi/bin:$PATH"
cmake --preset release && cmake --build --preset release
arm-none-eabi-size build/release/stm32/robot_mcu.elf
```

Measured clean `release` build (`-Os`):

| target / preset | `text` | `data` | `bss` | `FLASH` (linker) | `RAM` (linker) |
|---|---:|---:|---:|---:|---:|
| `robot_mcu.elf` (`release`, `-Os`) | 58 720 B | 484 B | 36 252 B | 59 216 B (11.29%) | 36 728 B (28.02%) |
| `robot_mcu.elf` (`debug`, `-Og -g3`) | 64 212 B | 484 B | 36 260 B | 64 708 B (12.34%) | 36 736 B (28.03%) |

### Host behavioral tests (Clang C11 / C++17 + ASAN/UBSAN)

```sh
sh tests/host/run.sh
```

Compiles the real production units (`can_io.c`, `can_codec.c`, `motor.c`,
`encoder.c`, `pid.c`, `madgwick.c`, `decode.cpp`, `nms.cpp`,
`yolo_postprocess.cpp`, and `keepout_projection.hpp`) against minimal HAL/RTOS
stubs in `tests/host/stubs/` with `-Wall -Wextra -Werror` and cleans all
temporary binaries via `trap`:

- `test_stm32_bus` (ASAN+UBSAN, 154 checks): `HAL_CAN_RxFifo0MsgPendingCallback`
  `memset` zeroing, RX ring bounds, `0x101`/`0x102`/`0x103` DLC guards and
  dispatch, `CANID_LOOP_TUNE` non-finite/range clamping, and dynamic
  `can_fault_code()` aggregation;
- `test_stm32_control` (ASAN+UBSAN, 111 checks): 200 ms `motor_tick()` command
  watchdog (including `uint32_t` tick wrap), direction-reversal latch, `encoder`
  16-bit counter wrap and sliding-window anti-bias eviction, `pid_configure()`
  `Ki <= 0`/`NaN`/`Inf` guards, and `madgwick_update()` zero-norm/`NaN` guards;
- `test_robot_ai` (`-O2` and ASAN+UBSAN, 45 checks each): `decode.cpp` DFL
  bounds (`nullptr`, `dfl_len == 0/17/32`, `exp_sum == 0`), 3-branch
  `yolo_postprocess()` + per-class NMS, and `keepout_projection.hpp`
  `1280x720` color to `640x480` depth mapping and out-of-range bounds.

### ROS 2 packages (Colima `ros:humble-ros-base`, arm64)

On macOS there is no native Humble build, and Colima shares `$HOME` rather than
`/Volumes`, so copy the workspace under `$HOME` before running `colcon`:

```sh
docker run --rm -v "$HOME/.cache/rk3588-ws:/ws" -w /ws ros:humble-ros-base \
  bash -lc "source /opt/ros/humble/setup.bash && \
  colcon build --base-paths app/src --packages-select robot_can_gateway robot_bringup robot_sim"
```

Measured clean container build:

- `robot_can_gateway`, `robot_bringup`, `robot_sim`: **3/3 built in 5.62 s**, 0 errors
  (`install/` sizes: `5.7 MB`, `172 KB`, `128 KB`).
- `robot_ai`: **not built in the base container** — `CMakeLists.txt` requires
  `vision_msgs` and `cv_bridge` (installable via `apt`), followed by Rockchip's
  proprietary `librknnrt` (`find_library(RKNN_LIB rknnrt /usr/lib REQUIRED)`), which
  is absent outside RK3588 hardware; no stub `librknnrt.so` is added.

## 4. Layout

```text
app/src/robot_can_gateway/   socketCAN <-> ROS 2 bridge (bus / proto / model / node)
app/src/robot_ai/            RKNN inference node + keep-out publisher (engine / postproc / nodes)
app/src/robot_bringup/       launch files, parameters, URDF, static map (data only)
app/src/robot_sim/           Gazebo world + robot description (data only)
stm32/board/                 CubeMX-owned bring-up: clock, timebase, fault, MSP, IRQ, BSP init
stm32/app/                   control, bus, sense, console, and FreeRTOS task units
stm32/vendor/                ST HAL, CMSIS, FreeRTOS, SEGGER RTT (unmodified third-party code)
stm32/cmake/                 arm-none-eabi toolchain file + STM32F407VE linker script
tests/host/                  permanent host C/C++ behavioral suites and HAL/RTOS stubs
docs/                        build notes, firmware size ledger, scope/limits, design Q&A
```

## 5. Documentation

- `docs/BUILD-NOTES.md` — container build setup, provenance of `startup_stm32f407xx.s`
  and `stm32f407ve_flash.ld`, measured ELF output, and known implementation gaps;
- `docs/firmware-size.md` — `arm-none-eabi-size` milestone breakdown, RAM/flash section
  accounting, and ROS 2 package build footprint;
- `docs/scope-and-limits.md` — licence boundaries, absent third-party drivers, verified
  checks vs hardware-dependent items, and calibration provenance;
- `docs/design-qa.md` — architectural and memory-map trade-off log;
- `NOTICE` — component-by-component third-party provenance and licence boundary list.
