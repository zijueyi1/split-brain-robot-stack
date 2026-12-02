# Scope, licence status and what is deliberately absent

## 1. Licence status

This repository has **no top-level LICENSE** and is **not for sale**.

Its source tree also has no `LICENSE` file (its README mentions MIT without shipping
a `LICENSE` file), so default copyright applies: all rights reserved. Two consequences
are accepted here:

1. this repository is not a redistribution of that source tree — it is structured
   around logic read from it;
2. it exists as a capability sample, not as a product, so no release engineering, no
   packaging, no variant builds.

## 2. Third-party code that is present

| path | origin | licence |
|---|---|---|
| `stm32/vendor/st/` | ST HAL driver for STM32F4 | BSD-3-Clause (ST) |
| `stm32/vendor/cmsis/` | Arm CMSIS Core + CMSIS Device | Apache-2.0 |
| `stm32/vendor/rtos/` | FreeRTOS kernel + CMSIS-RTOS2 wrapper | MIT / Apache-2.0 |
| `stm32/vendor/segger/` | SEGGER RTT | SEGGER permissive licence |

Vendor sources are unmodified. Only the compiler port (GCC/ARM_CM4F) was added,
because the vendor drop originally included the RVDS port only — see `NOTICE`.

## 3. Third-party code that is *not* present

| external path | origin | why absent |
|---|---|---|
| `app/src/robot_rplidar` (16 634 lines, `LICENSE` first lines `Copyright (c) 2009-2014 RoboPeak Team` / `(c) 2014-2018 Shanghai Slamtec Co., Ltd.`) | Slamtec / RoboPeak | third-party driver, untouched, read as an API contract only |
| `app/src/ros2_astra_camera` (37 308 lines, `astra_camera/package.xml` licence line is `TODO: License declaration`) | Orbbec | third-party driver, untouched, licence undeclared in its manifest |
| `sdk/rk3588_sdk`, `tools/npu`, `targets/rk3588` | vendor BSP | prebuilt vendor material, not mine, not needed to read the stack |

Those 54 000+ lines represent over 94 % of the full robot workspace file count and
none of them is mine. Claiming any of it as rewritten would be false, so nothing from
those trees is imported — not one line of either driver, neither rewritten nor
reformatted. Neither lidar nor depth-camera support is claimed anywhere in this
repository; where one is needed it is an external dependency built from its own
source tree (`NOTICE` §1).

The one file that came across verbatim from a third party is
`app/src/robot_ai/include/robot_ai/rknn_api.h` (792 lines, Rockchip proprietary
header, copied unchanged). It is left unsplit and unreformatted for that reason.

## 4. What is verified and what is not

Verified on this machine:

- STM32 firmware compiles and links cleanly with `arm-none-eabi-gcc` 14.2.1 (`release`
  `-Os`: `text` 58 720 B, `data` 484 B, `bss` 36 252 B, linker `FLASH` 59 216 B /
  11.29%, `RAM` 36 728 B / 28.02%; `debug` `-Og -g3`: `text` 64 212 B, `data` 484 B,
  `bss` 36 260 B — see `docs/firmware-size.md`);
- `robot_can_gateway`, `robot_bringup`, and `robot_sim` build cleanly (0 errors) with
  `colcon` in `ros:humble-ros-base` (`5.62 s` via `--packages-select`);
- `sh tests/host/run.sh` compiles the real production C and C++ units with Clang
  (`-Wall -Wextra -Werror`, including `-fsanitize=address,undefined`) against minimal
  stubs in `tests/host/stubs/`, executing 355 runtime checks across 4 stages
  (`test_stm32_bus`: 154 checks on `can_io.c` and `can_codec.c`; `test_stm32_control`:
  111 checks on `motor.c`, `encoder.c`, `pid.c`, and `madgwick.c`; `test_robot_ai`:
  45 checks at `-O2` and 45 checks under ASAN/UBSAN on `decode.cpp`, `nms.cpp`,
  `yolo_postprocess.cpp`, and `keepout_projection.hpp`);
- runtime safety and bounds hardening is compiled in: 200 ms drive-command watchdog
  (`kMotorCmdTimeoutMs`), dynamic `can_fault_code()` (`FAULT_BIT_CMD_TIMEOUT` and
  `FAULT_BIT_IMU_INIT`), 250 Hz Madgwick AHRS update in `task_imu`, CAN DLC and
  non-finite tuning guards, steady-clock odom `dt` integration, transient `ENOBUFS`
  recovery, and safe-halt latching on fatal CAN read errors.

Not verified, and stated as such wherever it matters:

- `robot_ai` does not configure in the container, in two stages: `find_package(vision_msgs)`
  first (absent in `ros:humble-ros-base`; installable via apt, alongside `cv_bridge`),
  then `find_library(RKNN_LIB rknnrt /usr/lib REQUIRED)` — `librknnrt`, the Rockchip
  NPU runtime, is in no Ubuntu or ROS archive, and the RKNN model blob is not carried
  in this repository. `keepout_projection.hpp` (used directly by `keepout_publisher.cpp`)
  is verified by host tests, while the ROS 2 `obstacle_publisher` and
  `object_detector_node` executables cannot link without `vision_msgs` and `librknnrt`;
- nothing runs on a real robot, and no ROS graph is launched: there is no RK3588 board,
  no CAN transceiver, no STM32F407 board, and no sensor hardware here;
- the SLAM / Nav2 stack is configuration only. No mapping or localisation result is
  claimed.

## 5. Lineage of the numbers

Every constant in `stm32/app/` came from reading the source tree; none was measured
on hardware here. Where a value is a device fact (accelerometer LSB per g, gear ratio)
it is kept because the part is what it is. Where a value was a bench measurement of
somebody else's chassis (feed-forward gain), it is treated as a per-vehicle calibration
input rather than a fixed firmware constant (`stm32/app/calib/wheel_calib.h`).
