# Gantry Handling Robot — STM32H7 Control Firmware

**English** | [简体中文](#简体中文)

Source-only snapshot of the control firmware for a four-axis gantry handling
robot with a two-wheel hub-motor base. The gantry axes are **X (traverse), Y,
Z (lift), and R (end-effector rotation)**. A PWM servo operates the gripper,
and a USART link is reserved for vision/host data. The controller runs on an
**STM32H723VGT6** with FreeRTOS and drives DM-series motors over classic CAN.

> **Status — read before using**
>
> This source snapshot has been hardened: the statically confirmed
> control-path defects listed below were fixed, and the cleaned copy compiled
> with Keil µVision/ARMCC with **0 errors and 0 warnings**. **No hardware or
> runtime test was performed.** Vision integration, shared-data concurrency,
> blocking waits, and all machine-specific calibration remain open, so
> **do not energize the machine without a bench review and hardware
> validation.** See [Hardening record](#hardening-record),
> [Known limitations](#known-limitations-static-review), and
> [docs/engineering-notes.md](docs/engineering-notes.md).

## Overview

The application sequences a gantry mechanism through repeated pick/place
cycles using four motorized axes and a servo gripper, while a separate
two-wheel chassis moves between handling zones. The software is organized as
FreeRTOS tasks running open-loop, time-driven state machines:

- `Gimbal_task()` controls the X, Y, Z, and R axes plus the gripper.
- `Chassis_task()` controls the two hub wheels and waits for the handling
  operations to finish.
- CAN feedback is received by FDCAN interrupts and stored in a shared motor
  object.
- The current flow uses fixed delays, fixed target coordinates, and
  position/velocity commands rather than a closed-loop trajectory
  controller.

The repository includes the CubeMX hardware configuration, the Keil MDK-ARM
project, and the vendor sources needed for the build that was verified.

### Why are the files called “gimbal” and “chassis”?

The names are inherited from an earlier mobile-robot codebase. In this
project:

- **`gimbal_task` / `gimbal_motor`** means the gantry handling mechanism —
  the X, Y, Z, and R axes and their sequencing — **not** a camera-stabilizing
  gimbal.
- **`chassis_task` / `chassis_motor` / `WHEEL_*`** means the two-wheel base.

This is **not a RoboMaster robot project**. Some legacy comments and names
remain unchanged; they should not be read as describing a RoboMaster chassis
or a stabilized turret.

## At a glance

| Item | What this snapshot contains |
| --- | --- |
| MCU | **STM32H723VGT6** (Cortex-M7, LQFP100); Keil device `STM32H723VGTx` |
| Project / target | `CtrlBoard-H7_IMU` |
| Actuators | 4 gantry axes (X, Y, Z, R); 2 hub wheels; 1 PWM servo gripper output |
| Motor control | DM4310 (R axis) and DM3519 (X/Y/Z and wheels) over classic CAN; application uses position/velocity mode (`POS_MODE = 0x100`) |
| RTOS | FreeRTOS via the CMSIS-RTOS v1 wrapper; 5 tasks; 1 kHz tick |
| CAN | FDCAN1 and FDCAN2 active; FDCAN3 initialized by CubeMX code but unused by the application |
| CAN timing | Classic CAN frames, nominal **1 Mbit/s** on the active buses (recorded in the `.ioc` and consistent with the generated bit timing) |
| IMU | BMI088 on SPI2; initialized before the scheduler; estimator code is present but not used by the visible control tasks |
| Host / vision link | USART10, 9600 8N1 with DMA; protocol skeleton present, mostly disabled in the current task flow |
| Recorded toolchain | STM32Cube FW_H7 V1.11.1 (`.ioc`), Keil MDK-ARM target, ARMCC V5.06 update 6 (build 750), STM32H7xx DFP 3.0.0, CMSIS 5.5.1 |
| Build check | Hardened snapshot compiled with Keil: **0 errors, 0 warnings** (Code=50732); binary outputs and logs were not committed |
| Source encoding | 21 application text files use GBK/GB2312 (plus 3 vendor text files with non-UTF-8 bytes); bytes are preserved. GitHub may mis-render Chinese comments in those files |

## Hardware and interfaces

Exact pins, alternate functions, and peripheral setup are listed in
[docs/architecture.md](docs/architecture.md#2-peripheral-and-pin-map). The
main blocks are:

| Block | Implementation in this snapshot |
| --- | --- |
| Gantry axes | Four DM-series motor controllers on FDCAN1/FDCAN2; see the CAN table below |
| Wheel base | Two DM3519 hub wheels on FDCAN2, left/right with opposite command signs for straight translation |
| Gripper | TIM1 channel 3 PWM on PE13; `servo_open()` / `servo_close()` in [bsp_PWM.c](User/Bsp/bsp_PWM.c#L38-L54) |
| IMU | BMI088 over SPI2 (software chip-selects PC0/PC3; interrupt inputs PE10/PE12); [main.c](Core/Src/main.c#L122-L127) blocks until initialization succeeds |
| Vision / host | USART10 on PE2/PE3, 9600 baud 8N1, DMA receive/transmit; [vision_usart.c](User/APP/vision_usart.c) |
| Debug | Serial Wire Debug pins are configured by CubeMX (PA13/PA14) |

The physical board model, connectors, transceivers, and harness are not
included as schematics in this repository.

## Firmware architecture

### Boot flow

[Core/Src/main.c](Core/Src/main.c#L90-L139) starts the HAL, waits 2 s,
configures the 24 MHz HSE/PLL clocks, and initializes GPIO, DMA, SPI2,
FDCAN1, FDCAN2, TIM3, FDCAN3, USART10, and TIM1. It then initializes the
DWT time base, starts TIM1 channel 3 PWM through `vision_usart_Init()`,
blocks until the BMI088 responds, turns on the power outputs, and starts
FDCAN1/FDCAN2 with the filters from [can_bsp.c](User/Bsp/can_bsp.c#L16-L88).
FDCAN3 is initialized but never configured with filters or started. Finally
FreeRTOS tasks are created and the scheduler starts.

### FreeRTOS tasks

All tasks are created in [Core/Src/freertos.c](Core/Src/freertos.c#L99-L122):

| Task | Entry | Priority | Stack (words) | Role in this snapshot |
| --- | --- | --- | --- | --- |
| `defaultTask` | `StartDefaultTask` | Normal | 128 | Idle loop (`osDelay(1)`) |
| `GIMBAL_TASK` | `Gimbal_Task` → `Gimbal_task()` | AboveNormal | 512 | Four gantry axes + gripper; legacy “gimbal” name |
| `CHASSIS_TASK` | `Chassis_Task` → `Chassis_task()` | AboveNormal | 512 | Two hub wheels and base movement sequence |
| `OBSERVE_TASK` | `OBSERVE_Task` | High | 512 | Empty loop in this snapshot |
| `LED_TASK` | `LED_Task` | AboveNormal | 128 | Empty loop in this snapshot |

The commented-out `USART_Task` is not created. `Chassis_task()` sets
`motctrl.motorReady = 1`; `Gimbal_task()` waits for that flag before zeroing
and moving its axes. There are no queues or mutexes between the tasks in this
snapshot; coordination uses shared globals.

### Motion control and state machines

The motor driver ([dm_drv.c](User/Devices/DM_Motor/dm_drv.c)) defines MIT,
position/velocity, and speed modes. All visible gantry and wheel calls use
position/velocity mode: `pos_speed_ctrl()` sends the position and velocity as
two little-endian IEEE-754 floats in an 8-byte standard CAN frame, repeated
10 times with 1 ms spacing ([dm_drv.c](User/Devices/DM_Motor/dm_drv.c#L222-L243)).
Enable, save-zero, and disable commands are 8-byte special frames sent to
`base ID + mode offset` ([dm_drv.c](User/Devices/DM_Motor/dm_drv.c#L111-L171)).
Linear distances are converted with `length / radius × GR_3519`; the R axis
uses the separate `-rad × 3` scaling in `needrad2true()`
([dm_drv.c](User/Devices/DM_Motor/dm_drv.c#L297-L318)).

**Gantry sequence.** `Gimbal_task()` runs the `ArmController` stages defined in
[global.h](User/APP/global.h#L49-L94). It starts with six `PICKUP_*` /
`GRAB_DOWN_*` pairs, moving Z/Y/X/R to values in the 12-row
`cargoPositions[][]` table and opening/closing the servo ([gimbal_task.c](User/APP/gimbal_task.c#L48-L63)).
It then follows `ARM_STAGE_ARRIVE_FIRST` → `SCANING_FIRST` → `ACHIEVE_FIRST`,
the left/right second-zone stages, `FINAL_PLACE`, and `COMPLETE`. The source
itself marks the coordinate table as example values and the axis radii as
“to be tuned”; they are machine-specific.

**Chassis sequence.** `Chassis_task()` runs the `MotionController` stages in
[global.h](User/APP/global.h#L12-L27): `INIT` → `MOVE_TO_PICKUP` →
`WAIT_PICKUP` → `RETURN_FIRST` → `WAIT_PLACE_FIRST` → `MOVE_SECOND` →
`WAIT_PLACE_SECOND` → `RETURN_HOME` → `COMPLETE`. It drives the two wheels
with target positions `{-1.85, 2.81, -2.60, -0.00}` metres and fixed wait
thresholds of 110 s, 113 s, and 35 s
([chassis_task.c](User/APP/chassis_task.c#L27-L34),
[global.h](User/APP/global.h#L24-L27)). A trapezoidal helper,
`controlled_move()`, exists but all its call sites are commented out.

**Vision and IMU.** USART10 protocol scaffolding supports a 4-byte
`0xAA … 0xBB` frame, but the main parser and the `vision_handle()` calls are
commented out in this snapshot; mapping arrays stay at their compile-time
defaults. BMI088 is initialized at boot, and Mahony/Kalman/EKF/PID/VMC code
is present, but the visible gantry/chassis task flow does not consume IMU or
PID outputs for closed-loop control. There is no INS task.

## CAN bus allocation

Base IDs and feedback IDs are defined in
[gimbal_task.h](User/APP/gimbal_task.h#L9-L16) and
[chassis_task.h](User/APP/chassis_task.h#L16-L19). The bus actually used is
determined by the `hfdcan1` / `hfdcan2` handle in each init/control call
([gimbal_task.c](User/APP/gimbal_task.c#L68-L100),
  [chassis_task.c](User/APP/chassis_task.c#L71-L88)).

| Logical actuator | Motor type per source | Bus | Base (TX) ID / feedback ID | Arbitration ID in `POS_MODE` |
| --- | --- | --- | --- | --- |
| R — end-effector rotation | DM4310 | **CAN1** | `0x04` / `0x08` | `0x104` |
| X — traverse axis | DM3519 | **CAN2** | `0x05` / `0x09` | `0x105` |
| Y — linear axis | DM3519 | **CAN1** | `0x06` / `0x0A` | `0x106` |
| Z — lift axis | DM3519 | **CAN1** | `0x07` / `0x0B` | `0x107` |
| Left wheel | DM3519 | **CAN2** | `0x00` / `0x02` | `0x100` |
| Right wheel | DM3519 | **CAN2** | `0x01` / `0x03` | `0x101` |

Key points:

- The wire ID in this flow is the base ID plus `POS_MODE` (`0x100`).
  Enable/save-zero/disable frames use the same `base + mode` address. The
  driver also supports MIT (`+0x000`) and speed (`+0x200`) frames, but they
  are not used by the visible task flow.
- **X is on CAN2 because of wiring.** The inline comment in
  [gimbal_task.c](User/APP/gimbal_task.c#L82-L86) says
  “因布线问题将横移轴控制电机置于can2总线” — the traverse-axis motor was put
  on CAN2 due to a wiring constraint. The file-header comment that places
  it on CAN1 is stale; the executable code and init sequence put it on
  CAN2.
- CAN1 feedback is filtered to RX FIFO0 and handled by
  `HAL_FDCAN_RxFifo0Callback()` (R, Y, Z). CAN2 feedback is filtered to RX
  FIFO1 and handled by `HAL_FDCAN_RxFifo1Callback()` (wheels and X). See
  [can_bsp.c](User/Bsp/can_bsp.c#L143-L177). Feedback is parsed into each
  motor's `para` field through `motor_fbpara_t *`, and the CAN2 callback uses
  only `g_Can2RxData` / `RxHeader2`; the CAN1 R/Y/Z path is unchanged. See
  the [Hardening record](#hardening-record).
- FDCAN3 is initialized but not started or used by the application.
- The `.ioc` records a calculated nominal bit rate of **1,000,000 bit/s** for
  FDCAN1/2/3 ([CtrlBoard-H7_IMU.ioc](CtrlBoard-H7_IMU.ioc#L82-L118)). The
  generated configuration uses classic CAN frames and disabled bit-rate
  switching. A 24 MHz HSE with the configured PLL2 (M=24, N=200, P=2)
  gives 100 MHz to FDCAN; that matches 1 Mbit/s for CAN1
  (100 MHz / (4 × 25)) and CAN2 (100 MHz / (5 × 20)).

The source establishes only the logical bus assignment and controller
settings. It does not document or prove the physical topology, transceiver
type, stub lengths, or termination.

## Engineering issue and handling

According to the **author's field record**, the robot showed erratic
operation; the author reports troubleshooting the CAN signals, redoing the
physical CAN topology/layout, and adding suitable termination resistors,
which resolved the erratic behavior.

Important scope note: this repository contains **no harness drawing,
oscilloscope capture, resistance measurement, bit-error log, or controlled
before/after test**. The code can verify the logical bus allocation and CAN
configuration above, but it cannot prove that the physical wiring or
termination was changed, or quantify the result. The statement is included
as the author's field experience, not as independently verified evidence.

For bench checks (for example, unpowered CANH–CANL resistance with two
120 Ω terminators reading roughly 60 Ω on a simple linear bus, termination
only at the physical ends, matching bit timing, no duplicate IDs), see
[docs/engineering-notes.md](docs/engineering-notes.md#field-record-can-troubleshooting-and-termination).
Those are general checks, not a claim about the exact values used by the
author.

## Code reading map

| Path | Read it for |
| --- | --- |
| [Core/Src/main.c](Core/Src/main.c) | Boot order, clocks, BMI088 startup, FDCAN startup, task scheduler start |
| [Core/Src/freertos.c](Core/Src/freertos.c) | Task creation, priorities, stacks, task loop structure |
| [User/APP/gimbal_task.c](User/APP/gimbal_task.c) / [.h](User/APP/gimbal_task.h) | Gantry X/Y/Z/R + gripper sequence, axis IDs, CAN handle per axis, cargo coordinate table |
| [User/APP/chassis_task.c](User/APP/chassis_task.c) / [.h](User/APP/chassis_task.h) | Wheel base state machine, wheel IDs and geometry |
| [User/APP/global.h](User/APP/global.h) / [global.c](User/APP/global.c) | State enums, wait times, shared structures, speed-check helpers |
| [User/Bsp/can_bsp.c](User/Bsp/can_bsp.c) / [.h](User/Bsp/can_bsp.h) | FDCAN filters/startup, transmit helper, feedback dispatch |
| [User/Devices/DM_Motor/dm_drv.c](User/Devices/DM_Motor/dm_drv.c) / [.h](User/Devices/DM_Motor/dm_drv.h) | DM frame packing/decoding, enable/zero commands, unit scaling |
| [User/Bsp/bsp_PWM.c](User/Bsp/bsp_PWM.c) / [Core/Src/tim.c](Core/Src/tim.c) | Servo PWM output |
| [User/APP/vision_usart.c](User/APP/vision_usart.c) / [.h](User/APP/vision_usart.h) | Vision/host UART protocol skeleton (mostly disabled) |
| [Core/Src/fdcan.c](Core/Src/fdcan.c) / [CtrlBoard-H7_IMU.ioc](CtrlBoard-H7_IMU.ioc) | FDCAN bit timing/pins and CubeMX hardware configuration |
| [User/Algorithm/](User/Algorithm/) · [User/Controller/](User/Controller/) · [User/Lib/](User/Lib/) | Mahony/Kalman/EKF, PID/controller utilities, math helpers; mostly not in the active task flow |
| [User/Devices/BMI088/](User/Devices/BMI088/) | IMU driver and SPI middleware |
| [MDK-ARM/CtrlBoard-H7_IMU.uvprojx](MDK-ARM/CtrlBoard-H7_IMU.uvprojx) | Keil target, source groups, include paths, toolchain settings |

`User/Algorithm/VMC/VMC_calc.c` and `User/APP/servo.c` are not listed in the
Keil target. Some compiled files (for example estimator/controller modules)
are not referenced by the active tasks. See
[docs/repository-notes.md](docs/repository-notes.md) for the full inclusion
and exclusion notes.

## Build and regeneration

### Build with Keil

1. Use Keil MDK-ARM with **ARMCC V5.06 update 6 (build 750)** or the
   equivalent toolchain recorded in the target. The project was saved with
   ARM Compiler 5 (`uAC6=0`), C99 enabled, and STM32H7xx DFP 3.0.0.
2. Open [MDK-ARM/CtrlBoard-H7_IMU.uvprojx](MDK-ARM/CtrlBoard-H7_IMU.uvprojx)
   and build the `CtrlBoard-H7_IMU` target. The snapshot contains the
   required sources, startup assembly, HAL, CMSIS headers/math library, and
   FreeRTOS files.
3. Build outputs such as `MDK-ARM/CtrlBoard-H7_IMU/`, `.uvoptx`, `.uvguix.*`,
   `.axf`, `.hex`, `.map`, and J-Link files are intentionally not committed;
   Keil regenerates them.

**Verified build (hardened snapshot):** the snapshot was built with Keil
µVision `UV4.exe -b` and ARMCC V5.06 update 6 (build 750), producing
**0 errors and 0 warnings**. The reported size was:

```text
Code=50732  RO-data=1376  RW-data=564  ZI-data=35156
```

The pre-hardening build of commit `2b542b2` produced 0 errors and 59
warnings (Code=50580); the hardening pass fixed the control-path defects and
removed the warnings. This is a compilation result only, **not** a hardware
or runtime test. The stale `../User/Algorithm/filter` include path was
removed from the Keil project. Full before/after numbers and remaining risks
are in the [Hardening record](#hardening-record) and
[Known limitations](#known-limitations-static-review).

### Regenerate with STM32CubeMX

The `.ioc` records STM32Cube FW_H7 V1.11.1 and MDK-ARM V5.27. Regenerating
from the `.ioc` can overwrite generated files and may not reproduce the
hand-edited user sections exactly. Review the diff and keep backups before
regenerating; the verified build above used the snapshot as committed, not
a fresh CubeMX generation.

### Encoding

Several application files are GBK/GB2312, and the Keil project and startup
files use CRLF. `.gitattributes` disables text conversion so the snapshot
keeps the original bytes; this is intentional. GitHub may display the Chinese
comments in those files as replacement characters. Edit them with an
encoding-aware editor and do not mix encodings in one file.

## Hardening record

The following changes were made in the hardening pass after the initial
public release. They are compile-verified; none has been validated on
hardware. Every item is limited to defects or cleanup that can be justified
statically from this snapshot.

| Issue and root cause | Fix in this revision | Residual risk / calibration need |
| --- | --- | --- |
| `chassis` and `gimbal` were uninitialized pointers dereferenced by `Chassis_init()` / `Gimbal_init()` (undefined behavior). | Both pointers now statically point to the real `global_move` storage object ([chassis_task.c](User/APP/chassis_task.c#L69), [gimbal_task.c](User/APP/gimbal_task.c#L28)). `Chassis_init()` / `Gimbal_init()` run once at task entry instead of every loop ([freertos.c](Core/Src/freertos.c#L174-L203)). | `global_move` is still written from CAN RX interrupts and read by tasks without a lock or `volatile` qualification; that concurrency design still needs review on hardware. |
| `R_RADIUS = 0.0` was passed to `length2rad(0, R_RADIUS)` even though R is controlled in the angle domain, producing 0/0 → NaN. | Removed `R_RADIUS`; R zero commands use `needrad2true(R_ZERO_ANGLE)` like the other R commands ([gimbal_task.h](User/APP/gimbal_task.h#L22-L24), [gimbal_task.c](User/APP/gimbal_task.c#L440)). No physical radius was invented for R. | R's angle scale/sign (`needrad2true`: `-rad × 3`), zero offset, and mechanics still need real-machine calibration, as do the X/Y/Z linear radii, wheel radius, cargo coordinates, speeds, and waits. |
| CAN feedback had a structure-type mismatch for wheels, no `dm3519_fbdata` prototype, and the CAN2 X branch read the CAN1 receive buffers. | `dm4310_fbdata()` / `dm3519_fbdata()` now take `motor_fbpara_t *` and are declared in [dm_drv.h](User/Devices/DM_Motor/dm_drv.h#L149-L150). All call sites pass `&…para`; CAN2 uses `g_Can2RxData` / `RxHeader2.DataLength` for wheels and X ([can_bsp.c](User/Bsp/can_bsp.c#L143-L177)). CAN1 R/Y/Z parsing is unchanged. | CAN signal integrity, physical topology, termination, and actual feedback values are hardware-untested. `dm6215_fbdata` remains an unused legacy declaration. |
| Six gimbal `switch` cases fell through, speed checks used signed `< 0.15`, and task init ran every loop. | Added explicit `break`s after the affected state blocks; moved `Gimbal_init()` / `Chassis_init()` to the task entry; velocity checks now use `fabsf(vel) < 0.15f`; removed unused variables and one unused extern. | Each state transition now takes one extra task-loop tick (~1 ms); the motion sequence is still open-loop fixed timing. Blocking `while(motor_speed_judge_pass(...))` waits have no timeout, and `controlled_move()` remains unused. |
| Vision-dependent selection could use uninitialized `pick_run_x` / `pick_run_r` / `down_run_r` / `side_run_x` when vision data was absent or inconsistent. | Initialized the locals and added `target_found`; side stages and `FINAL_PLACE` now hold without commanding axes when a required target is missing. Vision invocation/parsing was **not** enabled. | Vision is still disabled in this snapshot. With the default static mappings, `FINAL_PLACE` now holds without motion instead of sending undefined targets. The `sum_num` selection logic and the vision protocol still need implementation review and hardware calibration. |
| Build hygiene: stale include path, old-style `()` prototypes, unused variables, and float/double comparisons generated warnings. | Removed the nonexistent `../User/Algorithm/filter` include; added `(void)` prototypes and matching definitions; used `fabsf` / `0.15f`; removed unused locals; added missing final newlines. | The build result applies to Keil µVision UV4 + ARMCC V5.06 update 6 (build 750) only. No new control algorithm or peripheral was added, and no runtime behavior was validated beyond compilation. |

Build comparison from the same Keil/ARMCC environment:

| Build | Errors | Warnings | Code | RO-data | RW-data | ZI-data |
| --- | --- | --- | --- | --- | --- | --- |
| Before hardening (`2b542b2`) | 0 | 59 | 50580 | 1376 | 564 | 35156 |
| Hardened snapshot | 0 | 0 | 50732 | 1376 | 564 | 35156 |

Detailed root-cause notes, anchors for each change, and the field record for
the physical CAN work are in
[docs/engineering-notes.md](docs/engineering-notes.md#hardening-record).

## Known limitations (static review)

These are the remaining limitations after the hardening pass; they are not
hardware test results. Detailed notes are in
[docs/engineering-notes.md](docs/engineering-notes.md#remaining-static-review-observations).

1. **No hardware/runtime validation.** The hardened snapshot compiles; motor
   directions, current limits, CAN feedback, the motion sequence, and fault
   behavior have not been exercised on the robot.
2. **Machine-specific calibration.** X/Y/Z radii, wheel radius, R-axis
   angular scaling/sign and zero offset, cargo coordinates, speeds, and wait
   times are hard-coded and not calibrated by this repository. Some
   coordinates are explicitly marked as example values.
3. **Vision remains incomplete.** The protocol skeleton is present, but
   acquisition/parsing are still commented out. The new guards prevent
   undefined-target motion, but the default mappings now hold at
   `FINAL_PLACE`; a complete run requires completing and validating the
   vision logic.
4. **Concurrency and blocking waits.** CAN RX callbacks write the shared
   motor object while tasks read it without locks or `volatile`; several
   checks block in `while` loops without timeouts, so a missing feedback
   stream can stall a state. `canx_send_data()` also ignores the HAL transmit
   return value.
5. **Open-loop timing.** The sequence uses fixed delays and blocking
   speed-threshold checks. The trapezoidal `controlled_move()` helper is
   still not called.

## License and attribution

**There is no project-level open-source license.** No root `LICENSE` file
was added, and no MIT/GPL/Apache license is asserted for the application
code. The code is published for portfolio and technical showcase; copyright
in the original application code remains with its author(s).

Third-party components retain their own copyright headers and licenses:
STMicroelectronics HAL/generated code and CMSIS device headers,
Arm CMSIS (Apache-2.0; see `Drivers/CMSIS/LICENSE.txt` and the ST device
`LICENSE.txt`), the prebuilt ARM math library, and FreeRTOS (MIT; ST
adaptation notes in `st_readme.txt` are BSD-3-Clause). Attribution headers
naming upstream authors (including Wang Hongxi, Zhang Hongyu, and the
DJI/RM PID header) are kept as found. See
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for the complete list.
If you plan to reuse a third-party component, follow that component's own
terms.

Repository hygiene notes — excluded files, the privacy/security scan, and
encoding details — are in
[docs/repository-notes.md](docs/repository-notes.md).

## Safety and responsible use

This firmware controls high-energy mechanical axes and can cause injury or
equipment damage if used incorrectly. It is **not** production-ready and has
not been hardware-tested as part of this publication. Before any powered
test:

- review the remaining risks above, complete the machine calibration, and
  get the code reviewed before powering the axes;
- provide an independent, accessible emergency stop and suitable fusing;
- verify current/torque limits, motor directions, soft/hard travel limits,
  and mechanical clearances at low power;
- keep people clear of the gantry, wheels, and gripper during motion;
- verify the CAN physical layer, power sequencing, and failure behavior.

The authors and contributors provide no warranty and accept no liability for
use of this snapshot. See the license/attribution section for the license
status.

---

## 简体中文

这是一个**四轴龙门架搬运机器人**控制固件的公开源码快照，底盘为两轮毂电机轮组。龙门架的四个轴为 **X（横移）、Y、Z（升降）和 R（末端旋转）**；夹爪由 PWM 舵机驱动；USART 预留给视觉/上位机通信。控制器采用 **STM32H723VGT6**，运行 FreeRTOS，通过经典 CAN 控制 DM 系列电机。

> **先读状态说明**
>
> 本源码快照已完成一轮加固：下方[加固记录](#加固记录)中可由源码静态确认的高风险控制缺陷已修复，清理后的副本用 Keil µVision/ARMCC 编译得到 **0 errors、0 warnings**；但**没有做硬件或运行时测试**。视觉集成、共享数据并发、阻塞等待及所有机器相关标定仍未解决。**未经台架复核和实机验证，不要给整机上电运行。** 详见[加固记录](#加固记录)、[已知限制](#中文-已知限制)与 [docs/engineering-notes.md](docs/engineering-notes.md)。

### 项目概览

这套固件用四个电动轴和舵机夹爪完成多轮取放动作，另有两轮底盘在工位间移动。软件由若干 FreeRTOS 任务组成，主要采用开环、时间驱动的状态机：

- `Gimbal_task()` 控制 X、Y、Z、R 四轴和夹爪；
- `Chassis_task()` 控制两个轮毂电机，并等待取放动作完成；
- CAN 反馈在 FDCAN 中断中接收，写入共享电机对象；
- 当前流程以固定延时、固定目标坐标、位置/速度指令为主，并不是闭环轨迹控制器。

仓库保留了 CubeMX 硬件配置、Keil MDK-ARM 工程，以及验证构建所需的必要厂商源码。

### 为什么文件名里是 gimbal / chassis？

这些名称沿用了早期移动机器人代码库：

- **`gimbal_task` / `gimbal_motor`** 在本项目中指龙门架机构，即 X、Y、Z、R 四轴及其动作流程，**不是**相机增稳云台；
- **`chassis_task` / `chassis_motor` / `WHEEL_*`** 指两轮底盘。

**本项目不是 RoboMaster 机器人项目。** 少量遗留注释和命名没有改掉，不能据此把它理解成 RoboMaster 底盘或云台。

### 一览

| 项目 | 本快照中的内容 |
| --- | --- |
| MCU | **STM32H723VGT6**（Cortex-M7，LQFP100）；Keil 器件 `STM32H723VGTx` |
| 工程 / 目标 | `CtrlBoard-H7_IMU` |
| 执行器 | 龙门架四轴（X/Y/Z/R）、两个轮毂电机、一路 PWM 舵机夹爪 |
| 电机控制 | R 轴 DM4310；X/Y/Z 与轮组 DM3519；经典 CAN；应用采用位置/速度模式（`POS_MODE = 0x100`） |
| RTOS | FreeRTOS + CMSIS-RTOS v1 封装；5 个任务；1 kHz tick |
| CAN | FDCAN1、FDCAN2 实际启用；FDCAN3 仅由 CubeMX 代码初始化，应用未使用 |
| CAN 时序 | 经典 CAN 帧，活动总线标称 **1 Mbit/s**（`.ioc` 记录与生成的位时序一致） |
| IMU | BMI088，SPI2；调度器启动前初始化；估计器代码存在，但当前可见任务逻辑未使用其输出 |
| 视觉 / 上位机链路 | USART10，9600 8N1，带 DMA；协议骨架存在，当前任务流程基本未启用 |
| 工程记录的构建环境 | `.ioc` 使用 STM32Cube FW_H7 V1.11.1；Keil MDK-ARM；ARMCC V5.06 update 6（build 750）；STM32H7xx DFP 3.0.0；CMSIS 5.5.1 |
| 构建检查 | 加固后的快照用 Keil 编译：**0 errors、0 warnings**（Code=50732）；产物与日志未提交 |
| 源码编码 | 21 个应用文本文件为 GBK/GB2312（另有 3 个厂商文本文件含非 UTF-8 字节），保留原始字节；GitHub 上这些文件的中文注释可能显示异常 |

### 固件架构与任务

启动流程（[Core/Src/main.c](Core/Src/main.c#L90-L139)）：HAL 初始化 → 延时 2 s → 24 MHz HSE/PLL 时钟配置 → 初始化 GPIO、DMA、SPI2、FDCAN1、FDCAN2、TIM3、FDCAN3、USART10、TIM1 → `DWT_Init(480)` → `vision_usart_Init()`（启动 TIM1 通道 3 PWM）→ 阻塞等待 BMI088 初始化成功 → 打开电源输出 → 配置并启动 FDCAN1/FDCAN2 → 创建任务并启动调度器。FDCAN3 只初始化，未配置过滤器、未启动。 

任务（[Core/Src/freertos.c](Core/Src/freertos.c#L99-L122)）：

| 任务 | 入口 | 优先级 | 栈（字） | 作用 |
| --- | --- | --- | --- | --- |
| `defaultTask` | `StartDefaultTask` | Normal | 128 | 空循环 `osDelay(1)` |
| `GIMBAL_TASK` | `Gimbal_Task` → `Gimbal_task()` | AboveNormal | 512 | 龙门架四轴与夹爪；沿用“云台”旧名 |
| `CHASSIS_TASK` | `Chassis_Task` → `Chassis_task()` | AboveNormal | 512 | 两轮底盘与移动流程 |
| `OBSERVE_TASK` | `OBSERVE_Task` | High | 512 | 当前为空循环 |
| `LED_TASK` | `LED_Task` | AboveNormal | 128 | 当前为空循环 |

`USART_Task` 仅以注释形式存在，未创建。`Chassis_task()` 置位 `motctrl.motorReady = 1`，`Gimbal_task()` 在 `ARM_STAGE_INIT` 等待该标志后回零并开始动作。任务之间没有队列或互斥量，依靠共享全局变量协作。

**运动控制。** [dm_drv.c](User/Devices/DM_Motor/dm_drv.c) 实现 MIT、位置/速度和速度模式；当前任务流程全部使用 `POS_MODE`。`pos_speed_ctrl()` 将位置、速度作为两个小端 IEEE-754 float 装入 8 字节标准 CAN 帧，并以 1 ms 间隔重复发送 10 次（[dm_drv.c](User/Devices/DM_Motor/dm_drv.c#L222-L243)）。使能、保存零点、失能分别发送 8 字节特殊帧（末字节 0xFC、0xFE、0xFD），地址为 `基础 ID + 模式偏移`（[dm_drv.c](User/Devices/DM_Motor/dm_drv.c#L111-L171)）。直线位移通过 `length / radius × GR_3519` 换算，R 轴另用 `needrad2true()` 的 `-rad × 3` 比例（[dm_drv.c](User/Devices/DM_Motor/dm_drv.c#L297-L318)）。

**龙门架状态机。** [gimbal_task.c](User/APP/gimbal_task.c) 使用 [global.h](User/APP/global.h#L49-L94) 中的 `ArmController` 阶段：先完成六组 `PICKUP_*` / `GRAB_DOWN_*` 取放，再进入 `ARRIVE_FIRST`、`SCANING_FIRST`、`ACHIEVE_FIRST`、左右侧二次流程、`FINAL_PLACE` 和 `COMPLETE`。目标位置在 `cargoPositions[12][6]` 表中，源码自己标注为“示例值，需根据机械结构调整”；各轴半径也标注“待调整”，均属于具体机器的标定参数。

**底盘状态机。** [chassis_task.c](User/APP/chassis_task.c) 使用 [global.h](User/APP/global.h#L12-L27) 中的 `MotionController` 阶段：`INIT` → `MOVE_TO_PICKUP` → `WAIT_PICKUP` → `RETURN_FIRST` → `WAIT_PLACE_FIRST` → `MOVE_SECOND` → `WAIT_PLACE_SECOND` → `RETURN_HOME` → `COMPLETE`。四个目标位置为 `{-1.85, 2.81, -2.60, -0.00}` m，固定等待阈值为 110 s、113 s、35 s（[global.h](User/APP/global.h#L24-L27)）。`controlled_move()` 梯形规划函数存在，但所有调用均被注释掉。

**视觉与 IMU。** USART10 具备 4 字节 `0xAA … 0xBB` 帧协议骨架，但主数据解析函数和 `vision_handle()` 调用在当前代码中被注释掉，映射数组保持编译期默认值。加固后，目标映射缺失或不一致时，侧向/最终放置阶段会保持不动，不再下发未初始化目标。BMI088 在启动阶段初始化，仓库包含 Mahony、Kalman、EKF、PID、VMC 等算法模块，但当前可见的龙门架/底盘任务并未使用 IMU 或 PID 输出做闭环控制，也没有 INS 任务。

### CAN 总线分配

基础发送 ID 和反馈 ID 定义于 [gimbal_task.h](User/APP/gimbal_task.h#L9-L16) 与 [chassis_task.h](User/APP/chassis_task.h#L16-L19)；实际总线由各初始化和控制调用传入的 `hfdcan1` / `hfdcan2` 决定（[gimbal_task.c](User/APP/gimbal_task.c#L68-L100)、[chassis_task.c](User/APP/chassis_task.c#L71-L88)）。

| 执行器 | 源码标注的电机 | 总线 | 基础发送 ID / 反馈 ID | `POS_MODE` 实际仲裁 ID |
| --- | --- | --- | --- | --- |
| R — 末端旋转 | DM4310 | **CAN1** | `0x04` / `0x08` | `0x104` |
| X — 横移轴 | DM3519 | **CAN2** | `0x05` / `0x09` | `0x105` |
| Y — 线性轴 | DM3519 | **CAN1** | `0x06` / `0x0A` | `0x106` |
| Z — 升降轴 | DM3519 | **CAN1** | `0x07` / `0x0B` | `0x107` |
| 左轮 | DM3519 | **CAN2** | `0x00` / `0x02` | `0x100` |
| 右轮 | DM3519 | **CAN2** | `0x01` / `0x03` | `0x101` |

要点：

- 当前流程的报文 ID = 基础 ID + `POS_MODE`（`0x100`）；使能、保存零点、失能也使用 `base + mode`。驱动虽支持 MIT（`+0x000`）和速度（`+0x200`）模式，但可见任务流程没有使用。
- **X 轴放在 CAN2 是布线原因。** [gimbal_task.c](User/APP/gimbal_task.c#L82-L86) 行内注释写明“因布线问题将横移轴控制电机置于can2总线”。文件头注释仍把 X 写在 CAN1，已经过时；可执行初始化代码实际把 X 放在 CAN2。
- CAN1 标准帧过滤到 RX FIFO0，由 `HAL_FDCAN_RxFifo0Callback()` 分发 R、Y、Z 反馈；CAN2 过滤到 RX FIFO1，由 `HAL_FDCAN_RxFifo1Callback()` 分发轮组和 X 反馈（[can_bsp.c](User/Bsp/can_bsp.c#L143-L177)）。反馈统一写入各电机的 `para` 字段（`motor_fbpara_t *`），CAN2 回调只使用 CAN2 缓冲区/帧头，CAN1 的 R/Y/Z 解析保持不变；详见[加固记录](#加固记录)。
- FDCAN3 已初始化但未启动，应用未使用。
- `.ioc` 记录的标称波特率为 **1,000,000 bit/s**（FDCAN1/2/3）。源码使用经典 CAN 帧、关闭比特率切换；24 MHz HSE 与 PLL2（M=24、N=200、P=2）给出 100 MHz FDCAN 内核时钟，对应 CAN1 为 100 MHz/(4×25)=1 Mbit/s，CAN2 为 100 MHz/(5×20)=1 Mbit/s。没有猜测波特率。

代码只能证明逻辑总线分配与 FDCAN 配置，不能证明物理拓扑、收发器型号、线束长度或终端电阻。

### 工程问题与处理

根据**作者现场记录**：机器曾运行错乱；作者排查 CAN 信号、重新做物理 CAN 拓扑/布局，并增加合适的终端电阻后，运行错乱得到解决。

范围说明：本仓库**没有**线束图、示波器记录、电阻实测值、错误帧统计，也没有受控的前后对比测试。源码只能验证上表的逻辑 CAN 分配和 FDCAN 配置，无法证明物理接线/终端电阻确实改过，也无法量化效果。因此这段内容只作为作者现场经验记录，不作为独立验证过的证据。

通用排查思路（例如：简单线性总线两端各 120 Ω 时，断电测 CANH–CANL 约 60 Ω；终端只在物理两端；所有节点波特率一致；无重复 ID）见 [docs/engineering-notes.md](docs/engineering-notes.md#field-record-can-troubleshooting-and-termination)。这些是通用检查，不代表作者现场使用的具体数值。

### 代码阅读地图

| 路径 | 阅读目的 |
| --- | --- |
| [Core/Src/main.c](Core/Src/main.c) | 启动顺序、时钟、BMI088 与 FDCAN 初始化、调度器启动 |
| [Core/Src/freertos.c](Core/Src/freertos.c) | 任务创建、优先级、栈、任务循环 |
| [User/APP/gimbal_task.c](User/APP/gimbal_task.c) / [.h](User/APP/gimbal_task.h) | 龙门架四轴与夹爪流程、轴 ID、各轴使用的 CAN 句柄、取放坐标表 |
| [User/APP/chassis_task.c](User/APP/chassis_task.c) / [.h](User/APP/chassis_task.h) | 两轮底盘状态机、轮 ID 与几何参数 |
| [User/APP/global.h](User/APP/global.h) / [global.c](User/APP/global.c) | 状态枚举、等待时间、共享结构体、速度判断辅助函数 |
| [User/Bsp/can_bsp.c](User/Bsp/can_bsp.c) / [.h](User/Bsp/can_bsp.h) | FDCAN 过滤器与启动、发送封装、反馈分发 |
| [User/Devices/DM_Motor/dm_drv.c](User/Devices/DM_Motor/dm_drv.c) / [.h](User/Devices/DM_Motor/dm_drv.h) | DM 报文编解码、使能/回零命令、单位换算 |
| [User/Bsp/bsp_PWM.c](User/Bsp/bsp_PWM.c) / [Core/Src/tim.c](Core/Src/tim.c) | 舵机 PWM 输出 |
| [User/APP/vision_usart.c](User/APP/vision_usart.c) / [.h](User/APP/vision_usart.h) | 视觉/上位机 UART 协议骨架（基本未启用） |
| [Core/Src/fdcan.c](Core/Src/fdcan.c) / [CtrlBoard-H7_IMU.ioc](CtrlBoard-H7_IMU.ioc) | FDCAN 位时序与引脚、CubeMX 硬件配置 |
| [User/Algorithm/](User/Algorithm/) · [User/Controller/](User/Controller/) · [User/Lib/](User/Lib/) | Mahony/Kalman/EKF、PID/控制工具与数学辅助；大部分不在当前活动流程中 |
| [User/Devices/BMI088/](User/Devices/BMI088/) | IMU 驱动与 SPI 中间件 |
| [MDK-ARM/CtrlBoard-H7_IMU.uvprojx](MDK-ARM/CtrlBoard-H7_IMU.uvprojx) | Keil 目标、源文件分组、包含路径、工具链 |

`User/Algorithm/VMC/VMC_calc.c` 与 `User/APP/servo.c` 不在 Keil 目标源文件列表中；一些已编译的估计器/控制器模块也未被当前任务调用。完整纳入/排除说明见 [docs/repository-notes.md](docs/repository-notes.md)。

### 构建与复现

1. 使用带 **ARMCC V5.06 update 6（build 750）** 的 Keil MDK-ARM（或工程记录的同等工具链）。工程保存为 ARM Compiler 5（`uAC6=0`），启用 C99，器件包为 STM32H7xx DFP 3.0.0。
2. 打开 [MDK-ARM/CtrlBoard-H7_IMU.uvprojx](MDK-ARM/CtrlBoard-H7_IMU.uvprojx)，构建目标 `CtrlBoard-H7_IMU`。快照包含所需源码、启动汇编、HAL、CMSIS 头文件/数学库和 FreeRTOS 文件。
3. `MDK-ARM/CtrlBoard-H7_IMU/`、`.uvoptx`、`.uvguix.*`、`.axf`、`.hex`、`.map`、J-Link 日志等不会提交，Keil 构建时会重新生成。

**已验证的构建（加固后的快照）：** 快照使用 Keil µVision `UV4.exe -b` 与 ARMCC V5.06 update 6（build 750）构建，结果为 **0 errors、0 warnings**；报告的尺寸为：

```text
Code=50732  RO-data=1376  RW-data=564  ZI-data=35156
```

加固前的提交 `2b542b2` 构建结果为 0 errors、59 warnings（Code=50580）；本轮加固在不破坏构建的前提下修复了控制路径问题并清除了警告。这只是编译结果，**不是硬件或运行时测试**。工程中原先不存在的 `../User/Algorithm/filter` 包含路径已移除。完整前后对比与残留风险见[加固记录](#加固记录)和[中文-已知限制](#中文-已知限制)。

CubeMX `.ioc` 记录的固件包为 STM32Cube FW_H7 V1.11.1，目标工具链为 MDK-ARM V5.27。重新用 CubeMX 生成可能覆盖生成文件和手工修改的用户代码段，务必先备份并检查差异；上述验证构建使用的是提交的快照，而不是重新生成的结果。

源码编码说明：部分应用文件为 GBK/GB2312，Keil 工程和启动文件使用 CRLF；`.gitattributes` 禁用文本换行转换，以保留原始字节。GitHub 上这些文件的中文注释可能显示为替换字符。请用支持编码选择的编辑器修改，不要在单个文件里混用编码。

### 加固记录

以下改动完成于首次公开之后的加固轮次，均经过编译验证，但**没有经过硬件/运行时验证**。改动仅限能由本快照静态确认的缺陷与构建卫生问题。

| 问题与根因 | 本轮修复 | 残留风险 / 仍需标定 |
| --- | --- | --- |
| `chassis`、`gimbal` 指针未初始化却被 `Chassis_init()` / `Gimbal_init()` 解引用，属未定义行为；两个初始化函数还在每次任务循环重复执行。 | 两个指针静态指向真实存储对象 `global_move`（[chassis_task.c](User/APP/chassis_task.c#L69)、[gimbal_task.c](User/APP/gimbal_task.c#L28)）；初始化移至任务入口，每次任务启动只执行一次（[freertos.c](Core/Src/freertos.c#L174-L203)）。 | `global_move` 仍由 CAN 接收中断写入、由任务读取，没有加锁或 `volatile`；该并发设计仍需结合实机复核。 |
| `R_RADIUS = 0.0` 被传给 `length2rad(0, R_RADIUS)`，但 R 轴本应使用角度域命令，产生 0/0 → NaN。 | 移除 `R_RADIUS`；R 轴回零改用与其他 R 命令一致的 `needrad2true(R_ZERO_ANGLE)`（[gimbal_task.h](User/APP/gimbal_task.h#L22-L24)、[gimbal_task.c](User/APP/gimbal_task.c#L440)）。没有为 R 编造物理半径。 | R 轴角度比例/方向（`needrad2true` 的 `-rad × 3`）、零点，以及 X/Y/Z 直线半径、轮径、取放坐标、速度和延时均需实机标定。 |
| CAN 反馈存在轮组结构体类型不匹配、`dm3519_fbdata` 缺少原型、CAN2 的 X 轴分支误读 CAN1 接收缓冲区的问题。 | `dm4310_fbdata()` / `dm3519_fbdata()` 统一接收 `motor_fbpara_t *` 并在 [dm_drv.h](User/Devices/DM_Motor/dm_drv.h#L149-L150) 中声明。反馈调用全部传入 `&…para`；CAN2 的轮组与 X 轴统一使用 `g_Can2RxData` / `RxHeader2.DataLength`（[can_bsp.c](User/Bsp/can_bsp.c#L143-L177)）。CAN1 的 R/Y/Z 解析逻辑未改。 | CAN 信号质量、物理拓扑、终端电阻和实测反馈值仍未经硬件验证。`dm6215_fbdata` 仍是未使用的遗留声明。 |
| 龙门架状态机有 6 处 `switch` 分支贯穿；速度判断使用带符号的 `< 0.15`；任务初始化在每次循环中重跑。 | 为受影响状态块补齐显式 `break`；`Gimbal_init()` / `Chassis_init()` 移到任务入口执行一次；速度判断统一改为 `fabsf(vel) < 0.15f`；删除未用变量和一个未用 extern。 | 每次状态切换增加约一个任务循环（约 1 ms）；运动流程仍是开环固定时序。阻塞式 `while(motor_speed_judge_pass(...))` 无超时，`controlled_move()` 仍未启用。 |
| 视觉数据缺失或不一致时，侧向/最终放置阶段可能使用未初始化的 `pick_run_x` / `pick_run_r` / `down_run_r` / `side_run_x`。 | 初始化这些局部变量并增加 `target_found`；目标缺失时侧向阶段与 `FINAL_PLACE` 保持不动、不下发轴命令。**没有**启用视觉调用或解析。 | 视觉当前仍未启用。在默认静态映射下，`FINAL_PLACE` 现在会保持不动而不再下发未定义目标；`sum_num` 选择逻辑与视觉协议仍需补全、复核和实机标定。 |
| 构建卫生问题：不存在的包含路径、旧式 `()` 原型、未用变量、浮点/双精度混合比较产生警告。 | 移除不存在的 `../User/Algorithm/filter`；为相关原型和定义补 `(void)`；改用 `fabsf` / `0.15f`；删除未用局部变量；补齐文件尾换行。 | 构建结果仅对应 Keil µVision UV4 + ARMCC V5.06 update 6（build 750）。没有加入新的控制算法或外设，也没有做编译之外的运行时验证。 |

同一 Keil/ARMCC 环境下的构建对比：加固前 `2b542b2` 为 **0 errors、59 warnings**，Code=50580；加固后为 **0 errors、0 warnings**，Code=50732（RO-data=1376、RW-data=564、ZI-data=35156 不变）。详细说明与各改动锚点见 [docs/engineering-notes.md](docs/engineering-notes.md#hardening-record)。

### 中文-已知限制

以下为加固后仍存在的限制，不是硬件测试结论。详见 [docs/engineering-notes.md](docs/engineering-notes.md#remaining-static-review-observations)。

1. **没有硬件/运行时验证**：加固后的快照只完成了编译验证；电机方向、电流/力矩限制、CAN 反馈、动作流程和失效行为均未在整机上验证。
2. **机器相关参数未标定**：X/Y/Z 半径、轮径、R 轴角度比例/方向与零点、取放坐标、速度、等待时间均为硬编码，部分明确标注为示例值；仓库不对这些参数做标定。
3. **视觉未完成**：协议骨架存在，但采集/解析仍未启用；新增的保护能避免未定义目标被下发，但也意味着默认映射会在 `FINAL_PLACE` 保持不动。完整流程需要补全并验证视觉逻辑。
4. **并发与阻塞等待**：CAN 接收回调写入共享电机对象，任务读取时没有加锁或 `volatile`；多处判断在 `while` 循环中无超时阻塞，反馈丢失可能使状态卡住；`canx_send_data()` 也忽略 HAL 发送返回值。
5. **开环时序**：流程依赖固定延时和阻塞式速度阈值判断；梯形规划 `controlled_move()` 仍未调用。

### 许可与署名

**没有添加项目级开源许可证。** 没有新增根目录 `LICENSE`，也没有为应用代码声明 MIT/GPL/Apache 等许可。代码用于作品展示与技术展示；原始应用代码的版权仍归原作者所有。

第三方组件保留各自版权头和许可：STMicroelectronics HAL/生成代码与 CMSIS 器件头文件、Arm CMSIS（Apache-2.0，见 `Drivers/CMSIS/LICENSE.txt` 与 ST 器件目录的 `LICENSE.txt`）、预编译 ARM 数学库、FreeRTOS（MIT；ST 在 `st_readme.txt` 中的修改说明为 BSD-3-Clause）。代码中 Wang Hongxi、Zhang Hongyu 以及 DJI/RM 的 PID 归属头按原样保留。完整列表见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。如需复用第三方组件，请遵循该组件自身条款。

仓库清理范围、隐私/安全检查与编码说明见 [docs/repository-notes.md](docs/repository-notes.md)。

### 安全声明

本固件控制大功率机械轴，使用不当会造成人身伤害或设备损坏。它**不是**可直接量产或上电即用的固件，本次公开也未进行硬件测试。任何上电测试前，请复核上面的残留风险、完成机器标定并安排代码复核，配置独立且易于触及的急停与合适保险，在低功率下确认电流/力矩限制、电机方向、软硬限位和机械间隙，测试时让人员远离龙门架、轮组和夹爪，并核实 CAN 物理层、上电时序和失效行为。作者与贡献者不提供任何担保，也不对使用本快照造成的后果承担责任。许可状态见上文。
