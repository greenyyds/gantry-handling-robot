# Engineering notes, hardening record, and remaining review items

This page separates four kinds of information:

1. a field record supplied by the project author about the physical CAN bus;
2. general bench checks that follow from that record;
3. code and build changes made in the hardening pass; and
4. limitations that remain after hardening.

None of this is a substitute for a hardware test. The hardened snapshot
compiled with the recorded Keil/ARMCC toolchain with no errors or warnings,
but compilation does not exercise runtime behavior, motor directions, limits,
or the CAN physical layer.

## Field record: CAN troubleshooting and termination

The project author reports that the robot exhibited erratic operation, and
that the problem was addressed by:

1. troubleshooting/inspecting the CAN signals;
2. redoing the physical CAN bus topology/layout;
3. adding suitable termination resistors; and
4. after those changes, resolving the erratic operation.

This is the author's field record for the project. The repository does not
include the original or final harness drawing, the exact topology, resistor
values or count, oscilloscope captures, bit-error counters, or a controlled
before/after test. Those details therefore cannot be verified from the
source code.

What the code can establish is narrower: the logical allocation of motors to
FDCAN1 and FDCAN2, the standard CAN IDs, and the FDCAN bit-timing
configuration described in [architecture.md](architecture.md#5-can-allocation-and-bus-timing).
It cannot prove that a physical rewiring or termination change was made, nor
quantify its effect. The author's reported result should be read as a field
note, not as an independently reproduced measurement.

### General CAN physical-layer checks

These are standard checks to perform on the actual hardware; they are not a
claim about the exact values the author used.

- With the bus unpowered and all nodes disconnected, inspect CANH/CANL for
  shorts and measure resistance across the pair. A simple linear high-speed
  CAN bus with two 120 Ω terminators measures roughly 60 Ω; a reading near
  120 Ω suggests one terminator is missing or a node is disconnected, while a
  much lower reading suggests excess termination or a wiring fault.
- Terminate at the two physical ends of the main trunk. Avoid star branches
  and long stubs; keep the bus as a single twisted-pair trunk with short
  drops and a common ground reference as required by the transceiver design.
- Confirm that every node uses the same bit rate and sample point. This
  firmware is configured for classic CAN at 1 Mbit/s; verify that all
  connected motor controllers and any analyzer match that configuration.
- Confirm that the transceiver is powered and not held in standby/silent
  mode, that CANH/CANL are not swapped, and that no two nodes transmit with
  the same arbitration ID.
- Use a CAN analyzer or oscilloscope to check dominant/recessive levels,
  edges, ACK slots, and error frames. Re-test the full motion sequence after
  any harness change.

The repository cannot confirm which of these steps the author performed.

## Hardening record

This hardening pass follows the initial public commit `2b542b2`. Each fix is
limited to behavior or cleanup that can be justified from the snapshot. No
hardware or runtime test was performed, and no compiler warnings were
suppressed by changing compiler flags.

### 1. Motor-controller pointers and one-time task initialization

**Root cause.** `chassis` and `gimbal` were file-scope pointers with no
initializer, so they started as null. `Chassis_init()` and `Gimbal_init()`
dereferenced them immediately. In addition, both initialization routines were
called at the top of the task functions, which the FreeRTOS wrappers invoke on
every loop iteration.

**Fix.**

- `chassis` and `gimbal` now statically point to the real `global_move`
  storage object ([chassis_task.c](../User/APP/chassis_task.c#L69),
  [gimbal_task.c](../User/APP/gimbal_task.c#L28)). `global_move` is defined in
  [can_bsp.c](../User/Bsp/can_bsp.c#L8) and was already declared `extern`.
- `Chassis_init()` and `Gimbal_init()` are called once at the start of
  `Chassis_Task` and `Gimbal_Task`, before their `for(;;)` loops
  ([freertos.c](../Core/Src/freertos.c#L174-L203)); the calls inside
  `Chassis_task()` and `Gimbal_task()` were removed.

**Residual risk.** `global_move` is still written from CAN RX interrupts and
read from the tasks without a lock or `volatile` qualification. The pointer
fix removes the immediate undefined behavior but does not make the shared
data model race-free. This requires hardware/bench review.

**Calibration needed.** None for this item.

### 2. Rotary R-axis zero target

**Root cause.** The R axis is a rotary axis and all real R moves use
`needrad2true(angle)`. Two states instead used
`length2rad(0, R_RADIUS)` with `R_RADIUS` defined as `0.0`, causing a
`0.0f / 0.0f` NaN that was sent as a position target.

**Fix.**

- Removed the misleading `R_RADIUS` macro and added an explicit angular zero
  constant with comments in [gimbal_task.h](../User/APP/gimbal_task.h#L22-L24).
- Replaced all three zero-target uses of the R axis with
  `needrad2true(R_ZERO_ANGLE)` ([gimbal_task.c](../User/APP/gimbal_task.c#L440),
  [line 578](../User/APP/gimbal_task.c#L578),
  [line 677](../User/APP/gimbal_task.c#L677)).
- Added a comment at `length2rad()` stating that it is for linear axes only
  and that R must use `needrad2true()` ([dm_drv.c](../User/Devices/DM_Motor/dm_drv.c#L305)).
- No physical radius was guessed for the rotary axis.

**Residual risk / calibration needed.** The R-axis scaling and sign in
`needrad2true()` (`-rad * 3`) and its zero offset still need real-machine
verification. The X/Y/Z linear radii, wheel radius, cargo coordinates,
velocities, and wait times are also project constants that must be calibrated
on the actual mechanism; the source itself marks some of them as example
values.

### 3. CAN feedback type and buffer handling

**Root cause.** The two used feedback decoders were written for
`Gimbal_Motor_t *`. Wheel feedback passed a `Chassis_Motor_t *`, whose
`para` field is at a different offset. `dm3519_fbdata()` also had no declared
prototype, so the compiler could not type-check its arguments. Separately,
the CAN2 callback's X-axis branch passed the CAN1 data buffer and header
length.

**Fix.**

- `dm4310_fbdata()` and `dm3519_fbdata()` now take `motor_fbpara_t *` and
  have matching prototypes in [dm_drv.h](../User/Devices/DM_Motor/dm_drv.h#L149-L150);
  their bodies write through that feedback-field pointer
  ([dm_drv.c](../User/Devices/DM_Motor/dm_drv.c#L76-L109)).
- Every call site passes `&…para`: CAN1 R/Y/Z use the gimbal feedback fields,
  and CAN2 wheels use the chassis feedback fields and X uses the gimbal X
  feedback field ([can_bsp.c](../User/Bsp/can_bsp.c#L143-L177)).
- CAN2's X-axis branch now uses `g_Can2RxData` and
  `RxHeader2.DataLength`; the callback also uses the correct FIFO1 comment.
  The CAN1 R/Y/Z parsing and the receive-buffer lengths are unchanged.
- Removed the unused `extern global_motor_t chassis_move;` declaration.

**Residual risk.** The physical CAN bus, termination, signal quality, and
actual feedback values remain hardware-untested. `dm6215_fbdata` is still an
unused legacy prototype with no implementation in this snapshot; it is not
part of the active flow. The shared ISR/task data concerns from item 1 also
apply to feedback.

**Calibration needed.** Motor feedback polarity/ranges and the physical bus
need bench validation; IDs and bit timing are verified from the source only.

### 4. State-machine transitions, speed checks, and unused code

**Root cause.** Six `Gimbal_task()` cases ended without `break` and fell
into the next case. Speed checks used signed comparisons (`vel < 0.15`), so a
negative velocity satisfied a "stopped" test. Unused variables and an unused
extern produced build warnings.

**Fix.**

- Added explicit `break` statements at the ends of the affected state
  blocks: `ARM_STAGE_SCANING_FIRST`, `ARM_STAGE_ARRIVE_SECOND_L`,
  `ARM_STAGE_SCANING_ACHIEVE_SECOND_L`, `ARM_STAGE_ARRIVE_SECOND_R`,
  `ARM_STAGE_SCANING_ACHIEVE_SECOND_R`, and `ARM_STAGE_FINAL_PLACE`
  ([gimbal_task.c](../User/APP/gimbal_task.c)). Each block already set
  `armCtrl.currentStage` to its successor; the next stage now runs on the
  following task loop instead of in the same call. No stage is skipped.
- Changed velocity-threshold checks to `fabsf(vel) < 0.15f` in
  [global.c](../User/APP/global.c#L9-L66) and the three chassis wait
  conditions in [chassis_task.c](../User/APP/chassis_task.c#L121-L178).
- Removed the two unused `current_plat_num` locals and the unused
  `chassis_move` declaration.

**Residual risk / calibration needed.** Each state transition now adds about
one 1 ms task-loop tick. The overall motion sequence is still open-loop and
uses fixed timing; the threshold 0.15 rad/s is still a hard-coded value that
may need tuning. `controlled_move()` remains unused, so it does not represent
validated ramp behavior. Several checks still block in
`while(motor_speed_judge_pass(...))` loops with no timeout, so loss of CAN
feedback can stall a state.

### 5. Vision-dependent target safety

**Root cause.** The vision-UART receive path and main parser are still
disabled, so the mapping arrays hold compile-time defaults. The side-zone and
final-placement stages could reach axis commands with uninitialized
`pick_run_x` / `pick_run_r` / `down_run_r` / `side_run_x` values when the
expected mapping was absent or inconsistent.

**Fix.**

- Initialized those locals and added a `target_found` flag in the two side
  stages and in `ARM_STAGE_FINAL_PLACE`
  ([gimbal_task.c](../User/APP/gimbal_task.c#L590-L852)).
- If a side stage is told a target exists (`run_judge == 1`) but no platform
  mapping matches, it returns without commanding the axes. `FINAL_PLACE`
  similarly holds without axis commands when no remaining-box target is
  found.
- The vision calls, UART receive enable, and protocol parser were **not**
  enabled; this is a fail-safe guard, not a vision implementation.

**Residual risk / calibration needed.** With the current default static
mappings, the sequence now reaches `FINAL_PLACE` and holds there without
motion rather than sending undefined targets. A complete handling run
requires finishing and validating the vision integration and the remaining
box-selection logic (`sum_num` calculation in `FINAL_PLACE`). That logic
and the protocol require implementation review and real-hardware testing.

### 6. Build hygiene

**Root cause.** The Keil include path listed a directory that does not exist
in the snapshot. Old-style `()` prototypes, single-precision values compared
with double constants, unused variables, and missing final newlines produced
59 warnings in the baseline build.

**Fix.**

- Removed the stale `../User/Algorithm/filter` include path from the Keil
  target (a minimal one-line project-file change).
- Added `(void)` parameter lists to the affected prototypes and matching
  definitions in `vision_usart`, `servo`, `bsp_PWM`, and `dm_drv`.
- Used `fabsf` and `0.15f` in the speed checks; removed the two unused
  `current_plat_num` locals, the unused `last_receive_time` variable and its
  assignments, and the unused `chassis_move` extern.
- Added the missing final newlines to the affected files.

**Residual risk.** The build was verified only with the recorded Keil
MDK-ARM/UV4 and ARMCC V5.06 update 6 (build 750) environment. No new control
algorithm, peripheral, or third-party source change was introduced.

## Build observations

Baseline and hardened builds used the same Keil µVision `UV4.exe -b`
environment and ARMCC V5.06 update 6 (build 750), target `CtrlBoard-H7_IMU`.

| Build | Errors | Warnings | Code | RO-data | RW-data | ZI-data |
| --- | --- | --- | --- | --- | --- | --- |
| Before hardening (`2b542b2`) | 0 | 59 | 50580 | 1376 | 564 | 35156 |
| Hardened snapshot | 0 | 0 | 50732 | 1376 | 564 | 35156 |

The warning count dropped from 59 to 0 through the prototype, type, constant,
unused-code, newline, and include-path changes above. No warning was
suppressed by changing compiler flags. Build logs and binary outputs were
kept out of the commit, as before. These are compile results only; no
hardware or runtime test was performed.

## Remaining static-review observations

The following items are **not** fixed by this hardening pass. They are
recorded so that a clean build is not mistaken for a validated controller.

1. **Shared ISR/task data.** `global_move` is written from FDCAN receive
   callbacks and read by both tasks without a critical section, lock, or
   `volatile` qualification. Per-field 32-bit access may be atomic on this
   MCU, but the multi-field state is not synchronized. A reviewed data-sharing
   design is still needed.
2. **Blocking waits with no timeout.** Many motion steps wait in
   `while(motor_speed_judge_pass(gimbal)){;}` without a time limit or fault
   path. A missing feedback stream or a stalled motor can hang the gantry
   task. The chassis wait conditions use time thresholds plus speed checks,
   but still have no explicit fault state.
3. **CAN transmit error handling.** `canx_send_data()` ignores the return
   value from `HAL_FDCAN_AddMessageToTxFifoQ()`. A full TX FIFO or bus error
   is not detected by the application.
4. **Vision and selection logic.** The vision UART receive/parser integration
   is still disabled and the `sum_num` remaining-box selection is not
   validated. The new guards make missing data fail-safe (hold/skip), but a
   complete autonomous sequence requires the author's vision design to be
   finished and tested.
5. **Machine calibration.** The hard-coded X/Y/Z radii, wheel radius, R-axis
   angle scale/sign and zero offset, cargo coordinates, velocities, delays,
   and servo endpoints are uncalibrated. Nothing in this repository verifies
   motor directions, travel limits, gripper force, or collision clearance.
6. **Open-loop motion.** `controlled_move()` is still unused and the sequence
   continues to use fixed delays. The firmware is not a validated closed-loop
   trajectory controller.

As with the rest of the repository, none of these items has been exercised on
hardware during this publication pass. The [field record](#field-record-can-troubleshooting-and-termination)
about physical CAN topology and termination remains the author's report and
is not independently verified here.
