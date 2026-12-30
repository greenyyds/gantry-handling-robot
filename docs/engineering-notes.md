# Engineering notes and static review

This page separates three kinds of information:

1. a field record supplied by the project author about the physical CAN bus;
2. general bench checks that follow from that record;
3. findings from reading the code in this snapshot.

None of the findings below is a substitute for a hardware test. The snapshot
compiled successfully with the recorded Keil/ARMCC toolchain, but compilation
does not exercise runtime behavior, motor directions, limits, or the CAN
physical layer.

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

## Static-review observations

The items below were found by reading the snapshot. None was exercised on
hardware during repository preparation. They are recorded here so that a
reader does not mistake a successful compile for a validated controller.

### 1. Motor-controller pointers are never assigned (high impact)

`chassis` and `gimbal` are file-scope pointers that default to null:

- [chassis_task.c](../User/APP/chassis_task.c#L68) declares
  `global_motor_t *chassis;`, and `Chassis_init()` dereferences it at
  [lines 72-85](../User/APP/chassis_task.c#L70-L87).
- [gimbal_task.c](../User/APP/gimbal_task.c#L28) declares
  `global_motor_t *gimbal;`, and `Gimbal_init()` dereferences it at
  [lines 71-98](../User/APP/gimbal_task.c#L68-L100).

No assignment to either pointer exists anywhere else in the snapshot. The
actual storage object `global_move` is defined in
[can_bsp.c](../User/Bsp/can_bsp.c#L8). As written, starting the tasks would
dereference null pointers. This is a compile-clean but runtime-critical
issue; the intended pointer setup must be restored before any powered test.

### 2. Zero radius can generate a NaN R-axis target (high impact)

`R_RADIUS` is defined as `0.0` in
[gimbal_task.h](../User/APP/gimbal_task.h#L22). Two states call
`length2rad(0, R_RADIUS)`
([gimbal_task.c:578](../User/APP/gimbal_task.c#L578) and
[gimbal_task.c:670](../User/APP/gimbal_task.c#L670)). `length2rad()` computes
`length / radius * GR_3519`
([dm_drv.c:304-309](../User/Devices/DM_Motor/dm_drv.c#L304-L309)), so the
division is `0.0f / 0.0f` and produces NaN under IEEE-754 floating-point
rules. The resulting value is passed as the position setpoint to the R-axis
controller. Whether this path is reachable depends on the state-machine
flow, but it should be fixed before running the sequence.

### 3. Wheel feedback is passed with an incompatible structure type

`dm3519_fbdata()` is defined for `Gimbal_Motor_t *`
([dm_drv.c:94](../User/Devices/DM_Motor/dm_drv.c#L94)), but the wheel feedback
cases pass `&global_move.chassis_motor[0]` and `[1]`, which are
`Chassis_Motor_t` objects
([can_bsp.c:176-177](../User/Bsp/can_bsp.c#L176-L177)). The two structures have
different layouts: `Gimbal_Motor_t` has `mode` followed by `para`, while
`Chassis_Motor_t` has `mode`, then `wheel_T`, then `para`
([dm_drv.h](../User/Devices/DM_Motor/dm_drv.h#L125-L136)). If these branches
run, feedback is written at the wrong offsets and the values read by the
chassis wait conditions are not the intended `chassis_motor[].para` fields.

`dm3519_fbdata` is also not declared in `dm_drv.h`; only `dm4310_fbdata` and
`dm6215_fbdata` are declared there
([dm_drv.h:149-150](../User/Devices/DM_Motor/dm_drv.h#L149-L150)). That is why
the successful build still reports implicit-declaration warnings and does not
type-check the pointer arguments.

### 4. CAN2 callback uses CAN1 buffers for the X-axis branch

Inside `HAL_FDCAN_RxFifo1Callback()` (the CAN2 receive path), the
`AXIS_X_F` case passes `g_Can1RxData` and `RxHeader1.DataLength` rather than
the CAN2 buffer and header
([can_bsp.c:178](../User/Bsp/can_bsp.c#L178)). The switch selector is the CAN2
header ID, but the payload and length are taken from the CAN1 receive
buffers. This is a likely copy/paste defect and should be reviewed alongside
the structure-type issue above.

### 5. Vision-driven behavior is disabled in this snapshot

The UART protocol skeleton exists, but:

- `StartUartReceive()` is commented out in `vision_usart_Init()`
  ([vision_usart.c:66-72](../User/APP/vision_usart.c#L66-L72));
- the data parser is commented out ([vision_usart.c:204-249](../User/APP/vision_usart.c#L204-L249));
- the call to it in the receive-event callback is commented out
  ([vision_usart.c:287](../User/APP/vision_usart.c#L287)); and
- the calls to `vision_handle()` in the gantry task are commented out
  throughout [gimbal_task.c](../User/APP/gimbal_task.c#L148).

The mapping arrays are therefore left at their defaults
([gimbal_task.c:30-36](../User/APP/gimbal_task.c#L30-L36)). In particular,
`goal_num` stays all zero while `ARM_STAGE_FINAL_PLACE` computes
`sum_num = 21` and searches for a matching platform number; if no vision data
has populated the arrays, the local `pick_run_x` / `pick_run_r` /
`down_run_r` / `side_run_x` variables may be used without having been
assigned ([gimbal_task.c:754-827](../User/APP/gimbal_task.c#L754-L827)).
That stage needs a data-source review before it can be considered safe.

### 6. Some state-machine cases fall through

Several `switch` cases in `Gimbal_task()` end without `break`, so execution
continues into the next case in the same call. Examples are
`ARM_STAGE_SCANING_FIRST` into `ARM_STAGE_ACHIEVE_FIRST`
([gimbal_task.c:449-473](../User/APP/gimbal_task.c#L449-L473)) and
`ARM_STAGE_ARRIVE_SECOND_L` into `ARM_STAGE_SCANING_ACHIEVE_SECOND_L`
([gimbal_task.c:570-590](../User/APP/gimbal_task.c#L570-L590)). Further
fall-throughs occur through `ARM_STAGE_ARRIVE_SECOND_R`,
`ARM_STAGE_SCANING_ACHIEVE_SECOND_R`, and `ARM_STAGE_FINAL_PLACE`.

Some of these may be intentional ways to chain stages immediately. If they
are intentional, explicit comments/transitions would make the sequence much
easier to audit; if not, they change the sequence and its waits.

### 7. Speed checks use signed comparisons

`motor_speed_judge_pass()` and its per-axis helpers compare
`para.vel < 0.15` without taking the absolute value
([global.c:9-66](../User/APP/global.c#L9-L66)). The chassis wait conditions
use the same signed comparison
([chassis_task.c:122-125](../User/APP/chassis_task.c#L122-L125)). A negative
velocity therefore satisfies the check, so “stationary” is not actually
established. This matters because several motion steps use these checks as
interlocks for the next mechanical action.

### 8. Initialization runs on every task iteration

The FreeRTOS wrappers call `Gimbal_task()` and `Chassis_task()` in a loop
([freertos.c:174-203](../Core/Src/freertos.c#L174-L203)); each task function
begins with its init routine
([gimbal_task.c:102-105](../User/APP/gimbal_task.c#L102-L105),
[chassis_task.c:89-94](../User/APP/chassis_task.c#L89-L94)). Consequently the
motor-enable frames are re-sent on every pass rather than only at startup.
That is inefficient at best and may interfere with timing; move initialization
to a one-time startup path or guard it.

### 9. Ramp helper is not on the active path

`controlled_move()` uses the global `MIN_SPEED` / `MAX_SPEED` macros instead
of the passed `step_devide` limits, and every call to it is commented out
([chassis_task.c:210-247](../User/APP/chassis_task.c#L210-L247)). It is not
part of the current motion sequence, so it should not be used to infer tuned
ramp behavior.

## Build observations

The successful ARMCC build produced 59 warnings. They include:

- implicit declaration of `dm3519_fbdata` in `can_bsp.c`;
- deprecated-style empty parameter lists in several headers;
- single-precision constants implicitly converted to double;
- unused variables in `gimbal_task.c` and `vision_usart.c`; and
- missing trailing newlines in a few source files.

No warning was treated as an error by the project. The warning list is useful
as a starting point, but the high-impact issues above are runtime/data-layout
issues that the compiler does not diagnose.
