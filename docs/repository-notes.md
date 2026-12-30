# Repository notes: scope, exclusions, and scan

## Scope and provenance

This repository is a cleaned, source-only snapshot of the gantry handling
robot controller project. It contains only that project's firmware sources
and the corresponding hardware/build configuration. Unrelated projects were
not included.

The source snapshot was copied byte-for-byte from the author's working tree
before the `README.md`, `docs/`, and repository metadata were added. No
application source file was reformatted or transcoded during cleanup.

## What is included

- `Core/` — CubeMX-generated startup/application code and configuration.
- `User/` — application tasks, motor CAN driver, servo output, vision UART
  scaffolding, IMU driver, and control/estimation helper libraries.
- `Drivers/STM32H7xx_HAL_Driver/` — the STM32H7 HAL driver `Inc/`, `Src/`, and
  license text.
- `Drivers/CMSIS/` — CMSIS Core headers, the STM32H7 device headers needed by
  this target, the CMSIS-DSP headers, and the prebuilt Keil library
  `arm_cortexM7lfdp_math.lib`, plus the CMSIS license.
- `Middlewares/Third_Party/FreeRTOS/Source/` — FreeRTOS kernel sources,
  CMSIS-RTOS wrapper, ARM_CM4F RVDS port, heap implementation, license, and
  the vendor readme files.
- `MDK-ARM/CtrlBoard-H7_IMU.uvprojx`, the startup assembly file, and the RTE
  component header needed by the Keil target.
- `CtrlBoard-H7_IMU.ioc` and `.mxproject` — CubeMX configuration and
  generated index metadata.

The Keil target itself decides which of these files are compiled. For
example, `User/Algorithm/VMC/VMC_calc.c` and `User/APP/servo.c` are present
in `User/` but are not listed as source files in the `.uvprojx`; the target
does compile other estimator/controller files that are not called by the
visible task flow. This is described in the source-map section of the README.

## What is excluded

The following categories were excluded from the public snapshot:

- Keil build outputs: object files, dependency files, compiler listing/map
  files, `.crf`, `.axf`, `.hex`, `.dep`, `.lnp`, `.htm`, build logs, and the
  generated output directory.
- Per-user Keil UI/debug state: `.uvguix.*` files (names contain local user
  names), `.uvoptx`, J-Link logs and settings, and generated debug
  configuration folders.
- The original scatter file and generated listing files; Keil recreates them
  when building.
- Unused vendor trees and examples: CMSIS components other than the headers
  and math library required by this target, HAL examples, and FreeRTOS files
  outside the selected `Source/` tree.
- Any editor workspace state, OS metadata, or local environment files (none
  were needed for the build).

No build outputs or logs from the verification build appear in the commit.

## Privacy and security scan

The included file set was scanned on 2026-12-30 using pattern checks over all
text files (decoded as UTF-8 or GB18030) and binary pattern checks over the
vendor library. The CubeMX, Keil, `.mxproject`, and RTE metadata files were
also reviewed manually.

**Result: no credentials or project-personal data were found in the
published files.** Specifically:

- No access tokens, API keys, passwords, private keys, SSH keys, or similar
  secrets.
- No email addresses, phone numbers, private IP addresses, or personal
  Windows user paths in the project source or configuration.
- No local absolute paths in `CtrlBoard-H7_IMU.uvprojx`,
  `CtrlBoard-H7_IMU.ioc`, `.mxproject`, or the RTE header. They use relative
  paths, pack identifiers, or upstream documentation URLs only.
- No local user names copied from the removed Keil `.uvguix.*` /
  `.uvoptx` state into the published files.
- No project confidentiality markings. The word “proprietary” / “confidential”
  appears only in STM32 HAL technical comments (for example, describing
  proprietary code readout protection or backup-SRAM security behavior).
- The apparent mobile-number matches in text are arithmetic constants
  (`1.15470053838` in `arm_math.h` and the digits of π in `user_lib.h`), not
  phone numbers.

### Third-party information that is intentionally retained

- Copyright and license headers for STMicroelectronics, Arm Limited, Amazon /
  FreeRTOS, and the other upstream components are retained as required by
  their terms.
- Application files contain attribution headers naming Wang Hongxi and Zhang
  Hongyu, and the PID files carry a `(C) COPYRIGHT 2016 DJI` / author `RM`
  header. These are upstream author credits, not contact information or
  hidden contributor records, and were left unchanged.
- The prebuilt ARM CMSIS-DSP library
  `Drivers/CMSIS/DSP/Lib/ARM/arm_cortexM7lfdp_math.lib` embeds the upstream
  vendor's own build-machine path and username in its compiled debug
  metadata. This is third-party metadata from the ARM/CMSIS prebuilt
  library, not a path from the project author's machine. It is retained
  because the Keil target links that vendor library; it was not feasible to
  remove it safely without replacing or rebuilding the vendor artifact.

## Encoding and line endings

The snapshot contains 24 text files that are not valid UTF-8: 21
GBK/GB2312 application files (including `Core/Src/main.c` and most files
under `User/`) and 3 vendor text files with isolated non-UTF-8 bytes. Their
bytes were preserved exactly. The Keil project and startup files use CRLF.

`.gitattributes` sets `* -text` so Git does not normalise line endings and
does not alter those bytes on commit. GitHub's web code view may show
replacement characters in the Chinese comments of non-UTF-8 files; that is
a display limitation, not a change to the source. The verified Keil build
used the preserved files as-is.

If you edit a GBK/GB2312 file, either keep its original encoding or perform a
deliberate, reviewed conversion of the whole file. Do not mix encodings.

## Verification limits

- **Compilation:** verified with Keil µVision `UV4.exe -b` and ARMCC V5.06
  update 6 (build 750) on this snapshot after hardening: **0 errors, 0
  warnings** (the pre-hardening baseline had 59 warnings). See
  [architecture.md](architecture.md#verification-performed-for-this-publication)
  and the [hardening record](engineering-notes.md#hardening-record).
- **Hardware:** not tested as part of repository publication. Motor
  directions, limits, emergency-stop behavior, current/torque settings,
  CAN physical-layer integrity, and mechanical clearances remain the
  responsibility of anyone bringing the system up.
- **CAN topology/termination:** the physical changes described in
  [engineering-notes.md](engineering-notes.md#field-record-can-troubleshooting-and-termination)
  are the author's field report. The repository lacks a wiring diagram,
  measurements, and test data to independently verify them.
- **Vision integration:** the UART protocol scaffolding is present, but its
  invocation and main parser are still commented out in this snapshot. The
  hardened side/final-place stages hold or skip instead of commanding axes
  when target mapping data is missing; this is a fail-safe guard, not a
  vision implementation.
- **Source task list:** a few files under `User/` are not part of the Keil
  target. The stale `../User/Algorithm/filter` include path present before
  hardening was removed from the Keil project.

## License state

No project-level open-source license has been added. The application code is
published for portfolio/technical showcase and remains the property of its
original author(s). Third-party components follow their respective terms;
see [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md) and the bundled
license files.
