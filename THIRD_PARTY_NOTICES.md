# Third-party notices

This repository does **not** add a project-level open-source license. The
application code is published for portfolio and technical showcase; it
remains the property of its original author(s). See the “License and
attribution” section of [README.md](README.md#license-and-attribution).

The snapshot includes third-party code and tools from several upstream
projects. Their copyright notices and license files were retained.

## Bundled components

| Component | Location in this repository | Notice |
| --- | --- | --- |
| STM32CubeH7 HAL driver | `Drivers/STM32H7xx_HAL_Driver/` | Copyright STMicroelectronics. The bundled `LICENSE.txt` states that the BSD-3-Clause license applies where package-level terms do not. Per-file headers are retained. |
| STM32CubeMX-generated Core code, startup, and RTE metadata | `Core/`, `MDK-ARM/startup_stm32h723xx.s`, `MDK-ARM/RTE/` | Generated for this project with STM32CubeMX / STM32Cube firmware; STMicroelectronics copyright headers and license references are retained. |
| CMSIS Core, CMSIS device headers, and CMSIS-DSP headers/library | `Drivers/CMSIS/` | Copyright Arm Limited and/or STMicroelectronics. The top-level CMSIS `LICENSE.txt` is Apache License 2.0. The STM32H7 device `LICENSE.txt` states Apache-2.0 applies where package terms do not. Per-file notices are retained. |
| ARM Cortex-M7 math library (`arm_cortexM7lfdp_math.lib`) | `Drivers/CMSIS/DSP/Lib/ARM/` | Prebuilt library distributed with CMSIS; copyright Arm Limited. The library binary contains upstream compiler debug metadata, including an upstream build path. See `Drivers/CMSIS/LICENSE.txt` and the embedded vendor notices. |
| FreeRTOS kernel, CMSIS-RTOS wrapper, and heap/port sources | `Middlewares/Third_Party/FreeRTOS/Source/` | FreeRTOS is distributed under the MIT license in `Middlewares/Third_Party/FreeRTOS/Source/LICENSE`. ST adaptation notes in `st_readme.txt` state that ST portions are under BSD-3-Clause; see that file for the full notice. |
| PID implementation | `User/Algorithm/PID/pid.c`, `pid.h` | File header carries `(C) COPYRIGHT 2016 DJI` and an author entry `RM`; retained as found. No additional license is asserted here. |
| Control/utility files attributed to upstream authors | `User/Lib/`, `User/Bsp/bsp_dwt.*`, `User/Bsp/bsp_PWM.*`, `User/Algorithm/EKF/`, `User/Algorithm/kalman/`, `User/Controller/` | File headers credit Wang Hongxi (and Zhang Hongyu for fuzzy PID in the controller files). They are retained as attribution headers. No project-level license is added for these files. |
| BMI088 driver and middleware | `User/Devices/BMI088/` | Copyright/attribution fields are retained as found in the source; no new license is asserted here. |

## Application-carried attribution headers

The application source includes attribution and/or copyright headers for
Wang Hongxi, Zhang Hongyu, DJI (`(C) COPYRIGHT 2016 DJI`), and `RM` in the
files listed above. These headers are part of the source snapshot and were
not removed. They identify upstream code credits or pseudonymous author
fields; they are not contact details. If you intend to reuse a component
outside this repository, check the upstream project's own terms rather than
assuming that this repository grants a license.

## No project-level license

There is deliberately no root `LICENSE` file for the project code. Nothing in
this repository should be interpreted as granting an open-source license for
the application code that was written for this project. Third-party
components remain governed by their own notices and license files.
