# RobotControlUnit Coding Style & Commenting Guide

This guide defines the conventions used across the SwerveWorks **RobotControlUnit** firmware (inherited from the Rensselaer Motorsport VCU architecture). Follow it for all new headers, source files, and refactors.

## 1. Header Structure & Include Guards
- Use uppercase include guards matching the file name:
  ```c
  #ifndef SWERVEWORKS_<FILENAME>_H
  #define SWERVEWORKS_<FILENAME>_H
  ...
  #endif // SWERVEWORKS_<FILENAME>_H
  ```
- Include order:
  1. `#ifndef TEST_MODE` STM32 HAL includes (only when required by the header)
  2. Standard C headers (`<stdint.h>`, `<stdbool.h>`, `<stdio.h>`, `<string.h>`)
  3. Local parent/utility headers (`"Sensor.h"`, `"../Utils/Constants.h"`, etc.)
- In CubeMX-generated files (`main.c/.h`, `stm32f7xx_*.c/.h`), place all custom code strictly inside `/* USER CODE BEGIN ... */` and `/* USER CODE END ... */` blocks.

## 2. Commenting & Doxygen Conventions
This repository generates API documentation via `Doxyfile`.
- **Every public function in `.h` files** must have a full Doxygen comment block with `@brief`, a `@param <name>` entry for every parameter, and `@return <type>` for every non-void function:
  ```c
  /**
   * @brief Initializes a quadrature encoder sensor with the given parameters.
   *
   * @param enc   Pointer to the QuadEncoderSensor structure to initialize.
   * @param name  Pointer to a string containing the name of the sensor.
   * @param hz    The frequency in Hertz at which the sensor operates.
   * @param timer Hardware timer bound to the encoder.
   * @param child Pointer to the child struct (or NULL if leaf sensor).
   */
  ```
- **Structs, enums, constants, section headers, and inline field notes** use `//` comments rather than untagged `/** ... */` prose blocks.

## 3. Inheritance & Naming Patterns (`Updateable` Hierarchy)
Every component embeds its parent struct as its **first member** and stores `void* child;` for downcast traversal:

- **Sensors (`Core/Inc|Src/Sensors/`):**
  - Embed `Sensor sensor;` first, hardware port/channel/timer field next, and `void* child;` last.
  - Public API naming: `init<Name>Sensor(...)`, `get<Name>Reading(...)` (matching `getDigitalSensorReading` / `getAnalogSensorData`).
  - Concrete leaf sensors (e.g., `Button`, `HallSensor`) live in `Sensors/DigitalSensors/` or `Sensors/AnalogSensors/`, embed `DigitalSensor base;` or `AnalogSensor base;`, and may register a `TelemetrySignal*`.
- **Outputs (`Core/Inc|Src/Outputs/`):**
  - Embed `Output output;` first, followed by hardware channel/port and state.
  - Public API naming: `init<Name>Output(...)`, `write<Name>OutputData(...)` returning `_SUCCESS` or `_FAILURE`.
- **Controllers (`Core/Inc|Src/Systems/Controller/`):**
  - Embed `ControllerSystem base;` first and never override `base.system.updateable.update` (always use `c_defaultUpdate`).
  - Public API naming: `init<Name>(...)` plus `static int update<Name>(ControllerSystem* controller)` registered with `initControllerSystem(...)`.
  - If a controller drives hardware outputs, register the optional `base.writeOutputs` post-validation hook and commit outputs only when `base.state == c_validated` (otherwise force safe neutral).
- **Monitors (`Core/Inc|Src/Systems/Monitor/`):**
  - Embed `MonitorSystem base;` first.
  - Public API naming: `init<Name>(...)` plus a `static int run<Name>(void* self)` returning `_SUCCESS` or `_FAILURE`.

## 4. Hardware vs. `TEST_MODE` Pattern
- Guard STM32 HAL headers and register access with `#ifndef TEST_MODE` / `#ifdef TEST_MODE`.
- Expose shared I/O buffers (`digital_in_buffer`, `digital_out_buffer`, `adc1_buffer`, `encoder_cnt_buffer`, `pwm_out_buffer`) so host SIL tests under `Core/Tests/` can inject inputs and assert outputs natively with `gcc -DTEST_MODE`.

## 5. General Formatting & Naming
- Indentation: 4 spaces (no tabs in new files).
- Return codes: `_SUCCESS` (`0`) and `_FAILURE` (`1`) from `Core/Inc/Utils/Common.h`.
- Naming: `PascalCase` types, `camelCase` functions, `snake_case` struct fields, `UPPER_SNAKE_CASE` constants/macros.
