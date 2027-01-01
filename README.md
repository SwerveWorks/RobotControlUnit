# Robot Control Unit
(fork of [RensselaerMotorsport/VehicleControlUnit](https://github.com/RensselaerMotorsport/VehicleControlUnit))

## Overview
Firmware for the **SwerveWorks** differential swerve robot control unit running on an **STM32F767ZI** (`NUCLEO-F767ZI`) under **FreeRTOS**. It drives two independent differential swerve modules with closed-loop discrete LQR control, safety monitors, telemetry, and host-side Software-In-Loop (SIL) testing (`TEST_MODE`).

Built on the RTOS control-unit architecture originally developed by Rensselaer Motorsport for FSAE vehicles, adapted here for robotics control, sensor interfacing, and Jetson Nano communication.

### General Program Structure
The RCU architecture is built around `Updateable` components scheduled under FreeRTOS. Every subsystem inherits the `Updateable` interface (`enable`, `disable`, `update`, `status`), branching into three categories:

- **Sensors:** Hardware/simulated inputs (`AnalogSensor`, `DigitalSensor`, `QuadEncoderSensor`) — wrapped with `#ifndef TEST_MODE` so hardware peripherals can be stubbed out during host-side SIL tests.
- **Outputs:** Hardware/simulated actuators (`DigitalOutput`, `AnalogOutput`, `PwmOutput`) — also `#ifndef TEST_MODE` stubbed for SIL testing.
- **Systems:**
  - **Comms:** Interfaces for communication links (UART, CAN, I2C, and USB CDC for the Nvidia Jetson Nano).
  - **Controllers:** Control algorithms (e.g., differential swerve module LQR controllers, chassis kinematics, pivot homing) that compute actuator targets and must pass safety checks before posting outputs.
  - **Monitors:** Safety supervisors attached to controllers (e.g., encoder stall/wiring fault detection, command timeout, E-stop / arming interlocks). A controller only transitions from `c_computed` to `c_validated` when all of its monitors pass.
  - **External:** Abstractions for external devices (Jetson Nano perception module, IMU, battery power module).

### Hardware Pinout Summary (STM32F767ZI Carrier Board)

| Function | Pins / Peripheral | Notes |
|---|---|---|
| **Module 1 PWM** | `PE11` (`TIM1_CH2`), `PE13` (`TIM1_CH3`) | REV SPARKmini, 100 Hz, 500–2500 µs (1500 µs neutral) |
| **Module 1 Encoders** | `PA6/PA7` (`TIM3`), `PA0/PB3` (`TIM2`) | 4x quadrature, pull-up enabled (JP6 removed on Nucleo) |
| **Module 1 Homing** | `PA3` (`HALL1`) | A3144 Hall sensor, `GPIO_Input` + Pull-Up |
| **Module 2 PWM** | `PE9` (`TIM1_CH1`), `PE14` (`TIM1_CH4`) | REV SPARKmini, 100 Hz, 500–2500 µs (1500 µs neutral) |
| **Module 2 Encoders** | `PD12/PD13` (`TIM4`), `PC6/PC7` (`TIM8`) | 4x quadrature, pull-up enabled |
| **Module 2 Homing** | `PF4` (`HALL2`) | A3144 Hall sensor, `GPIO_Input` + Pull-Up |
| **Battery Monitor** | `PB1` (`ADC1_IN9`), `PC2` (`ADC1_IN12`) | Pixhawk power module (Voltage & Current) |
| **I2C (IMU / Ext)** | `PF1` (`I2C2_SCL`), `PF0` (`I2C2_SDA`) | External pull-ups on carrier board |
| **CAN1** | `PD0` (`CAN1_RX`), `PD1` (`CAN1_TX`) | On-board CAN transceiver |
| **Debug / Bench Serial** | `PD8/PD9` (`USART3`, ST-LINK VCP) | 115200 8N1 |
| **Jetson Nano Link** | `USB_OTG_FS` (`PA11/PA12`) | Planned USB CDC |
| **E-Stop / Status LEDs** | `PC13` (`USER_Btn`), `PB0/PB7/PB14` (`LD1/2/3`) | Hardware stop + Nucleo status LEDs |

### Folder Structure
```
RobotControlUnit/
├── Core/
│   ├── Inc/                  # Header files (mirrors Src/)
│   ├── Src/
│   │   ├── Outputs/          # PWM, Digital, and Analog Outputs
│   │   ├── Scheduler/        # FreeRTOS task scheduling service
│   │   ├── Sensors/          # Quadrature Encoder, Digital, and Analog Inputs
│   │   ├── Systems/          # Control, Safety Monitor, External, & Comm Systems
│   │   └── Utils/            # Updateable, Constants, Telemetry, LUT, Conversions
│   ├── Tests/                # Host-side SIL unit tests (TEST_MODE)
│   └── Makefile              # Host / CLI build & test Makefile
├── Drivers/                  # STM32F7xx CMSIS & HAL drivers
├── Middlewares/              # FreeRTOS
├── Telem/                    # Python telemetry & debug GUI
├── Tools/                    # Helper scripts
├── README.md
└── RobotControlUnit.ioc      # STM32CubeMX configuration file
```

## Software Compilation & SIL Testing (`TEST_MODE`)

### SIL (Software-In-Loop) Testing on Linux / WSL
Hardware-dependent STM32 HAL calls are guarded with `#ifndef TEST_MODE` (with stub headers under `Core/Inc/fake_include/`), allowing controllers, monitors, and sensor/output logic to be compiled and tested natively with `gcc`:

1. Install `gcc` and `make` (on Windows, use WSL: `sudo apt-get update && sudo apt-get install -y build-essential`).
2. Navigate to `Core/`:
   ```bash
   cd RobotControlUnit/Core
   ```
3. Enable `TEST_MODE` and build/run a test:
   ```bash
   export TEST_MODE=1
   make Tests/Utils/LUT.out && ./Tests/Utils/LUT.out
   ```

## Firmware Compilation to Hardware (STM32CubeIDE)

1. Install [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html).
2. Clone the repository:
   ```bash
   git clone https://github.com/SwerveWorks/RobotControlUnit.git
   ```
3. Open STM32CubeIDE and import the project (`File → Open Projects from File System...`).
4. Connect the `NUCLEO-F767ZI` via USB and build/flash in Debug or Run mode.

### Code Generation with `RobotControlUnit.ioc`
Any peripheral or pinout changes made in `RobotControlUnit.ioc` require regenerating code in CubeMX / STM32CubeIDE.

> [!CAUTION]
> CubeMX code generation rewrites `main.c/.h`, `stm32f7xx_*.c/.h`, etc. Always keep custom code inside `/* USER CODE BEGIN ... */` and `/* USER CODE END ... */` blocks. Custom files under `Scheduler/`, `Sensors/`, `Systems/`, `Outputs/`, and `Utils/` are untouched by CubeMX.

## Useful STM32 Documentation
- [STM32F767xx Datasheet](https://sites.ecse.rpi.edu/courses/static/ECSE-4790/_downloads/7f7327136f5c83e037dd8bf9120ce65b/stm32f769xx_Datasheet.pdf): Pinouts, electrical characteristics, and peripheral specs.
- [Reference Manual (RM0410)](https://sites.ecse.rpi.edu/courses/static/ECSE-4790/_downloads/6741063f8f7385e79b0fa1130b398c72/RM0410-stm32f76xxx_Reference_Manual.pdf): Register-level peripheral documentation.
- [Programming Manual (PM0253)](https://sites.ecse.rpi.edu/courses/static/ECSE-4790/_downloads/4e8bb486014bd0f7218a6c050ca04728/PM0253-stm32f7_Programming_Manual.pdf): Cortex-M7 programming model and instruction set.
- [HAL and LL Driver Manual (UM1905)](https://sites.ecse.rpi.edu/courses/static/ECSE-4790/_downloads/9d0bbd399996d3a12e1ccbd9c7b3dfa5/UM1905-stm32f7_HAL_and_LL_Drivers.pdf): STM32F7 HAL/LL API reference.
- [NUCLEO-144 User Manual (UM1974 / MB1137)](https://www.st.com/resource/en/user_manual/um1974-stm32-nucleo144-boards-mb1137-stmicroelectronics.pdf): Nucleo-F767ZI schematics, jumpers (e.g., JP6), and CN7/CN9/CN10 pinouts.
- [FreeRTOS on STM32 Guide](https://embeddedthere.com/getting-started-with-freertos-in-stm32-example-code-included/): Intro to FreeRTOS tasks, queues, and timers on STM32.
