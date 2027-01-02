# RobotControlUnit Architecture Guide

This guide documents the object model, execution flow, and creation patterns of the **RobotControlUnit** firmware (inherited from Rensselaer Motorsport's VCU architecture). Use it alongside [STYLE_GUIDE.md](STYLE_GUIDE.md) whenever adding or refactoring Sensors, Outputs, or Systems.

---

## 1. Core Object Model: `Updateable` Inheritance in C

Every component in the firmware inherits from `Updateable` (`Core/Inc/Utils/Updateable.h`) using **struct embedding** (the parent struct is always the **first member** of the child struct) plus a `void* child` pointer for downcast traversal:

```text
Updateable (name, hz, enabled, update, status, enable, disable, type, child)
├── Sensor (updateable, type, child)
│   ├── AnalogSensor        ──► Leaf analog sensors (e.g. BatteryVoltage, BatteryCurrent)
│   ├── DigitalSensor       ──► Leaf digital sensors (e.g. Button, HallSensor)
│   └── QuadEncoderSensor   ──► Hardware quadrature timers (TIM2, TIM3, TIM4, TIM8)
├── Output (updateable, type)
│   ├── AnalogOutput        ──► DAC buffers (dac1_buffer, dac2_buffer)
│   ├── DigitalOutput       ──► digital_out_buffer + telemetry
│   └── PwmOutput           ──► TIM1 CCR1..4 (500–2500 us @ 100 Hz)
└── System (updateable, type, child)
    ├── ControllerSystem    ──► Control loops (ChassisController, SwerveModule)
    ├── MonitorSystem       ──► Safety supervisors (EstopMonitor, EncoderStallMonitor, CommandTimeoutMonitor)
    ├── CommsSystem         ──► Bus/link managers (CANCommsSystem, future USB CDC)
    └── ExternalSystem      ──► External devices (future Jetson, IMU, PowerModule)
```

### Standard Lifecycle Macros (`Updateable.h`)
- `UPDATE(item_ptr)` → calls `item_ptr->update(item_ptr)`
- `ENABLE(item)` / `DISABLE(item)` / `STATUS(item)` → toggles/reads `enabled`

All `init*` functions chain up to their parent `init*` function (`initSwerveModule` → `initControllerSystem` → `initSystem` → `initUpdateable`).

---

## 2. Sensors (`Core/Inc|Src/Sensors/`)

Sensors abstract hardware inputs behind shared buffers (or `#ifndef TEST_MODE` register reads) so upper layers never touch STM32 HAL directly.

### Structure
1. **Base Sensor** (`Sensor.h`): embeds `Updateable updateable;`, `SensorType type;` (`s_ANALOG`, `s_DIGITAL`, `s_ENCODER`), and `void* child;`.
2. **Category Sensor** (`AnalogSensor`, `DigitalSensor`, `QuadEncoderSensor`):
   - Embeds `Sensor sensor;` as the **first** field.
   - Stores its hardware index (`channel`, `port`, or `timer`) and `void* child;`.
   - Exposes `init<Category>Sensor(...)` and `get<Category>Reading(...)` / `get<Category>Data(...)`.
   - Reads from a global buffer (`adc_samples[]`, `digital_in_buffer[]`, or `encoder_cnt_buffer[]` in `TEST_MODE`) so `TEST_MODE` tests can inject arbitrary sensor values.
3. **Concrete Leaf Sensor** (e.g., `Core/Inc|Src/Sensors/DigitalSensors/Button.h|.c`):
   - Embeds `DigitalSensor base;` (or `AnalogSensor base;`) first.
   - Registers an optional `TelemetrySignal*` in `init<Leaf>()`.
   - Converts raw readings to engineering units and posts telemetry in `get<Leaf>Reading()`.

### How to Create a New Leaf Sensor
```c
// Core/Inc/Sensors/DigitalSensors/HallSensor.h
typedef struct {
    DigitalSensor base;
    TelemetrySignal* telem_state;
} HallSensor;

void initHallSensor(HallSensor* hall, const char* name, int hz, int port);
int getHallSensorReading(HallSensor* hall);
```
```c
// Core/Src/Sensors/DigitalSensors/HallSensor.c
void initHallSensor(HallSensor* hall, const char* name, int hz, int port) {
    initDigitalSensor(&hall->base, name, hz, port, hall);
    hall->telem_state = registerTelemetrySignal(name, TELEMETRY_SENSOR, UNIT_BOOLEAN, 1000 / hz, 0, 1);
}

int getHallSensorReading(HallSensor* hall) {
    int val = getDigitalSensorReading(&hall->base);
    sendTelemetryValue(hall->telem_state, val);
    return val;
}
```

---

## 3. Outputs (`Core/Inc|Src/Outputs/`)

Outputs abstract hardware actuators (`o_ANALOG`, `o_DIGITAL`, `o_PWM`).

### Structure
- Embed `Output output;` as the **first** field, followed by channel/port and state (plus optional `TelemetrySignal*`).
- Initialize to a **safe/neutral state** inside `init<Type>Output(...)` (e.g., `1500 us` neutral for `PwmOutput`).
- Expose `write<Type>OutputData(...)` returning `_SUCCESS` or `_FAILURE`.
- Guard direct STM32 register writes with `#ifndef TEST_MODE` and mirror written values into a buffer (`digital_out_buffer[]`, `pwm_out_buffer[]`) for `TEST_MODE` verification.

### Usage Rule
Only a **validated** `ControllerSystem` (inside its post-validation `writeOutputs` hook) or a **safety fault handler** (forcing safe neutral) should write to an `Output`.

---

## 4. Systems (`Core/Inc|Src/Systems/`)

All Systems embed `System system;` (which embeds `Updateable updateable;`) and fall into four types:

### 4.1 `ControllerSystem` (`Systems/Controller/`)
Controllers compute control laws and **must** pass all attached `MonitorSystem` checks before their outputs are considered valid.

#### Execution Flow (`c_defaultUpdate` in `ControllerSystem.c`)
Concrete controllers **must never override** `base.system.updateable.update`. They always run via `c_defaultUpdate`:

```text
UPDATE(&ctrl.base.system.updateable)
  └─► c_defaultUpdate()
        1. controller->updateController(controller)   // Compute setpoints/duties (NO hardware writes)
        2. controller->state = c_computed
        3. controller->safety(controller)             // Runs every monitor in monitors[]
           ├─ If ANY monitor fails (or num_monitors == 0) ──► returns _FAILURE (state stays c_computed)
           └─ If ALL monitors pass                        ──► state = c_validated
        4. if (controller->writeOutputs != NULL)      // Optional hook, ONLY runs on c_validated
           └─► controller->writeOutputs(controller)   // Commit validated outputs to hardware
```

#### Upstream → Downstream Pull Model (Strict Rule)
- **Upstream controllers NEVER call into downstream controllers.**
  - Example: `ChassisController` computes `out_ang_ref[]` and `out_spd_ref[]` internally and exposes `chassisGetModuleTarget()`, which only returns `_SUCCESS` when `base.state == c_validated && armed && !faulted`.
  - Downstream `SwerveModuleController` holds a `const ChassisController*` pointer and **pulls** its target during its own `updateSwerveModule()` call.
- Every controller is scheduled and executed independently via `UPDATE(&ctrl.base.system.updateable)`.

#### How to Create a New Controller
1. Add its enum to `ControllerType` in `Core/Inc/Systems/ControllerSystem.h`.
2. Embed `ControllerSystem base;` as the first field of the controller struct.
3. Implement `static int update<Name>(ControllerSystem* controller)` (compute only).
4. If the controller drives hardware outputs, implement `static int write<Name>Outputs(ControllerSystem* controller)` and assign `ctrl->base.writeOutputs = write<Name>Outputs;` in `init<Name>()`.
5. Register `update<Name>` via `initControllerSystem(&ctrl->base, name, hz, type, update<Name>, ctrl)`.
6. Attach at least one `MonitorSystem` via `ctrl->base.addMonitor(&ctrl->base, &mon->base)` (note: `c_defaultSafety` intentionally returns `_FAILURE` if `num_monitors == 0`).

---

### 4.2 `MonitorSystem` (`Systems/Monitor/`)
Monitors supervise a `ControllerSystem` and run automatically during `c_defaultSafety()`.

#### Structure & Fault Severities (`MonitorSystem.h`)
- Embed `MonitorSystem base;` as the **first** field, followed by a pointer to the supervised controller and any required sensors/thresholds.
- Register `static int run<Name>(void* self)` via `initMonitorSystem(&mon->base, name, hz, type, fault, run<Name>)`.
- `FaultType` severities: `NONE`, `SYSTEM_ADJUST`, `SYSTEM_DISABLE`, `VEHICLE_SHUTDOWN`.
- Return `_SUCCESS` when healthy. On fault, execute the fail-safe action (e.g., disarm/latch fault and neutralize actuators) and return `_FAILURE` — which prevents `c_defaultUpdate()` from reaching `c_validated` or calling `writeOutputs()`.

---

### 4.3 `CommsSystem` (`Systems/Comms/`)
Comms systems manage communication buses/links (`CAN`, `ETHERNET`, future `USB_CDC`).
- Embed `CommsSystem base;` first and initialize via `initCommsSystem(...)`.
- Follow the subscriber/callback pattern (see `CANCommsSystem`): ISR/DMA enqueues raw bytes/frames, and the periodic `UPDATE()` processes the queue and dispatches to registered handlers.

---

### 4.4 `ExternalSystem` (`Systems/External/`)
External systems model off-board devices (`e_JETSON`, `e_IMU`, `e_POWER_MODULE`).
- Embed `ExternalSystem base;` first and initialize via `initExternalSystem(...)` with both `updateExternal` and `check_heartbeat` callbacks.
- `e_defaultUpdate()` automatically checks `check_heartbeat()` first; if the device has timed out, `updateExternal()` is skipped and `_FAILURE` is returned.

---

## 5. Scheduling, Execution & `TEST_MODE`

- **On STM32 (FreeRTOS):** `TaskExecute()` calls `UPDATE(task->updateable)`. High-rate safety-critical loops (100 Hz swerve control) run in a deterministic 10 ms period (`vTaskDelayUntil`) updating upstream controllers before downstream controllers and refreshing `IWDG` only while healthy.
- **In Host SIL Tests (`-DTEST_MODE`):**
  - Tests define the stub buffers (`digital_in_buffer`, `encoder_cnt_buffer`, `pwm_out_buffer`, etc.) and drive the exact same `init*()`, `addMonitor()`, and `UPDATE()` calls as firmware — zero HAL mocks required inside controllers or monitors.
  - Compile and run with `gcc -DTEST_MODE -Wall -Wextra -ICore/Inc -ICore/Inc/fake_include ... -lm`.

---

## 6. New Component Checklist
- [ ] First struct member is the parent type (`Sensor`, `Output`, `ControllerSystem`, `MonitorSystem`, `CommsSystem`, `ExternalSystem`).
- [ ] No STM32 HAL calls inside Controllers or Monitors (all hardware access goes through Sensors/Outputs guarded by `#ifndef TEST_MODE`).
- [ ] Upstream controllers do not call downstream controllers (pull validated state only).
- [ ] Controllers do not override `updateable.update`; hardware writes happen only in `base.writeOutputs` after `c_validated`.
- [ ] Every `ControllerSystem` has at least one `MonitorSystem` attached.
- [ ] Public functions in `.h` have full Doxygen (`@brief`, `@param`, `@return`) per [STYLE_GUIDE.md](STYLE_GUIDE.md).
- [ ] Covered by a host `TEST_MODE` unit test under `Core/Tests/`.
