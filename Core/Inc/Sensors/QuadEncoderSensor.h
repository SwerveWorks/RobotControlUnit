#ifndef SWERVEWORKS_QUADENCODERSENSOR_H
#define SWERVEWORKS_QUADENCODERSENSOR_H

#include <stdint.h>

#include "Sensor.h"
#include "../Utils/Constants.h"
#include "../Utils/Telemetry.h"

// Hardware quadrature encoder timers configured on the STM32F767ZI carrier board.
// All timers use ARR = 65535 for uniform 16-bit rollover arithmetic.
typedef enum {
    ENC_TIM2 = 0, // PA0 / PB3   (Encoder 3, Module 1)
    ENC_TIM3 = 1, // PA6 / PA7   (Encoder 1, Module 1)
    ENC_TIM4 = 2, // PD12 / PD13 (Encoder 2, Module 2)
    ENC_TIM8 = 3, // PC6 / PC7   (Encoder 4, Module 2)
} EncoderTimer;

typedef struct {
    Sensor sensor;
    EncoderTimer timer;  // Hardware timer bound to this encoder
    uint16_t last;       // Previous raw 16-bit timer count
    int32_t position;    // Accumulated signed counts since init/reset
    int16_t last_delta;  // Most recent signed delta read
    TelemetrySignal* telem_pos; // Telemetry signal for cumulative encoder counts
    void* child;         // Pointer to the child struct
} QuadEncoderSensor;

#ifdef TEST_MODE
// Simulated raw 16-bit timer counter values for host SIL unit tests
extern uint16_t encoder_cnt_buffer[NUM_ENCODERS];
#endif

/**
 * @brief Initializes a quadrature encoder sensor with the given parameters.
 *
 * @param enc   Pointer to the QuadEncoderSensor structure to initialize.
 * @param name  Pointer to a string containing the name of the sensor.
 * @param hz    The frequency in Hertz at which the sensor operates.
 * @param timer Hardware timer bound to the encoder (per EncoderTimer).
 * @param child Pointer to the child struct (or NULL if leaf sensor).
 */
void initQuadEncoderSensor(QuadEncoderSensor* enc, const char* name, int hz,
                           EncoderTimer timer, void* child);

/**
 * @brief Gets the signed 16-bit count delta since the previous reading and
 *        updates the accumulated position.
 *
 * @param enc Pointer to the QuadEncoderSensor structure to read.
 * @return int16_t Signed quadrature count delta since the last call.
 */
int16_t getQuadEncoderReading(QuadEncoderSensor* enc);

/**
 * @brief Resets accumulated position to 0 and syncs last count to the timer.
 *
 * @param enc Pointer to the QuadEncoderSensor structure to reset.
 */
void resetQuadEncoderPosition(QuadEncoderSensor* enc);

#endif // SWERVEWORKS_QUADENCODERSENSOR_H
