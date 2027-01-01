#ifndef SWERVEWORKS_QUADENCODERSENSOR_H
#define SWERVEWORKS_QUADENCODERSENSOR_H

#include "Sensor.h"
#include "../Utils/Constants.h"

#include <stdint.h>

typedef struct {
    Sensor sensor;
    int timer;
    uint32_t last;         // previous raw timer count
    int32_t position;      // total counts since init
    void* child;
} QuadEncoderSensor;

/**
 * @brief Initializes a quadrature encoder sensor with the given parameters.
 *
 * @param quadencodersensor Pointer to the Sensor structure to initialize.
 * @param name   Pointer to a string containing the name of the sensor.
 * @param hz     The frequency in Hertz at which the sensor operates.
 * @param timer  Timer that the sensor is binded to.
 * @param child  Pointer to the child struct.
 */
void initQuadEncSensor(QuadEncoderSensor* enc, const char* name, int hz,
		               int timer, void* child);

/**
 * @brief Gets the reading from the quadrature encoder sensor.
 *
 * @param quadencodersensor Pointer to the Sensor structure to get the reading from.
 * @return int The reading from the digital sensor.
 */
uint16_t getQuadEncSensorReading(QuadEncoderSensor* enc);
#endif // SWERVEWORKS_QUADENCODERSENSOR_H
