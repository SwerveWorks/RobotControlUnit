#include "../../Inc/Sensors/QuadEncoderSensor.h"

void initQuadEncoderSensor(QuadEncoderSensor* enc, const char* name, int hz,
                       int port, void* child) {
    initSensor(&enc->sensor, name, hz, s_ENCODER, enc);
    digitalSensor->port = port;
    digitalSensor->child = child;
}

int16_t getQuadEncSensorReading(QuadEncoderSensor* enc) {
    uint16_t now = timerFor(enc->port)->CNT;
    int16_t d = now - enc->last;
    enc->last = now;
    enc->position += d;
    return d;
}
