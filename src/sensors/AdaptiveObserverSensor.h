#ifndef ADAPTIVE_OBSERVER_H
#define ADAPTIVE_OBSERVER_H

#include "../common/base_classes/Sensor.h"
#include "../common/foc_utils.h"
#include "../common/time_utils.h"
#include "../common/lowpass_filter.h"
#include "BLDCMotor.h"

class AdaptiveObserverSensor : public Sensor {
public:
    /**
     * @param motor BLDCMotor instance
     * @param gain Observer gain
     */
    AdaptiveObserverSensor(BLDCMotor& motor, float gain = 1000.0f);

    /**
     * Initializes the observer
     */
    void init() override;

    /**
     * Updates the observer and estimates the angle and velocity
     */
    void update() override;

public:
    float getAngle() override;
    float getVelocity() override;

private:
    float getSensorAngle() override;

    BLDCMotor& motor;
    float gain;

    // Observer state variables
    float x1; // Estimated alpha-axis back-EMF
    float x2; // Estimated beta-axis back-EMF

    // Estimated electrical angle and speed
    float electrical_angle;
    float electrical_speed;

    // Low pass filter for speed estimation
    LowPassFilter lpf_speed;

    // Timestamp of the last update
    long last_update;

    // PI controller for gain adaptation
    float gain_p;
    float gain_i;
    float gain_error_sum;
};

#endif
