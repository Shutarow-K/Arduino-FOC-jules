#include "AdaptiveObserverSensor.h"

AdaptiveObserverSensor::AdaptiveObserverSensor(BLDCMotor& motor, float gain)
    : motor(motor), gain(gain), x1(0), x2(0), electrical_angle(0), electrical_speed(0), lpf_speed(0.01), last_update(0),
      gain_p(0.1), gain_i(1.0), gain_error_sum(0) {
}

void AdaptiveObserverSensor::init() {
    last_update = _micros();
}

void AdaptiveObserverSensor::update() {
    long now = _micros();
    float _TS = (now - last_update) * 1e-6f;
    last_update = now;

    // Get motor parameters
    float R = motor.phase_resistance;
    float L = motor.phase_inductance;
    float a_K = expf(-R/L * _TS);

    // Get motor state
    float Ualpha = motor.Ualpha;
    float Ubeta = motor.Ubeta;
    float Ialpha = motor.Ialpha;
    float Ibeta = motor.Ibeta;

    // Observer equations
    float Ialpha_err = Ialpha - (a_K*Ialpha + (1-a_K)/R * (Ualpha - x1));
    float Ibeta_err = Ibeta - (a_K*Ibeta + (1-a_K)/R * (Ubeta - x2));

    x1 = x1 + gain * Ialpha_err;
    x2 = x2 + gain * Ibeta_err;

    // Angle and speed estimation
    electrical_angle = _atan2(x2, x1);
    electrical_speed = lpf_speed(motor.shaft_velocity);

    // Gain adaptation
    float bemf_magnitude = _sqrt(x1*x1 + x2*x2);
    float error = electrical_speed - bemf_magnitude;
    gain_error_sum += error * _TS;
    gain = gain_p * error + gain_i * gain_error_sum;
}

float AdaptiveObserverSensor::getSensorAngle() {
    return electrical_angle;
}

float AdaptiveObserverSensor::getAngle() {
    return electrical_angle / motor.pole_pairs;
}

float AdaptiveObserverSensor::getVelocity() {
    return electrical_speed;
}
