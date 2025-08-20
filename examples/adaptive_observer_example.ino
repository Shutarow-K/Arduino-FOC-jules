#include <SimpleFOC.h>
#include "sensors/AdaptiveObserverSensor.h"

// BLDCMotor instance
BLDCMotor motor = BLDCMotor(11);
// BLDCDriver3PWM instance
BLDCDriver3PWM driver = BLDCDriver3PWM(9, 10, 11, 8);

// AdaptiveObserverSensor instance
AdaptiveObserverSensor sensor = AdaptiveObserverSensor(motor);

void setup() {
  // driver config
  // power supply voltage [V]
  driver.voltage_power_supply = 12;
  driver.init();
  motor.linkDriver(&driver);

  // link the motor to the sensor
  motor.linkSensor(&sensor);

  // controller configuration
  motor.controller = MotionControlType::velocity_openloop;

  // init motor hardware
  motor.init();

  motor.initFOC();

  Serial.begin(115200);
  Serial.println("Motor ready!");
  _delay(1000);
}

void loop() {
  motor.move();

  // after 2 seconds, switch to closed-loop control
  if (millis() > 2000 && motor.controller == MotionControlType::velocity_openloop) {
    Serial.println("Switching to closed-loop control");
    motor.controller = MotionControlType::torque;
    motor.target = 0.5; // set target torque to 0.5 Nm
  }
}
