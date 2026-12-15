#include "main.h"
#include "lemlib/api.hpp"

// Test robot LemLib drivetrain.
// Port 1 is the radio and port 2 is the claw; neither is a drive motor.
// Drive map: left front 19, right front 18, left back 12, right back 17,
// left middle 20 (5.5 W), right middle 11 (5.5 W).

// Keep all four 11 W outer motors at the same polarity; reverse only the two 5.5 W middle motors.
// Left side: back 12, middle 20, front 19.
pros::MotorGroup leftMotors({12, -20, 19}, pros::MotorGears::blue);
// Right side: middle 11, back 17, front 18.
pros::MotorGroup rightMotors({-11, 17, 18}, pros::MotorGears::blue);

constexpr float kTrackWidthInches = 11.0;
constexpr float kWheelDiameterInches = 2.75;
constexpr float kDriveRpm = 600.0;

lemlib::Drivetrain drivetrain(
    &leftMotors,
    &rightMotors,
    kTrackWidthInches,
    kWheelDiameterInches,
    kDriveRpm,
    2 // starting horizontal-drift value for an omni-wheel drivetrain
);

// No IMU or tracking-wheel ports were provided. This file is set up for
// driver control; autonomous odometry will need sensors configured first.
lemlib::OdomSensors odomSensors(nullptr, nullptr, nullptr, nullptr, nullptr);
lemlib::ControllerSettings lateralController(10, 0, 3, 3, 1, 100, 3, 500, 20);
lemlib::ControllerSettings angularController(2, 0, 10, 3, 1, 100, 3, 500, 0);

lemlib::Chassis chassis(drivetrain, lateralController, angularController, odomSensors);
pros::Controller controller(pros::E_CONTROLLER_MASTER);

void initialize() {}
void disabled() {}
void competition_initialize() {}

void autonomous() {
    // No autonomous routine is configured for this driver-control setup.
    pros::delay(20);
}

void opcontrol() {
    while (true) {
        const int throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        const int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(turn, throttle, false, 0.65);
        pros::delay(20);
    }
}
