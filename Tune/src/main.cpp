#include "main.h"
#include "lemlib/api.hpp"
#include <cmath>
#include <cstdio>

#define FRONT_LEFT_DRIVETRAIN_MOTOR_NUM 20
#define MIDDLE_LEFT_DRIVETRAIN_MOTOR_NUM 18
#define BACK_LEFT_DRIVETRAIN_MOTOR_NUM 19

#define FRONT_RIGHT_DRIVETRAIN_MOTOR_NUM 11
#define MIDDLE_RIGHT_DRIVETRAIN_MOTOR_NUM 13
#define BACK_RIGHT_DRIVETRAIN_MOTOR_NUM 12

#define CASCADE_LEFT_MOTOR_NUM 17
#define CASCADE_RIGHT_MOTOR_NUM 15

#define CLAW_MOTOR_NUM 3
#define TOGGLE_MOTOR_NUM 1

// Uncomment and assign smart port numbers once sensors are wired (negate rotation port if reversed).
// Note: Ports 1, 3, 11, 12, 13, 15, 17, 18, 19, 20 are already used by motors above.
// #define IMU_NUM 4
// #define ODOM_X_NUM 5
// #define ODOM_Y_NUM 6

constexpr float ODOM_WHEEL_DIAMETER = lemlib::Omniwheel::NEW_2;
constexpr float ODOM_X_OFFSET = 0.0f; // Horizontal tracking wheel offset (in) -- measure on robot
constexpr float ODOM_Y_OFFSET = 0.0f; // Vertical tracking wheel offset (in) -- measure on robot

pros::MotorGroup left_drive({FRONT_LEFT_DRIVETRAIN_MOTOR_NUM, MIDDLE_LEFT_DRIVETRAIN_MOTOR_NUM, BACK_LEFT_DRIVETRAIN_MOTOR_NUM});
pros::MotorGroup right_drive({FRONT_RIGHT_DRIVETRAIN_MOTOR_NUM, MIDDLE_RIGHT_DRIVETRAIN_MOTOR_NUM, BACK_RIGHT_DRIVETRAIN_MOTOR_NUM});

pros::Motor toggle(TOGGLE_MOTOR_NUM);
pros::Motor claw(CLAW_MOTOR_NUM);
pros::MotorGroup cascade({CASCADE_LEFT_MOTOR_NUM, CASCADE_RIGHT_MOTOR_NUM});

#ifdef IMU_NUM
pros::Imu imu(IMU_NUM);
pros::Imu* imu_ptr = &imu;
#else
pros::Imu* imu_ptr = nullptr;
#endif

#ifdef ODOM_X_NUM
pros::Rotation odom_x(ODOM_X_NUM);
lemlib::TrackingWheel horizontal_tracking(&odom_x, ODOM_WHEEL_DIAMETER, ODOM_X_OFFSET);
lemlib::TrackingWheel* horizontal_tracking_ptr = &horizontal_tracking;
#else
lemlib::TrackingWheel* horizontal_tracking_ptr = nullptr;
#endif

#ifdef ODOM_Y_NUM
pros::Rotation odom_y(ODOM_Y_NUM);
lemlib::TrackingWheel vertical_tracking(&odom_y, ODOM_WHEEL_DIAMETER, ODOM_Y_OFFSET);
lemlib::TrackingWheel* vertical_tracking_ptr = &vertical_tracking;
#else
lemlib::TrackingWheel* vertical_tracking_ptr = nullptr;
#endif

lemlib::OdomSensors sensors(
    vertical_tracking_ptr,
    nullptr,
    horizontal_tracking_ptr,
    nullptr,
    imu_ptr
);

// done
lemlib::ControllerSettings lateral_controller(9, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              15, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

lemlib::ControllerSettings angular_controller(2, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10, // derivative gain (kD)
                                              0, // anti windup
                                              0, // small error range, in inches
                                              0, // small error range timeout, in milliseconds
                                              0, // large error range, in inches
                                              0, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

lemlib::Drivetrain drivetrain(&left_drive,
                            &right_drive,
                            10,
                            lemlib::Omniwheel::NEW_4,
                            600,
                            2
);

lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors // odometry sensors
);

static const char* sensor_mode_label() {
    const bool has_imu = (imu_ptr != nullptr);
    const bool has_pod = (horizontal_tracking_ptr != nullptr) || (vertical_tracking_ptr != nullptr);
    if (has_imu && has_pod) return "Sensors: IMU/Pods";
    if (has_imu) return "Sensors: IMU + Drive";
    if (has_pod) return "Sensors: Odom Pods";
    return "Sensors: Drive Encoders";
}

void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    // print position to brain screen
    static pros::Task screen_task([]() {
        char buf[48];
        while (true) {
            const lemlib::Pose pose = chassis.getPose();
            if (std::isfinite(pose.x)) {
                std::snprintf(buf, sizeof(buf), "X: %.2f in", pose.x);
            } else {
                std::snprintf(buf, sizeof(buf), "X: ERR");
            }
            pros::lcd::set_text(0, buf);

            if (std::isfinite(pose.y)) {
                std::snprintf(buf, sizeof(buf), "Y: %.2f in", pose.y);
            } else {
                std::snprintf(buf, sizeof(buf), "Y: ERR");
            }
            pros::lcd::set_text(1, buf);

            if (std::isfinite(pose.theta)) {
                std::snprintf(buf, sizeof(buf), "Theta: %.2f deg", pose.theta);
            } else {
                std::snprintf(buf, sizeof(buf), "Theta: ERR");
            }
            pros::lcd::set_text(2, buf);

            pros::lcd::set_text(3, sensor_mode_label());
            // delay to save resources
            pros::delay(20);
        }
    });
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {
    // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 4000);
}
