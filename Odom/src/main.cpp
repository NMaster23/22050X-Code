#include "main.h"
#include "lemlib/api.hpp"
#include "odom_gui.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>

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
constexpr float DRIVE_WHEEL_CIRCUMFERENCE = static_cast<float>(M_PI) * lemlib::Omniwheel::NEW_4;
constexpr float ODOM_WHEEL_CIRCUMFERENCE = static_cast<float>(M_PI) * ODOM_WHEEL_DIAMETER;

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

lemlib::ControllerSettings lat_controller(10,
                                          0,
                                          3,
                                          3,
                                          1,
                                          100,
                                          3,
                                          500,
                                          20
);

lemlib::ControllerSettings angular_controller(2,
                                              0,
                                              10,
                                              3,
                                              1,
                                              100,
                                              3,
                                              500,
                                              0
);

lemlib::Drivetrain drivetrain(&left_drive,
                            &right_drive,
                            10,
                            lemlib::Omniwheel::NEW_4,
                            600,
                            2
);

lemlib::Chassis chassis(drivetrain,
                        lat_controller,
                        angular_controller,
                        sensors
);

namespace {

std::atomic<bool> g_zero_requested{false};
std::atomic<bool> g_recal_requested{false};

struct RawZeroOffsets {
    float raw_x = 0.0f;
    float raw_y = 0.0f;
    float raw_imu = 0.0f;
    float left_drive_in = 0.0f;
    float right_drive_in = 0.0f;
};

RawZeroOffsets g_zero_offsets{};

void on_zero_pose() {
    g_zero_requested.store(true);
}

void on_recalibrate() {
    g_recal_requested.store(true);
}

float read_drive_inches(const pros::MotorGroup& mg) {
    const double pos = mg.get_position();
    if (!std::isfinite(pos)) {
        return NAN;
    }

    const pros::MotorUnits units = mg.get_encoder_units();
    double rotations = 0.0;
    switch (units) {
        case pros::MotorUnits::degrees:
            rotations = pos / 360.0;
            break;
        case pros::MotorUnits::rotations:
            rotations = pos;
            break;
        case pros::MotorUnits::counts: {
            const pros::MotorGears gear = mg.get_gearing();
            double ticks_per_rev = 900.0;
            if (gear == pros::MotorGears::blue) {
                ticks_per_rev = 300.0;
            } else if (gear == pros::MotorGears::red) {
                ticks_per_rev = 1800.0;
            } else if (gear == pros::MotorGears::green) {
                ticks_per_rev = 900.0;
            } else {
                return NAN;
            }
            rotations = pos / ticks_per_rev;
            break;
        }
        case pros::MotorUnits::invalid:
        default:
            return NAN;
    }
    return static_cast<float>(rotations) * DRIVE_WHEEL_CIRCUMFERENCE;
}

float read_raw_odom_x_in() {
#ifdef ODOM_X_NUM
    const int32_t centideg = odom_x.get_position();
    if (centideg == PROS_ERR) {
        return NAN;
    }
    return (static_cast<float>(centideg) / 36000.0f) * ODOM_WHEEL_CIRCUMFERENCE;
#else
    return 0.0f;
#endif
}

float read_raw_odom_y_in() {
#ifdef ODOM_Y_NUM
    const int32_t centideg = odom_y.get_position();
    if (centideg == PROS_ERR) {
        return NAN;
    }
    return (static_cast<float>(centideg) / 36000.0f) * ODOM_WHEEL_CIRCUMFERENCE;
#else
    return 0.0f;
#endif
}

float read_raw_imu_deg() {
#ifdef IMU_NUM
    const double heading = imu.get_heading();
    if (!std::isfinite(heading)) {
        return NAN;
    }
    return static_cast<float>(heading);
#else
    return 0.0f;
#endif
}

void capture_zero_offsets() {
    const float rx = read_raw_odom_x_in();
    const float ry = read_raw_odom_y_in();
    const float ri = read_raw_imu_deg();
    const float ld = read_drive_inches(left_drive);
    const float rd = read_drive_inches(right_drive);

    g_zero_offsets.raw_x = std::isfinite(rx) ? rx : 0.0f;
    g_zero_offsets.raw_y = std::isfinite(ry) ? ry : 0.0f;
    g_zero_offsets.raw_imu = std::isfinite(ri) ? ri : 0.0f;
    g_zero_offsets.left_drive_in = std::isfinite(ld) ? ld : 0.0f;
    g_zero_offsets.right_drive_in = std::isfinite(rd) ? rd : 0.0f;
}

odom_gui::OdomSnapshot build_snapshot(bool calibrating) {
    odom_gui::OdomSnapshot snap{};
    snap.calibrating = calibrating;
    snap.has_imu = (imu_ptr != nullptr);
    snap.has_odom_x = (horizontal_tracking_ptr != nullptr);
    snap.has_odom_y = (vertical_tracking_ptr != nullptr);

    const lemlib::Pose pose = chassis.getPose();
    snap.x = pose.x;
    snap.y = pose.y;
    snap.theta = pose.theta;

    const float rx = read_raw_odom_x_in();
    const float ry = read_raw_odom_y_in();
    const float ri = read_raw_imu_deg();
    const float ld = read_drive_inches(left_drive);
    const float rd = read_drive_inches(right_drive);

    snap.raw_x = std::isfinite(rx) ? (rx - g_zero_offsets.raw_x) : NAN;
    snap.raw_y = std::isfinite(ry) ? (ry - g_zero_offsets.raw_y) : NAN;
    snap.raw_imu = std::isfinite(ri) ? ri : NAN;
    snap.left_drive_in = std::isfinite(ld) ? (ld - g_zero_offsets.left_drive_in) : NAN;
    snap.right_drive_in = std::isfinite(rd) ? (rd - g_zero_offsets.right_drive_in) : NAN;

    const double cap = pros::battery::get_capacity();
    snap.battery_pct = std::isfinite(cap) ? static_cast<int>(std::lround(cap)) : -1;

    snap.sensor_error = !std::isfinite(snap.x) || !std::isfinite(snap.y) || !std::isfinite(snap.theta);
    return snap;
}

void telemetry_loop() {
    while (true) {
        if (g_recal_requested.exchange(false)) {
            g_zero_requested.store(false);
            odom_gui::OdomSnapshot cal_snap = build_snapshot(true);
            odom_gui::publish(cal_snap);
            chassis.calibrate();
            chassis.setPose(0, 0, 0);
            capture_zero_offsets();
            odom_gui::request_clear_trail();
        } else if (g_zero_requested.exchange(false)) {
            chassis.setPose(0, 0, 0);
            capture_zero_offsets();
        }

        odom_gui::publish(build_snapshot(false));
        pros::delay(20);
    }
}

} // namespace

void initialize() {
    odom_gui::start({on_zero_pose, on_recalibrate});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    odom_gui::OdomSnapshot initial{};
    initial.calibrating = true;
    initial.has_imu = (imu_ptr != nullptr);
    initial.has_odom_x = (horizontal_tracking_ptr != nullptr);
    initial.has_odom_y = (vertical_tracking_ptr != nullptr);
    odom_gui::publish(initial);

    chassis.calibrate();
    chassis.setPose(0, 0, 0);
    capture_zero_offsets();
    odom_gui::publish(build_snapshot(false));

    static pros::Task telemetry_task(telemetry_loop, "odom_telemetry");
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {
    // Non-actuating: roll robot by hand to verify odometry and live GUI.
    while (true) {
        pros::delay(50);
    }
}
