#pragma once

namespace odom_gui {

struct OdomSnapshot {
    float x = 0.0f;
    float y = 0.0f;
    float theta = 0.0f;

    float raw_x = 0.0f;
    float raw_y = 0.0f;
    float raw_imu = 0.0f;
    float left_drive_in = 0.0f;
    float right_drive_in = 0.0f;
    int battery_pct = -1;

    bool has_imu = false;
    bool has_odom_x = false;
    bool has_odom_y = false;
    bool calibrating = false;
    bool sensor_error = false;
};

struct Callbacks {
    void (*on_zero_pose)() = nullptr;
    void (*on_recalibrate)() = nullptr;
};

// Registers UI creation on LVGL's disp_daemon timer thread (safe under LV_USE_OS == LV_OS_NONE).
void start(const Callbacks& callbacks);

// Thread-safe telemetry update from any PROS task.
void publish(const OdomSnapshot& snapshot);

// Request clearing the trail on the next UI refresh tick (thread-safe).
void request_clear_trail();

} // namespace odom_gui
