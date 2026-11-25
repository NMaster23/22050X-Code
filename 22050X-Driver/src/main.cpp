#include "main.h"
#include <cmath>
#include <algorithm>
#include "lemlib/api.hpp"
#include <thread>
#include <chrono>
#include <cstdio>

const int MOTOR_LEFT_FRONT_PORT = 20;
const int MOTOR_LEFT_BACK_PORT = -10;
const int MOTOR_RIGHT_FRONT_PORT = -7;
const int MOTOR_RIGHT_BACK_PORT = 9;
const int MOTOR_CASCADE_LEFT_PORT = 1;
const int MOTOR_CASCADE_RIGHT_PORT = -2;
const double CASCADE_MAX_ROTATIONS = 10.0;
const double MIN_DRIVE_SCALE = 0.25;

// VEX Override Pin/Cup: 6.5 in height. 1.25x = 8.125 inches (~3.0 motor rotations)
const double OVERRIDE_PIN_CUP_HEIGHT_INCHES = 6.5;
const double CASCADE_INCHES_PER_ROTATION = 2.7;
const double CASCADE_UP_TARGET_ROTATIONS = (1.25 * OVERRIDE_PIN_CUP_HEIGHT_INCHES) / CASCADE_INCHES_PER_ROTATION; // ~3.0 rotations

const double END_EFFECTOR_GEAR_RATIO = 3.0;    // 3:1 ratio (sensor rotates 3x per 1x mechanism)
const double END_EFFECTOR_UP_TARGET = 75.0;     // Target raised position in degrees (adjust as desired: e.g. 70, 75, 90)
const double END_EFFECTOR_DOWN_TARGET = 0.0;   // Physical 0 deg dropped / rest position
const int MOTOR_INTAKE_PORT = 19;

const int END_EFFECTOR_ROT_PORT = 18;
const int END_EFFECTOR_ROT_SENSE_PORT = 13;
const int END_EFFECTOR_PORT = 14;

const int IMU_PORT = 12;

const int ODOM_X_PORT = 3;
const int ODOM_Y_PORT = 17;

bool rotating_macro = false;

pros::Motor left_front(MOTOR_LEFT_FRONT_PORT);
pros::Motor left_back(MOTOR_LEFT_BACK_PORT);
pros::Motor right_front(MOTOR_RIGHT_FRONT_PORT);
pros::Motor right_back(MOTOR_RIGHT_BACK_PORT);

pros::Motor cascade_left(MOTOR_CASCADE_LEFT_PORT);
pros::Motor cascade_right(MOTOR_CASCADE_RIGHT_PORT);

pros::Motor end_effector_rot(END_EFFECTOR_ROT_PORT);
pros::Rotation end_effector_rot_sense(END_EFFECTOR_ROT_SENSE_PORT);
pros::Motor intake(MOTOR_INTAKE_PORT);
pros::Motor end_effector(END_EFFECTOR_PORT);

pros::MotorGroup left_drive({MOTOR_LEFT_FRONT_PORT, MOTOR_LEFT_BACK_PORT});
pros::MotorGroup right_drive({MOTOR_RIGHT_FRONT_PORT, MOTOR_RIGHT_BACK_PORT});
pros::MotorGroup cascade({MOTOR_CASCADE_LEFT_PORT, MOTOR_CASCADE_RIGHT_PORT});
pros::Imu imu(IMU_PORT);

pros::Rotation odom_x(ODOM_X_PORT);
pros::Rotation odom_y(ODOM_Y_PORT);

lemlib::TrackingWheel horizontal_tracking(&odom_x, lemlib::Omniwheel::NEW_2, 0);
lemlib::TrackingWheel vertical_tracking(&odom_y, lemlib::Omniwheel::NEW_2, 0);

lemlib::OdomSensors sensors(&vertical_tracking,
	nullptr,
	&horizontal_tracking,
	nullptr,
	&imu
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


double get_end_effector_degrees() {
	int32_t pos = end_effector_rot_sense.get_position();
	if (pos == PROS_ERR) {
		return -end_effector_rot.get_position() / END_EFFECTOR_GEAR_RATIO;
	}
	// Sensor rotates negatively when arm moves up; invert so UP is positive degrees
	return (-pos / 100.0) / END_EFFECTOR_GEAR_RATIO;
}

void end_effector_control(float degrees, uint32_t timeout_ms = 3000) {
	bool finished = false;
	rotating_macro = true;
	uint32_t start_time = pros::millis();
	double prev_err = degrees - get_end_effector_degrees();
	while (!finished && (pros::millis() - start_time < timeout_ms)) {
		double current = get_end_effector_degrees();
		double error = degrees - current;
		double derivative = error - prev_err;
		prev_err = error;

		if (std::abs(error) <= 1.0) {
			finished = true;
			end_effector_rot.brake();
		} else {
			double kP = 200.0;
			double kD = 50.0;
			// Negative voltage moves UP (-100 velocity), positive voltage moves DOWN (+100 velocity)
			double voltage = -(error * kP + derivative * kD);
			if (voltage > 9500.0) voltage = 9500.0;
			if (voltage < -9500.0) voltage = -9500.0;
			if (std::abs(voltage) < 2000.0 && std::abs(error) > 1.0) {
				voltage = (error > 0) ? -2000.0 : 2000.0;
			}
			end_effector_rot.move_voltage((int)voltage);
		}
		pros::delay(10);
	}
	end_effector_rot.brake();
	rotating_macro = false;
}

void cascade_control(float to_pos) {
	bool finished = false;
	while (!finished) {
		float current = cascade.get_position();
		if (std::abs(current - to_pos) <= 3.0f) {
			finished = true;
			cascade.brake();
		} else if (current < to_pos) {
			cascade.move_voltage(12000);
		} else {
			cascade.move_voltage(-12000);
		};
		pros::delay(10);
	}
}

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */

void on_center_button() {
	
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	chassis.calibrate();
	end_effector.set_brake_mode(MOTOR_BRAKE_HOLD);
	end_effector.move(0);
	left_drive.move(0);
	right_drive.move(0);
	cascade_left.set_brake_mode(MOTOR_BRAKE_HOLD);
	cascade_right.set_brake_mode(MOTOR_BRAKE_HOLD);
	cascade.set_brake_mode(MOTOR_BRAKE_HOLD);
	cascade.set_encoder_units_all(pros::MotorUnits::rotations);
	cascade.tare_position_all();
	cascade.brake();
	end_effector_rot.set_brake_mode(MOTOR_BRAKE_HOLD);
	end_effector_rot.tare_position();
	end_effector_rot_sense.reset_position();
	end_effector_rot.move(0);
	intake.move_voltage(0);
    odom_x.set_position(0);
    odom_y.set_position(0);
    end_effector_rot_sense.set_position(0);
	chassis.calibrate();
	pros::delay(200);
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {

}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void run_autonomous_sequence() {
    cascade.set_brake_mode_all(MOTOR_BRAKE_HOLD);
    cascade.set_encoder_units_all(pros::MotorUnits::degrees);
    cascade.tare_position_all();
    end_effector_rot.set_brake_mode(MOTOR_BRAKE_HOLD);
    end_effector.move_velocity(-600);
    chassis.setPose(0, 0, 0);
    static bool pose_display_task_started = false;
    if (!pose_display_task_started) {
        pros::Task([]() {
            while (true) {
                const auto pose = chassis.getPose();
                char x_text[32];
                char y_text[32];
                char heading_text[32];
                std::snprintf(x_text, sizeof(x_text), "X: %.2f", pose.x);
                std::snprintf(y_text, sizeof(y_text), "Y: %.2f", pose.y);
                std::snprintf(heading_text, sizeof(heading_text), "Heading: %.2f", pose.theta);
                pros::lcd::set_text(1, x_text);
                pros::lcd::set_text(2, y_text);
                pros::lcd::set_text(3, heading_text);
                pros::delay(500);
            }
        });
        pose_display_task_started = true;
    }
    chassis.moveToPoint(0, -12, 750, {.forwards = false, .maxSpeed = 105});
    chassis.moveToPoint(0, 2, 750);
    chassis.moveToPoint(0, -12, 750, {.forwards = false, .maxSpeed = 105});
    pros::Task([]() {
        end_effector_control(70);
    });
    end_effector_rot.brake();
    chassis.moveToPoint(0, 2, 750);
    chassis.turnToHeading(85, 450);
    chassis.moveToPoint(-35, -22, 1200, {.forwards = false, .maxSpeed = 89});
    chassis.waitUntilDone();
    end_effector.move_velocity(600);
    pros::delay(500);
    pros::Task([]() {
        end_effector_control(90);
    });
    chassis.moveToPose(41, -20, 90, 1000);
    chassis.waitUntilDone();
    chassis.turnToHeading(57, 1200);
    chassis.waitUntilDone();
    end_effector.move_velocity(-600);

    const lemlib::Pose current_pose = chassis.getPose();
    const float heading_radians = lemlib::degToRad(current_pose.theta);
    const float reverse_target_x = current_pose.x - 29.8f * std::sin(heading_radians);
    const float reverse_target_y = current_pose.y - 29.8f * std::cos(heading_radians);
    chassis.moveToPose(reverse_target_x, reverse_target_y, current_pose.theta, 1200,
                       {.forwards = false, .lead = 0.3});
    chassis.waitUntilDone();
    pros::delay(100);
    end_effector_control(37, 700);
    pros::Task cascade_task([]() {
        constexpr double cascade_move_degrees = 340.0;
        const double cascade_start_position = cascade.get_position();
        const double cascade_target_position = cascade_start_position + cascade_move_degrees;
        cascade.move_relative(cascade_move_degrees, 200);
        const uint32_t cascade_start_time = pros::millis();
        while (std::abs(cascade.get_position() - cascade_target_position) > 3.0 &&
               pros::millis() - cascade_start_time < 1500) {
            pros::delay(10);
        }
        cascade.brake();
    });
    pros::Task end_effector_task([]() {
        end_effector_control(63);
    });

    chassis.turnToHeading(170, 1000);
    chassis.waitUntilDone();

    const lemlib::Pose turned_pose = chassis.getPose();
    const float turned_heading_radians = lemlib::degToRad(turned_pose.theta);
    const float final_reverse_x = turned_pose.x - 27.0f * std::sin(turned_heading_radians);
    const float final_reverse_y = turned_pose.y - 27.0f * std::cos(turned_heading_radians);
    chassis.moveToPoint(final_reverse_x, final_reverse_y, 1250,
                        {.forwards = false});
    chassis.waitUntilDone();
    chassis.cancelMotion();
    cascade_task.join();
    end_effector_task.join();

    const auto move_cascade_to = [](double target_degrees) {
        cascade.move_absolute(target_degrees, 200);
        uint32_t in_tolerance_since = 0;
        while (true) {
            if (std::abs(cascade.get_position() - target_degrees) <= 3.0) {
                if (in_tolerance_since == 0) in_tolerance_since = pros::millis();
                if (pros::millis() - in_tolerance_since >= 150) break;
            } else {
                in_tolerance_since = 0;
            }
            pros::delay(10);
        }
        cascade.brake();
        pros::delay(150);
    };
    // Finish the full cascade down/up cycle before starting chassis motion.
    move_cascade_to(160);
    end_effector.move_velocity(600);
    move_cascade_to(340);

    chassis.moveToPose(-23, -24.3, 119, 4000, {.lead = 0.3, .maxSpeed = 60});
    chassis.waitUntilDone();

    const lemlib::Pose final_pose = chassis.getPose();
    const float final_heading_radians = lemlib::degToRad(final_pose.theta);
    const float reset_reverse_x = final_pose.x - 28.0f * std::sin(final_heading_radians);
    const float reset_reverse_y = final_pose.y - 28.0f * std::cos(final_heading_radians);

    pros::Task cascade_reset_task([]() {
        end_effector.move_velocity(-600);
        cascade.move_absolute(0, 200);
        const uint32_t reset_start_time = pros::millis();
        while (std::abs(cascade.get_position()) > 3.0 &&
               pros::millis() - reset_start_time < 800) {
            pros::delay(10);
        }
        cascade.brake();
    });
    pros::Task end_effector_90_task([]() {
        end_effector_control(90, 3000);
    });

    chassis.moveToPose(reset_reverse_x, reset_reverse_y, final_pose.theta, 2400,
                       {.forwards = false, .lead = 0.3, .maxSpeed = 86});
    chassis.waitUntilDone();
    cascade_reset_task.join();
    end_effector_90_task.join();
    move_cascade_to(20);

    end_effector_control(37, 700);
    cascade.move_absolute(560, 200);
    chassis.turnToHeading(250, 1000);
    end_effector_control(60, 3000);
    chassis.waitUntilDone();

    const lemlib::Pose last_pose = chassis.getPose();
    const float last_heading_radians = lemlib::degToRad(last_pose.theta);
    const float final_back_x = last_pose.x - 25.0f * std::sin(last_heading_radians);
    const float final_back_y = last_pose.y - 25.0f * std::cos(last_heading_radians);
    chassis.moveToPoint(final_back_x, final_back_y, 3500,
                        {.forwards = false, .maxSpeed = 86});

    uint32_t raise_start_time = pros::millis();
    while (std::abs(cascade.get_position() - 560.0) > 3.0 &&
           pros::millis() - raise_start_time < 1400) {
        pros::delay(10);
    }
    cascade.brake();

    chassis.waitUntilDone();
    chassis.cancelMotion();

    end_effector.move_velocity(600);
}


void autonomous() {
    run_autonomous_sequence();
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	cascade_left.set_brake_mode(MOTOR_BRAKE_HOLD);
	cascade_right.set_brake_mode(MOTOR_BRAKE_HOLD);
	cascade.set_brake_mode(MOTOR_BRAKE_HOLD);
	cascade.set_encoder_units_all(pros::MotorUnits::rotations);
	end_effector_rot.set_brake_mode(MOTOR_BRAKE_HOLD);
	end_effector.set_brake_mode(MOTOR_BRAKE_HOLD);

	bool reversing_end_effector = false;
	uint32_t reverse_start_time = 0;

	bool cascade_macro_active = false;
	double cascade_target_pos = 0.0;

	bool reset_macro_active = false;
	uint32_t reset_macro_start_time = 0;

	bool end_effector_toggle_up = false;
	bool end_effector_macro_active = false;
	double end_effector_target = END_EFFECTOR_DOWN_TARGET;
	double prev_arm_error = 0.0;

	while (true) {
		int left_y = master.get_analog(ANALOG_LEFT_Y);
		int right_x = master.get_analog(ANALOG_RIGHT_X);
		int button_l1 = master.get_digital(DIGITAL_L1);
		int button_l2 = master.get_digital(DIGITAL_L2);
		int button_y = master.get_digital_new_press(DIGITAL_Y);
		int button_x = master.get_digital_new_press(DIGITAL_X);
		if (button_x) {
			pros::Task([]() {
				end_effector_control(50);
			});
		}
		if (button_y) {
			reset_macro_active = true;
			reset_macro_start_time = pros::millis();
			cascade_macro_active = true;
			cascade_target_pos = 0.0;
			end_effector_toggle_up = false;
			end_effector_macro_active = true;
			end_effector_target = END_EFFECTOR_DOWN_TARGET;
			prev_arm_error = end_effector_target - get_end_effector_degrees();
		}

		if (reset_macro_active) {
			bool cascade_at_start = std::abs(cascade.get_position()) <= 0.08;
			bool arm_at_start = std::abs(get_end_effector_degrees() - END_EFFECTOR_DOWN_TARGET) <= 1.0;
			if (pros::millis() - reset_macro_start_time >= 5000) {
				reset_macro_active = false;
				cascade_macro_active = false;
				end_effector_macro_active = false;
				cascade.brake();
				end_effector_rot.brake();
			} else if (cascade_at_start && arm_at_start) {
				reset_macro_active = false;
			}
		}

		if (button_l1) {
			cascade_macro_active = false;
			cascade.move_velocity(600);
		} else if (button_l2) {
			cascade_macro_active = false;
			cascade.move_velocity(-600);
		} else if (cascade_macro_active) {
			double cascade_pos = cascade.get_position();
			double cascade_error = cascade_target_pos - cascade_pos;
			if (std::abs(cascade_error) <= 0.08) {
				cascade_macro_active = false;
				cascade.move_velocity(0);
				cascade.brake();
			} else if (cascade_error > 0) {
				if (cascade_error <= 0.5) {
					cascade.move_velocity(300);
				} else {
					cascade.move_velocity(600);
				}
			} else {
				if (cascade_pos <= 1.0) {
					cascade.move_velocity(-300);
				} else {
					cascade.move_velocity(-600);
				}
			}
		} else {
			cascade.brake();
		}
		int button_r1 = master.get_digital(DIGITAL_R1);
		int button_r2 = master.get_digital(DIGITAL_R2);
		if (button_r1) {
			intake.move_voltage(-12000);
		} else if (button_r2) {
			intake.move_voltage(12000);
		} else {
			intake.move_voltage(0);
		}
		int button_left = master.get_digital(DIGITAL_LEFT);
		int button_right = master.get_digital_new_press(DIGITAL_RIGHT);
		int button_up = master.get_digital(DIGITAL_UP);
		int button_down = master.get_digital(DIGITAL_DOWN);

		if (button_right) {
			end_effector_toggle_up = !end_effector_toggle_up;
			end_effector_macro_active = true;
			end_effector_target = end_effector_toggle_up ? END_EFFECTOR_UP_TARGET : END_EFFECTOR_DOWN_TARGET;
			prev_arm_error = end_effector_target - get_end_effector_degrees();

			cascade_macro_active = true;
			cascade_target_pos = end_effector_toggle_up ? CASCADE_UP_TARGET_ROTATIONS : 0.0;
		}

		if (button_up) {
			end_effector_macro_active = false;
			end_effector_rot.move_velocity(-100);
		} else if (button_down) {
			end_effector_macro_active = false;
			end_effector_rot.move_velocity(100);
		} else if (end_effector_macro_active) {
			double current = get_end_effector_degrees();
			double error = end_effector_target - current;
			double derivative = error - prev_arm_error;
			prev_arm_error = error;

			if (std::abs(error) <= 1.0) {
				end_effector_rot.brake();
			} else {
				double kP = 200.0;
				double kD = 50.0;
				// Inverted: negative voltage moves UP (-100 velocity), positive voltage moves DOWN (+100 velocity)
				double voltage = -(error * kP + derivative * kD);
				if (voltage > 9500.0) voltage = 9500.0;
				if (voltage < -9500.0) voltage = -9500.0;
				if (std::abs(voltage) < 2000.0 && std::abs(error) > 1.0) {
					voltage = (error > 0) ? -2000.0 : 2000.0;
				}
				end_effector_rot.move_voltage((int)voltage);
			}
		} else {
			end_effector_rot.brake();
		}

		int button_b = master.get_digital_new_press(DIGITAL_B);
		if (button_b) {
			reversing_end_effector = true;
			reverse_start_time = pros::millis();
		}

		if (reversing_end_effector) {
			if (pros::millis() - reverse_start_time >= 3000) {
				reversing_end_effector = false;
			}
			end_effector.move_voltage(12000);
		} else {
			end_effector.move_voltage(-12000);
		}

		double cascade_rotations = std::max(0.0, cascade.get_position());
		double drive_scale = 1.0;
		double half_rotations = CASCADE_MAX_ROTATIONS * 0.5;
		if (cascade_rotations > half_rotations) {
			double fraction_above_half = (cascade_rotations - half_rotations) / (CASCADE_MAX_ROTATIONS - half_rotations);
			if (fraction_above_half > 1.0) fraction_above_half = 1.0;
			drive_scale = 1.0 - fraction_above_half * (1.0 - MIN_DRIVE_SCALE);
		}

		left_drive.move(std::round((left_y + right_x) * drive_scale));
		right_drive.move(std::round((left_y - right_x) * drive_scale));
		pros::delay(10); 
	}
}
