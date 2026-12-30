#include "main.h"
#include "lemlib/api.hpp"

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

#define IMU_NUM

#define ODOM_X_NUM
#define ODOM_Y_NUM

/*
	pros::Motor front_left_drive(FRONT_LEFT_DRIVETRAIN_MOTOR_NUM);
	pros::Motor middle_left_drive(MIDDLE_LEFT_DRIVETRAIN_MOTOR_NUM);
	pros::Motor back_left_drive(BACK_LEFT_DRIVETRAIN_MOTOR_NUM);
*/
	pros::MotorGroup left_drive({FRONT_LEFT_DRIVETRAIN_MOTOR_NUM, MIDDLE_LEFT_DRIVETRAIN_MOTOR_NUM, BACK_LEFT_DRIVETRAIN_MOTOR_NUM});
/*
	pros::Motor front_right_drive(FRONT_RIGHT_DRIVETRAIN_MOTOR_NUM);
	pros::Motor middle_right_drive(MIDDLE_RIGHT_DRIVETRAIN_MOTOR_NUM);
	pros::Motor back_right_drive(BACK_RIGHT_DRIVETRAIN_MOTOR_NUM);
*/	
	pros::MotorGroup right_drive({FRONT_RIGHT_DRIVETRAIN_MOTOR_NUM, MIDDLE_RIGHT_DRIVETRAIN_MOTOR_NUM, BACK_RIGHT_DRIVETRAIN_MOTOR_NUM});
	
	pros::Motor toggle(TOGGLE_MOTOR_NUM);
	pros::Motor claw(CLAW_MOTOR_NUM);
/*
	pros::Motor cascade_left(CASCADE_LEFT_MOTOR_NUM);
	pros::Motor cascade_right(CASCADE_RIGHT_MOTOR_NUM);
*/
	pros::MotorGroup cascade({CASCADE_LEFT_MOTOR_NUM, CASCADE_RIGHT_MOTOR_NUM});

lemlib::Drivetrain drivetrain(&left_drive,
                              &right_drive,
                              10,
                              lemlib::Omniwheel::NEW_4,
                              600,
                              2
);

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "Hello PROS User!");
	pros::Imu imu(IMU_NUM);
	pros::lcd::register_btn1_cb(on_center_button);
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
void competition_initialize() {}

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
void autonomous() {}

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
	pros::MotorGroup left_mg({1, -2, 3});    // Creates a motor group with forwards ports 1 & 3 and reversed port 2
	pros::MotorGroup right_mg({-4, 5, -6});  // Creates a motor group with forwards port 5 and reversed ports 4 & 6


	while (true) {
		pros::lcd::print(0, "%d %d %d", (pros::lcd::read_buttons() & LCD_BTN_LEFT) >> 2,
		                 (pros::lcd::read_buttons() & LCD_BTN_CENTER) >> 1,
		                 (pros::lcd::read_buttons() & LCD_BTN_RIGHT) >> 0);  // Prints status of the emulated screen LCDs

		// Arcade control scheme
		int dir = master.get_analog(ANALOG_LEFT_Y);    // Gets amount forward/backward from left joystick
		int turn = master.get_analog(ANALOG_RIGHT_X);  // Gets the turn left/right from right joystick
		left_mg.move(dir - turn);                      // Sets left motor voltage
		right_mg.move(dir + turn);                     // Sets right motor voltage
		pros::delay(20);                               // Run for 20 ms then update
	}
}