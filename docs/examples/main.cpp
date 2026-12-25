#include "main.h"
#include "pluslib/api.hpp" // lemlib/api.hpp and lemlib:: also work

// Example main.cpp: robot configuration, chassis configuration and driver control.
// Copy into src/main.cpp of a practice PROS project with PlusLib 0.2.0 installed.
// The ports, dimensions and PID gains below are for one example robot. Change
// them to match your own hardware and tune your own gains before uploading.
// Back up your project first. No autonomous routine or mechanism controls are included.

// Robot configuration
pros::Controller controller(pros::E_CONTROLLER_MASTER); // primary V5 controller

// Negative motor ports reverse the motor. Ensure positive commands move both
// sides forward. Blue gearset is the 600 RPM cartridge.
pros::MotorGroup right_motors{{17, -18, 19}, pros::MotorGearset::blue};
pros::MotorGroup left_motors{{-14, 15, -16}, pros::MotorGearset::blue};

// IMU for heading and the two rotation sensors for tracking-wheel odometry.
// Sensor port signs control encoder direction. At heading 0, forward movement
// should increase Y; rightward movement should increase X.
pros::Imu imu(9);
pros::Rotation vertical_rotation(-1);
pros::Rotation horizontal_rotation(-12);

// Tracking wheel configuration
// Use the wheel's effective diameter (NEW_2 is 2.125 in) and signed offset
// from the robot's center of rotation, in inches. Vertical: left is negative,
// right is positive. Horizontal: behind is negative, ahead is positive.
// If using a geared tracker, include its gear ratio as the fourth argument.
pluslib::TrackingWheel horizontal(&horizontal_rotation, pluslib::Omniwheel::NEW_2, -0.825);

pluslib::TrackingWheel vertical(&vertical_rotation, pluslib::Omniwheel::NEW_2, -1.125);

// Drivetrain settings
pluslib::Drivetrain drivetrain(&left_motors, // left motor group
                              &right_motors, // right motor group
                              11.25, // track width in inches, measured wheel center to wheel center
                              pluslib::Omniwheel::NEW_325, // using new 3.25" omnis
                              450, // drivetrain wheel RPM after any external gearing (not motor cartridge RPM)
                              2 // horizontal drift: tune cornering speed and overshoot for your wheels
);

// Lateral motion controller
// Controls straight-line error. These gains are robot-specific, not defaults.
// kP acts on current error, kI on accumulated error and kD on the change in error.
pluslib::ControllerSettings linearController(12.027015, // proportional gain (kP)
                                            0.02077033, // integral gain (kI)
                                            123.44462, // derivative gain (kD)
                                            0, // integral error window, in inches (0 disables the window)
                                            1, // small error range, in inches
                                            100, // time continuously in the small error range, in ms
                                            3, // large error range, in inches
                                            500, // time continuously in the large error range, in ms
                                            0 // slew limit (0 disables acceleration limiting where supported)
);

// Angular motion controller
// Same settings, but angular error is measured in degrees, not inches.
pluslib::ControllerSettings angularController(3.25, // proportional gain (kP)
                                             0.05, // integral gain (kI)
                                             25, // derivative gain (kD)
                                             10.5, // integral error window, in degrees
                                             1, // small error range, in degrees
                                             100, // time continuously in the small error range, in ms
                                             3, // large error range, in degrees
                                             500, // time continuously in the large error range, in ms
                                             0 // slew limit (0 disables acceleration limiting where supported)
);

// The final (optional) ControllerSettings argument is a PlusLib GainSchedule.
// Leave it out for normal fixed gains, as above. See the gain scheduling guide
// for defining separate lateral and angular schedules.

// Odometry sensors
pluslib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // second vertical tracking wheel, nullptr when unused
                            &horizontal, // horizontal tracking wheel
                            nullptr, // second horizontal tracking wheel, nullptr when unused
                            &imu // inertial sensor
);

// Input curve for throttle input during driver control
pluslib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1 // expo curve gain (1 is linear)
);

// Input curve for steer input during driver control
pluslib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1 // expo curve gain
);

// Chassis: keep these configuration objects defined before constructing it.
pluslib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

// Brain display: position only, refreshed every 50 ms.
// X and Y are inches; theta is degrees clockwise from +Y (0 degrees).
void refresh_brain_screen() {
	while (true) {
		const auto pose = chassis.getPose();
		pros::screen::print(pros::E_TEXT_MEDIUM, 1, "X: %.2f | Y: %.2f | Theta: %.2f", pose.x, pose.y, pose.theta);
		pros::delay(50);
	}
}


void initialize() {
	// Calibrate the IMU and initialize odometry. Keep the robot still.
	chassis.calibrate();
	// Native PROS screen output needs no separate LVGL library.
	static pros::Task brain_screen(refresh_brain_screen);
}


void disabled() {}


void competition_initialize() {}


// No prewritten autonomous routine.
void autonomous() {}


void opcontrol() {
	// Cancel any autonomous chassis motion before giving control to the driver.
	chassis.cancelAllMotions();

	while (true) {
		// The left and right joystick Y axes each range from -127 to 127.
		int left = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int right = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
		// true bypasses the input curves above. Remove true to use them.
		chassis.tank(left, right, true);
		pros::delay(10); //make this longer if laggy
	}
}
