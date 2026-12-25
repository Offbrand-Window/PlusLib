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

// Optional lateral gain scheduling
// Each row is {magnitude in inches, kP, kI, kD}. These are example values,
// not tuned gains. Use distinct, nonnegative, finite magnitudes and tune your own gains.
// MotionSetpoint picks the gains from the initial motion/phase distance and holds them.
// Gains interpolate linearly between rows (18 in uses kP 7.5, kI 0, kD 4.5 here).
// Distances outside the table use the closest endpoint.
pluslib::GainSchedule linearGainSchedule({{6, 6, 0, 3},
                                         {12, 7, 0, 4},
                                         {24, 8, 0, 5}},
                                        pluslib::GainScheduleMode::MotionSetpoint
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
                                            // , linearGainSchedule // uncomment this entire line to use the gain schedule
);

// Optional angular gain scheduling
// Same row format, but magnitudes are in degrees, not absolute field headings.
// ErrorMagnitude selects gains by the absolute remaining PID error each update.
// Change either table's mode to MotionSetpoint or ErrorMagnitude as needed.
// Again, these gains are only examples, not tuned for the above robot.
pluslib::GainSchedule angularGainSchedule({{0, 2, 0, 4},
                                          {30, 2.5, 0, 5},
                                          {90, 3, 0, 6}},
                                         pluslib::GainScheduleMode::ErrorMagnitude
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
                                             // , angularGainSchedule // uncomment this entire line to use the gain schedule
);

// The final (optional) ControllerSettings argument is a PlusLib GainSchedule.
// Both schedules are disabled above. Uncomment the line including its leading comma
// to enable the corresponding schedule. To remove it, comment out or delete that
// entire line (including the comma), then delete the unused table if you want.
// With no schedule, or an empty/invalid schedule, the first three fixed gains are used.
//
// PlusTune can fit a response model from practice telemetry and export candidate
// fixed gains or C++ gain schedules. Follow its USB/logger setup separately, then
// copy the exported gains here and validate on your own practice robot:
// https://offbrand-window.github.io/PlusTune/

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
