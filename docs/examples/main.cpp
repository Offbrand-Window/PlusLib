/*
 * PlusLib 0.2.0 | A commented VEX V5 / PROS practice main.cpp
 *
 * Start here: copy THIS FILE to src/main.cpp in a blank practice project, not
 * into the library or over a working robot program. PROS supplies main(); you
 * supply the five callbacks below. Keep your project's generated main.h.
 * Back up first. PlusLib and LemLib must not be installed side by side.
 *
 * In the project terminal (PROS 4.2.1 or 4.2.2):
 *   pros c add-depot PlusLib https://raw.githubusercontent.com/Offbrand-Window/PlusLib/refs/heads/main/depot/stable.json
 *   pros c apply PlusLib@0.2.0
 *   pros make
 *
 * As downloaded, the program prints a simulated mechanism example to the PROS
 * terminal. It does not construct robot hardware or drive. Nothing here runs
 * as a match autonomous. Use a separate practice slot; do not submit this
 * AI-authored example as student competition code.
 *
 * File layout:
 *   Practice settings
 *   Robot configuration     (often held in robot_config.h/.cpp)
 *   Chassis configuration   (often held in chassis_config.h/.cpp)
 *   Practice motion helpers (independent examples, not an autonomous route)
 *   Mechanism PID example and shared stop logic
 *   PROS lifecycle, driver helpers, opcontrol()
 *
 * All definitions are here so only this file is needed. In a larger project,
 * keep declarations in headers and definitions in one .cpp per module;
 * construct devices and settings before the chassis, preserve their lifetime,
 * and avoid duplicate definitions. Use your own project-specific code.
 */
#include "main.h"
#include "pluslib/api.hpp"  // Also compatible: "lemlib/api.hpp" and lemlib::.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>

// Optional legacy path file. Leave this 0 for the standalone, asset-free build.
// To compile the asset recipe, add a valid exported LemLib path at
// static/practice.txt, set this to 1 and rebuild. ASSET belongs at file scope.
#ifndef PLUSLIB_EXAMPLE_HAS_ASSET
#define PLUSLIB_EXAMPLE_HAS_ASSET 0
#endif
#if PLUSLIB_EXAMPLE_HAS_ASSET
ASSET(practice_txt);
#endif

namespace {

// -----------------------------------------------------------------------------
// PRACTICE SETTINGS
// -----------------------------------------------------------------------------

// Do not enable hardware until the physical configuration below is
// YOURS. Pick ONE short exercise and mark its starting pose on an empty floor.
// Initially leave motion disabled even after configuring hardware: move the
// bot by hand and check the Brain's X/Y/heading readout before enabling it.
constexpr bool kHardwareConfigured = false;
constexpr bool kEnableMotion = false;
constexpr bool kUseTrackingWheels = false; // true only if both sensors below exist
constexpr bool kScheduleGains = false;     // fixed gains first; see chassis configuration
enum class Test {
	forward, reverse, point, pose, pointsPath, posePath,
	lockedCorners, turnHeading, turnPoint, swingHeading, swingPoint,
	cancelAtProgress
};
constexpr Test kTest = Test::forward;

// -----------------------------------------------------------------------------
// ROBOT CONFIGURATION
// -----------------------------------------------------------------------------

// All ports, dimensions, offsets and gains are EXAMPLES, not measurements.
// Positive command on each group must roll that side FORWARD. A negative port
// reverses a motor, not the whole robot. Replace the lists with your own ports.
// Motor cartridge = blue 600 RPM. Wheel RPM = cartridge RPM × driving gear
// teeth / driven gear teeth. Here 600 × 36/60 = 360; use YOUR gearing.
struct RobotHardware {
	pros::Controller controller{pros::E_CONTROLLER_MASTER};
	pros::MotorGroup left{{-1, -2}, pros::MotorGearset::blue};
	pros::MotorGroup right{{3, 4}, pros::MotorGearset::blue};
	pros::Imu imu{5};
	// Optional example: rotation sensors in smart ports 6/7. Odom ignores
	// these wheels unless kUseTrackingWheels is true. At zero heading, a
	// forward push should increase displayed Y. With a horizontal tracker,
	// a rightward push should increase displayed X (its raw wheel distance
	// DECREASES to the right). Flip that sensor's port sign if reversed.
	pros::Rotation verticalEncoder{6}, horizontalEncoder{7};
};

// -----------------------------------------------------------------------------
// CHASSIS CONFIGURATION
// -----------------------------------------------------------------------------

// Build this after the robot's hardware. The references and wheel/sensor
// addresses stay valid for the entire life of the chassis.
struct ChassisConfig {
	RobotHardware& hardware;

	// Tracking diameter in inches; offset is from center of rotation.
	// Vertical wheel: left negative / right positive. Horizontal: back
	// negative / front positive. Gear ratio defaults to 1 for direct drive.
	pluslib::TrackingWheel vertical{&hardware.verticalEncoder, pluslib::Omniwheel::NEW_275, -2.5f};
	pluslib::TrackingWheel horizontal{&hardware.horizontalEncoder, pluslib::Omniwheel::NEW_275, -4.0f};
	pluslib::Drivetrain drive{&hardware.left, &hardware.right,
		11.0f, // track width: center of left tire to center of right tire, inches
		pluslib::Omniwheel::NEW_325, 360, // loaded wheel diameter, free wheel RPM
		2.0f}; // horizontal drift: turning/slip tuning parameter, not a distance
	pluslib::OdomSensors sensors{
		kUseTrackingWheels ? &vertical : nullptr, nullptr,     // vertical 1, 2
		kUseTrackingWheels ? &horizontal : nullptr, nullptr,   // horizontal 1, 2
		&hardware.imu};
	// Null vertical slots use drive encoders. A null horizontal slot does not
	// measure sideways slip: do not expect a hand push sideways to show up.
	// Starting at 0 degrees, north is +Y; east is +X; clockwise is positive.

	// FEEDBACK. Start with fixed gains on your robot. kP responds to present
	// error, kD damps motion, kI helps persistent bias. Start kI at zero. Tune
	// lateral translation and angular turning separately. These are examples.
	// Optional rows are {magnitude, kP, kI, kD}. Use distinct, finite,
	// nonnegative magnitudes in inches for distance and degrees for angle.
	pluslib::GainSchedule distanceTable{
		{{6, 6, 0, 3}, {12, 7, 0, 4}, {24, 8, 0, 5}},
		pluslib::GainScheduleMode::MotionSetpoint};
	pluslib::GainSchedule angleTable{
		{{0, 2, 0, 4}, {30, 2.5f, 0, 5}, {90, 3, 0, 6}},
		pluslib::GainScheduleMode::ErrorMagnitude};
	// MotionSetpoint selects gains for a phase from its initial magnitude;
	// ErrorMagnitude blends by remaining |error| each control tick.
	// Halfway from 12 to 24 in, the example distance gains are (7.5, 0, 4.5).
	// Beyond the end rows gains clamp, not extrapolate. To add distances,
	// tune each as a fixed controller, add its row, then test the midpoints.
	// An empty or invalid table uses the first three fixed gains below.
	pluslib::ControllerSettings lateral{
		7, 0, 4,     // kP, kI, kD
		3,           // integral accumulation window (inches)
		0.5f, 100,   // settle within 0.5 in continuously for 100 ms, OR
		1.5f, 300,   // within 1.5 in continuously for 300 ms
		5,           // slew: cap change in command per update where supported
		kScheduleGains ? distanceTable : pluslib::GainSchedule{}};
	pluslib::ControllerSettings angular{
		2.5f, 0, 5,  // gains for turning, not shared with translation
		3,           // integral window in degrees
		1, 100,      // small error (degrees), dwell time (ms)
		3, 300,      // large error (degrees), dwell time (ms)
		5, kScheduleGains ? angleTable : pluslib::GainSchedule{}};
	// You may omit the final schedule argument entirely for a fixed PID.
	// Options are copied when the chassis is built; configure them BEFORE it.
	// Optional drive curves are for driver input (deadband, minimum output,
	// exponential gain). They do not replace either autonomous PID.
	pluslib::ExpoDriveCurve throttle{3, 0, 1.019f}, steer{3, 0, 1.019f};
	pluslib::Chassis chassis{drive, lateral, angular, sensors, &throttle, &steer};
};

// In a modular project these two configurations can live in separate .cpp
// files. Lazy creation here keeps the downloaded, dry-run example free of
// hardware construction. Member order ensures sensors and motor groups are
// alive before the chassis references them.
struct PracticeRobot {
	RobotHardware hardware;
	ChassisConfig motion{hardware};
};

PracticeRobot& robot() {
	static PracticeRobot instance;
	return instance;
}
std::atomic<bool> ready{false};

// -----------------------------------------------------------------------------
// PRACTICE MOTIONS
// -----------------------------------------------------------------------------

// These are independent ruler/angle tests, NOT one long route.
// Place the robot back at the marked origin facing +Y before each run.
// timeout is milliseconds for an entire active command. maxSpeed is the
// motor-command ceiling on the 0..127 scale, not velocity in inches/second.
// All enabled demos use async=true so opcontrol can observe button release.
constexpr int timeoutMs = 2500;
constexpr int cap = 35;
// Each helper demonstrates one API call. Coordinates are local to the practice
// origin; do not call these successively as a route.

void distance_test(pluslib::Chassis& chassis) {
	// Move relative to measured start, along ABSOLUTE heading 0 (+Y).
	// Order: inches, field degrees, timeout, options, async, heading lock.
	chassis.moveDistance(6, 0, timeoutMs, {.maxSpeed = cap}, true, true);
}

void reverse_distance_test(pluslib::Chassis& chassis) {
	// Negative distance OR .forwards=false selects reverse. Holding heading
	// 0, roll backward 6 inches; setting both reverse flags does not cancel.
	chassis.moveDistance(-6, 0, timeoutMs, {.maxSpeed = cap}, true, true);
}

void point_test(pluslib::Chassis& chassis) {
	// Absolute XY, not delta XY. Lock pivots to the line BEFORE driving it.
	chassis.moveToPoint(2, 6, timeoutMs, {.maxSpeed = cap, .headingLock = true}, true);
}

void pose_test(pluslib::Chassis& chassis) {
	// Absolute XY plus desired final body heading. Unlocked boomerang can
	// curve into the pose. lead sets how far to lead the approach; optional
	// horizontalDrift overrides drivetrain drift for this move.
	chassis.moveToPose(3, 10, 30, timeoutMs, {.lead = 0.6f, .maxSpeed = cap}, true);
}

void coordinate_path_test(pluslib::Chassis& chassis) {
	// Ordered {x,y} list; no external path file necessary. Larger lookahead
	// smooths/cuts corners; smaller tracks tightly but can hunt.
	chassis.moveToPath({{0, 4}, {2, 8}, {5, 10}}, timeoutMs,
		{.maxSpeed = cap, .lookahead = 4}, true);
}

void pose_path_test(pluslib::Chassis& chassis) {
	// Ordered {x,y,heading}; headings shape curve tangents, not a promise
	// to stop at every point. Repeat XY with a new heading to request a pivot.
	// Final heading settles within the same timeout.
	chassis.moveToPosePath({{0, 4, 0}, {3, 10, 45}}, timeoutMs,
		{.maxSpeed = cap, .lookahead = 4}, true);
}

void locked_path_test(pluslib::Chassis& chassis) {
	// Pre-align, drive a straight leg, stop to align for the next leg.
	// A tank cannot strafe to recover a sideways shove at constant yaw.
	chassis.moveToPath({{0, 5}, {4, 5}}, timeoutMs, {.maxSpeed = cap}, true, true);
}

void turn_heading_test(pluslib::Chassis& chassis) {
	chassis.turnToHeading(30, timeoutMs, {.maxSpeed = cap}, true); // shortest turn
}

void turn_point_test(pluslib::Chassis& chassis) {
	chassis.turnToPoint(3, 6, timeoutMs, {.forwards = true, .maxSpeed = cap}, true);
}

void swing_heading_test(pluslib::Chassis& chassis) {
	// Unlike a turn in place, a swing keeps the specified side locked.
	chassis.swingToHeading(30, pluslib::DriveSide::LEFT, timeoutMs, {.maxSpeed = cap}, true);
}

void swing_point_test(pluslib::Chassis& chassis) {
	chassis.swingToPoint(3, 6, pluslib::DriveSide::RIGHT, timeoutMs, {.maxSpeed = cap}, true);
}

void start_one_test(pluslib::Chassis& chassis) {
	switch (kTest) {
	case Test::forward:          distance_test(chassis); break;
	case Test::reverse:          reverse_distance_test(chassis); break;
	case Test::point:            point_test(chassis); break;
	case Test::pose:             pose_test(chassis); break;
	case Test::pointsPath:       coordinate_path_test(chassis); break;
	case Test::posePath:         pose_path_test(chassis); break;
	case Test::lockedCorners:    locked_path_test(chassis); break;
	case Test::turnHeading:      turn_heading_test(chassis); break;
	case Test::turnPoint:        turn_point_test(chassis); break;
	case Test::swingHeading:     swing_heading_test(chassis); break;
	case Test::swingPoint:       swing_point_test(chassis); break;
	case Test::cancelAtProgress: distance_test(chassis); break; // see driver helper
	}
	// Point, pose and both path calls default to unlocked; .headingLock=true
	// OR the trailing true enables lock. moveDistance defaults to locked;
	// set trailing false AND leave .headingLock false for ordinary point steering.
	// Use .minSpeed=0 (default) for settling. Nonzero minSpeed + earlyExitRange
	// permits an early exit (inches for translation, degrees for turns).
	// Keep designated fields in their header declaration order.
}

// Timing reference ONLY (not invoked). false in the async slot blocks until
// that command finishes. With true, waitUntil(3) waits for 3 in of progress
// on a translation OR the motion ending, not 3 inches remaining. Never put
// a blocking wait on the same loop responsible for monitoring a stop button.
[[maybe_unused]] void timing_recipe(pluslib::Chassis& chassis) {
	chassis.moveToPoint(0, 6, timeoutMs, {.maxSpeed = cap}, true);
	chassis.waitUntil(3);
	chassis.waitUntilDone();
	const auto actual = chassis.getPose();
	std::printf("End: %.2f, %.2f, %.1f deg\n", actual.x, actual.y, actual.theta);
	// Completion may also mean cancellation or timeout. Check the final pose.
	// cancelMotion() targets the active motion; cancelAllMotions() also clears
	// queued work. Do not mix joystick writes with an active chassis motion.
}
#if PLUSLIB_EXAMPLE_HAS_ASSET
[[maybe_unused]] void asset_recipe(pluslib::Chassis& chassis) {
	// Asset, lookahead inches, timeout ms, forwards, async, heading lock.
	// Unlocked follow uses speeds authored in the file; no maxSpeed argument.
	chassis.follow(practice_txt, 6, timeoutMs, true, false, false);
}
#endif

// -----------------------------------------------------------------------------
// STANDALONE MECHANISM PID
// -----------------------------------------------------------------------------

// This example needs no motor and no robot.
// A mechanism uses its own sensor, units, gains, timeout and output limits;
// chassis controller gains should not be copied to a lift or arm.
void preview_mechanism_pid() {
	pluslib::GainSchedule byTravel{{{0, 1, 0, 0.5f}, {30, 2, 0, 0.75f}},
		pluslib::GainScheduleMode::MotionSetpoint};
	pluslib::PID pid{1, 0, 0.5f, 3, true}; // fixed P/I/D, windup range, reset I on sign flip
	pid.setGainSchedule(byTravel);          // optional; only change while idle
	constexpr float target = 35, start = 5;
	pid.reset(target - start);                // latch 30 degrees ONCE for this move
	for (float measured : {5.f, 15.f, 30.f, 35.f}) { // four illustrative samples
		const float raw = pid.update(target - measured); // signed error in degrees
		const float bounded = std::clamp(raw, -25.f, 25.f);
		std::printf("sensor %.1f deg -> command %.2f (not applied)\n", measured, bounded);
	}
	// In real hardware the caller samples at a consistent period (e.g. 10 ms);
	// this PID takes no dt. Changing period changes effective I and D. Never
	// reset every sample. Handle limits, stops and sensor faults yourself.
}

// -----------------------------------------------------------------------------
// SHARED MOTION SAFETY
// -----------------------------------------------------------------------------

// The safety gate is deliberately outside the motion helpers.
bool motors_present(const pros::MotorGroup& group) {
	// Signed port numbers encode reversal, not physical port identity.
	const auto ports = group.get_port_all();
	if (ports.empty()) return false;
	for (const auto port : ports) {
		const int n = port < 0 ? -int(port) : int(port);
		if (n < 1 || n > 21 || pros::Device::get_plugged_type(n) != pros::DeviceType::motor)
			return false;
	}
	return true;
}
bool devices_present(PracticeRobot& r) {
	return motors_present(r.hardware.left) && motors_present(r.hardware.right) && r.hardware.imu.is_installed()
		&& (!kUseTrackingWheels || (r.hardware.verticalEncoder.is_installed() && r.hardware.horizontalEncoder.is_installed()));
}
void stop(PracticeRobot& r) {
	r.motion.chassis.cancelAllMotions();
	r.motion.chassis.waitUntilDone(); // join canceled work before issuing a final zero
	r.hardware.left.move(0);
	r.hardware.right.move(0);
}
} // namespace

// -----------------------------------------------------------------------------
// PROS INITIALIZATION AND LIFECYCLE
// -----------------------------------------------------------------------------

void initialize() {
	preview_mechanism_pid(); // arithmetic only; view using the PROS terminal
	if (!kHardwareConfigured) {
		pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Dry run: no hardware or drive");
		return;
	}
	auto& r = robot();
	// Keep the chassis stationary while the IMU calibrates. Sensor failure
	// should not turn this IMU-based exercise into an accidental wheel-only run.
	if (!devices_present(r)) {
		pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Check device ports; motion disabled");
		return;
	}
	r.motion.chassis.calibrate();
	if (!std::isfinite(r.hardware.imu.get_heading()) || r.hardware.imu.is_calibrating()) {
		pros::screen::print(pros::E_TEXT_MEDIUM, 0, "IMU not ready; motion disabled");
		return;
	}
	r.motion.chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
	r.motion.chassis.setPose(0, 0, 0); // sets the estimator, it does NOT move the robot
	ready.store(true);
	pros::screen::print(pros::E_TEXT_MEDIUM, 0, kEnableMotion ? "Release then hold A; B stops" : "Odom only: drive disabled");
}
void disabled() {
	if (ready.load()) stop(robot());
}
void competition_initialize() {}

// Deliberately empty: this is not a competition routine.
void autonomous() {}

// -----------------------------------------------------------------------------
// DRIVER CONTROL HELPERS
// -----------------------------------------------------------------------------

namespace {

bool can_practice(PracticeRobot& r) {
	return !pros::competition::is_connected() && !pros::competition::is_disabled()
		&& r.hardware.controller.is_connected() == 1 && r.hardware.controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) == 0;
}
bool held(PracticeRobot& r) {
	return can_practice(r) && r.hardware.controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) == 1;
}

// Display the current estimator on the Brain. X/Y are inches, heading is
// degrees clockwise from +Y. This works even with motion disabled.
void display_pose(pluslib::Pose pose) {
	pros::screen::print(pros::E_TEXT_MEDIUM, 1, "X %5.1f Y %5.1f H %5.1f", pose.x, pose.y, pose.theta);
}

bool valid_pose(pluslib::Pose pose) {
	return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
}

// Test one short motion; do not enqueue another. While it runs, this helper
// remains responsible for observing A release, B, link and field state.
// Blocking waits belong AFTER cancellation, not inside the monitor loop.
bool run_practice_motion(PracticeRobot& r) {
	auto& chassis = r.motion.chassis;
	// Manually park on the origin mark facing north before pressing A.
	if (!held(r)) return true; // button released before this helper started
	if (!devices_present(r) || !std::isfinite(r.hardware.imu.get_heading()) ||
		r.hardware.imu.is_calibrating() || !valid_pose(chassis.getPose())) {
		stop(r);
		pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Device fault; check and restart");
		return false;
	}

	chassis.setPose(0, 0, 0);
	if (!held(r)) return true; // recheck before dispatch
	start_one_test(chassis);
	const auto started = pros::millis();
	bool poseFault = false;

	while (held(r) && pros::millis() - started < timeoutMs && chassis.isInMotion()) {
		const auto pose = chassis.getPose();
		if (!valid_pose(pose)) {
			poseFault = true;
			break;
		}

		// Cancellation experiment: select Test::cancelAtProgress above.
		// While driving the SAME short forward test, request a stop at the
		// first measured Y >= 3 in. This is measured progress, not remaining
		// distance, and the robot may coast. No subsequent command follows.
		if (kTest == Test::cancelAtProgress && pose.y >= 3.0f) {
			chassis.cancelMotion(); // active request only; does not wait for it to exit
			break;
		}

		pros::delay(10);
	}

	// Always use the same cleanup (including release before reaching 3 in,
	// timeout, a bad pose, etc.). This clears accepted queued work, waits for
	// canceled work to finish, and stops the motors. "Not in motion" alone
	// is not proof that a canceled task has completed or reached its target.
	stop(r);
	display_pose(chassis.getPose());
	if (poseFault)
		pros::screen::print(pros::E_TEXT_MEDIUM, 0, "Pose fault; check and restart");
	return !poseFault;
}

[[maybe_unused]] void driver_recipes(pluslib::Chassis& chassis, int leftY, int rightY, int rightX) {
	// Choose just ONE per ~10 ms driver iteration, not all three at once.
	// Raw controller axes are -127..127. No driver drive loop is armed here.
	chassis.arcade(leftY, rightX);      // forward/back and steering
	// chassis.tank(leftY, rightY);    // one stick for each side
	// chassis.curvature(leftY,rightX);// turn curvature while driving
	(void)rightY;
}

} // namespace

// -----------------------------------------------------------------------------
// DRIVER CONTROL
// -----------------------------------------------------------------------------

void opcontrol() {
	if (!ready.load()) return;

	auto& r = robot();
	bool sawRelease = false; // a held button on entry cannot start a test

	while (true) {
		display_pose(r.motion.chassis.getPose());

		if (can_practice(r) && r.hardware.controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) == 0)
			sawRelease = true;
		if (!can_practice(r))
			sawRelease = false;

		if (kEnableMotion && sawRelease && held(r)) {
			sawRelease = false;
			// Hold A for the whole test. Release A, press B or disconnect to
			// cancel. Always keep access to the Brain stop control.
			if (!run_practice_motion(r)) {
				ready.store(false); // keep device/pose faults latched until restart
				return;
			}
		}

		pros::delay(20);
	}
}
