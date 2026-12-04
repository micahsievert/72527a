// Import essential libraries
#include "main.hpp"
#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "liblvgl/core/lv_obj_class.h"
#include "mvlib/core.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/misc.h"
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cmath>
#include "pros/adi.hpp"
#include "mvlib/api.hpp"
#include "mvlib/Optional/lemlib.hpp"


// Import Mechanism Classes
#include "drivetrain.hpp"
#include "lift.hpp"
#include "pivot.hpp"
#include "claw.hpp"
#include "toggles.hpp"
#include "macroManager.hpp"
#include "autonomousLibrary.hpp"

// Import Jerry Paths
ASSET(figure8_txt);

// Instantiate Mechanism Objects -- BRAIN PORTS
const int leftFrontPort = -3; // negative port
const int leftMiddlePort = 4;
const int leftBackPort = -5; // negative port
const int rightFrontPort = 8;
const int rightMiddlePort = -7;
const int rightBackPort = 6;

const char shifterSolenoidPort = 'A';

const int liftMotorPort = 15;
const int liftRotationPort = -13; // negative port

const int pivotMotorPort = -16; // negative port
const int pivotRotationPort = 18;

const int clawMotorPort = -17; // negative port

const int leftTogglePort = 14;
const int rightTogglePort = -21; 

const int distanceSensorPort = 12;

const int interialPort = 1;
const int verticalRotationPort = 9;
const int horizontalRotationPort = -10; // negative port




Drivetrain drivetrain(leftFrontPort, leftMiddlePort, leftBackPort, rightFrontPort, rightMiddlePort, rightBackPort, shifterSolenoidPort);
Lift lift(liftMotorPort, liftRotationPort);
Pivot pivot(pivotMotorPort, pivotRotationPort);
Claw claw(clawMotorPort);
Toggles toggles(leftTogglePort, rightTogglePort);
MacroManager macros(pivot, lift, claw);

// Set up devices for LemLib & our own code
pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_mg({leftFrontPort, leftMiddlePort, leftBackPort}, pros::MotorGearset::green);
pros::MotorGroup right_mg({rightFrontPort, rightMiddlePort, rightBackPort}, pros::MotorGearset::green);
pros::Imu imu_sensor(interialPort); 
pros::Rotation vertical_rotation(verticalRotationPort);
pros::Rotation horizontal_rotation(horizontalRotationPort);
pros::adi::AnalogIn lineSensor('G');
pros::Distance distanceSensor(distanceSensorPort);
lemlib::TrackingWheel vertical_tracking(&vertical_rotation,1.97,-3.25); 
lemlib::TrackingWheel horizontal_tracking(&horizontal_rotation,1.97,4.156);


// LemLib setup
lemlib::OdomSensors odom_sensors(
	&vertical_tracking,
	nullptr,
	&horizontal_tracking,
	nullptr,
	&imu_sensor
);

lemlib::Drivetrain lemlibDrivetrain(
	&left_mg,
	&right_mg,
	12.88, // replace this measurement
	lemlib::Omniwheel::NEW_325,
	450, //rpm
	2 //replace this measurement
);

lemlib::ControllerSettings lateral_controller(
    17,   // kP
    0,    // kI
    80,   // kD - original: 60
    3,    // anti-windup
    1,    // small error range (in)
    100,  // small error timeout (ms)
    3,    // large error range (in)
    500,  // large error timeout (ms)
    20    // slew rate
);

lemlib::ControllerSettings angular_controller(
    4,   // kP
    0,    // kI
    33,   // kD
    1.5,    // anti-windup
    1,    // small error range (in)
    100,  // small error timeout (ms)
    3,    // large error range (in)
    500,  // large error timeout (ms)
    0    // slew rate
);

lemlib::Chassis chassis(
	lemlibDrivetrain,
	lateral_controller,
	angular_controller,
	odom_sensors
);

void initialize() { // INIT
	pros::lcd::initialize();
	drivetrain.initialize();
	toggles.initialize();
	chassis.calibrate();
	chassis.setPose(0, 0, 0);
}

void disabled() {}
void competition_initialize() {}

// Macro Variables --- VARS --- in degrees, from brain screen
// Pivot presets
double pivotFlatPosition = 378;
double pivotLoaderPosition = 88;
double pivotReleasePosition = 600;

// Lift presets
double liftScoringPosition = 1200;   // L1
double liftLoaderPosition = 745;     // L2
double liftGroundGrabPosition = 465; // auton: grab the stack
double liftTopPosition = 2150;       // highest safe reading - R1 and X never aim past this

// Button tuning
double liftR1ScoreRise = 100;        // R1 raises the lift this much when scoring
double liftManualScoreRise = 200;    // X raises the lift this much when releasing
std::uint32_t r1ArmDelayMs = 200;    // R1: lift + claw go first, arm moves this much later

// Distance sensor buzz
std::int32_t pinBuzzMin = 85;        // mm
std::int32_t pinBuzzMax = 105;       // mm
std::uint32_t pinRearmMs = 300;      // must be gone this long before it can buzz again
std::int32_t pinAutonStopMm = 170;   // auton: stop at the stack once the sensor reads this close (mm)

// AUTONOMOUS // // AUTONOMOUS // AUTONOMOUS // AUTONOMOUS //
// AUTONOMOUS // // AUTONOMOUS // AUTONOMOUS // AUTONOMOUS //
// AUTONOMOUS // // AUTONOMOUS // AUTONOMOUS // AUTONOMOUS //
// AUTONOMOUS // // AUTONOMOUS // AUTONOMOUS // AUTONOMOUS //

// Pick which route runs: true = Right Side (original), false = Back Side (mirrored)
constexpr bool RUN_RIGHT_SIDE = false;

// Right Side: the original route
void rightSideAuton() {
// hold the preload
	claw.setState(ClawState::off);
	claw.update();

	// 1. drive straight to the goal at 70 for 1 s, raising the pivot on the way
	drivetrain.powerMotors(70, 70);
	moveLiftAndPivot(150, pivotFlatPosition, 400);  // runs while the robot drives (takes ~0.4 s)
	wait(200);     //Shaved from 300                                 // 0.4 + 0.6 = 1 s of driving
	drivetrain.powerMotors(0, 0);
	const lemlib::Pose atGoal = chassis.getPose();  // remember where the goal is

	// 2. score the preload
	moveLiftTo(50, 500);
	claw.setState(ClawState::releasing);
	claw.update();
	wait(100);		//Shaved from 200
	moveLiftTo(800, 800);                           // up to stack-grab height
	lift.setState(LiftState::hold);
	lift.update();
	claw.setState(ClawState::off);
	claw.update();

	// 3. back off 7.5 inches (straight back, same heading)
	const float goalRad = lemlib::degToRad(atGoal.theta);
	const float backX = atGoal.x - 4.5 * std::sin(goalRad);
	const float backY = atGoal.y - 4.5 * std::cos(goalRad);
	chassis.moveToPoint(backX, backY, 1000, {.forwards = false, .maxSpeed = 60});
	chassis.waitUntilDone();

	// 4. turn 90 degrees left
	chassis.turnToHeading(atGoal.theta - 90, 1000);
	chassis.waitUntilDone();

	// 5. creep forward until the distance sensor sees the stack (gives up after 2 s)
	const std::uint32_t searchStart = pros::millis();
	while (pros::millis() - searchStart < 2000) {
		const std::int32_t d = distanceSensor.get_distance();
		if (d >= 0 && d <= pinAutonStopMm) break;
		drivetrain.powerMotors(35, 35);
		pros::delay(10);
	}
	drivetrain.powerMotors(0, 0);

	// grab the stack and lift it
	claw.setState(ClawState::grabbing);
	claw.update();
	moveLiftTo(liftGroundGrabPosition - 100, 800);
	wait(300);  //Shaved from 500	
	moveLiftTo(1000, 800);
	lift.setState(LiftState::hold);
	lift.update();

	// 6. retrace: back up to the back-off spot, turn to face the goal, drive in
	chassis.moveToPoint(backX - 3 * std::cos(goalRad), backY + 3 * std::sin(goalRad), 2000, {.forwards = false, .maxSpeed = 45});
	chassis.waitUntilDone();
	chassis.turnToHeading(atGoal.theta, 1000);
	chassis.waitUntilDone();
	chassis.moveToPoint(atGoal.x, atGoal.y, 1500, {.maxSpeed = 100, .minSpeed = 60});
	chassis.waitUntilDone();

	// 7. score the stack
	moveLiftTo(450, 500);
	claw.setState(ClawState::releasing);
	claw.update();
	wait(300);
	moveLiftTo(1700, 500);
	lift.setState(LiftState::hold);
	lift.update();
	pivot.setState(PivotState::hold);
	pivot.update();

	//Back off the goal and turn to face the general direction of the toggle
  chassis.moveToPoint(-0.3, 3.7, 500, {.maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.turnToHeading(45, 700); //Shaved from 1000
	chassis.waitUntilDone();

		//Drive forward a little while moving the lift and pivot to match load position
	drivetrain.powerMotors(70, 70);
	lift.setTarget(liftLoaderPosition);
	pivot.setTarget(pivotLoaderPosition);
	const std::uint32_t driveStart = pros::millis();
	while (pros::millis() - driveStart < 600) {   // same 600 ms drive as before
		lift.update();
		pivot.update();
		pros::delay(10);
	}

	//Turn to face the toggle
	drivetrain.powerMotors(127, 0);
	wait(500);		//Shaved from 800
	drivetrain.powerMotors(0, 0);
	drivetrain.setBrakeMode(BrakeMode::Hold);
	
	//Flip the toggle twice
	wait(200);
	toggles.toggleOnce();
	toggles.waitUntilDone();
	toggles.toggleOnce();
	toggles.waitUntilDone();

	//Back off the toggle for safety
	drivetrain.powerMotors(-50, -50);
	wait(300);
	drivetrain.powerMotors(0, 0);

	//End in match load position: finish the lift/pivot move, claw ready to grab
	moveLiftAndPivot(liftLoaderPosition, pivotLoaderPosition, 500);
	lift.setState(LiftState::hold);
	lift.update();
	pivot.setState(PivotState::hold);
	pivot.update();
	claw.setState(ClawState::grabbing);
	claw.update();
}

// Back Side: mirror of the Right Side (x -> -x, heading -> -heading, left <-> right)
void backSideAuton() {
	// hold the preload
	claw.setState(ClawState::off);
	claw.update();

	// 1. drive straight to the goal at 70, raising the pivot on the way
	drivetrain.powerMotors(70, 70);
	moveLiftAndPivot(150, pivotFlatPosition, 400);  // runs while the robot drives (takes ~0.4 s)
	wait(200);
	drivetrain.powerMotors(0, 0);
	const lemlib::Pose atGoal = chassis.getPose();  // remember where the goal is

	// 2. score the preload
	moveLiftTo(50, 500);
	claw.setState(ClawState::releasing);
	claw.update();
	wait(100);
	moveLiftTo(800, 800);                           // up to stack-grab height
	lift.setState(LiftState::hold);
	lift.update();
	claw.setState(ClawState::off);
	claw.update();

	// 3. back off 4.5 inches (straight back, same heading)
	const float goalRad = lemlib::degToRad(atGoal.theta);
	const float backX = atGoal.x - 4.5 * std::sin(goalRad);
	const float backY = atGoal.y - 4.5 * std::cos(goalRad);
	chassis.moveToPoint(backX, backY, 1000, {.forwards = false, .maxSpeed = 60});
	chassis.waitUntilDone();

	// 4. turn 90 degrees RIGHT (mirrored: -90 -> +90)
	chassis.turnToHeading(atGoal.theta + 90, 1000);
	chassis.waitUntilDone();

	// 5. creep forward until the distance sensor sees the stack (gives up after 2 s)
	const std::uint32_t searchStart = pros::millis();
	while (pros::millis() - searchStart < 2000) {
		const std::int32_t d = distanceSensor.get_distance();
		if (d >= 0 && d <= pinAutonStopMm) break;
		drivetrain.powerMotors(35, 35);
		pros::delay(10);
	}
	drivetrain.powerMotors(0, 0);

	// grab the stack and lift it
	claw.setState(ClawState::grabbing);
	claw.update();
	moveLiftTo(liftGroundGrabPosition - 100, 800);
	wait(300);
	moveLiftTo(1000, 800);
	lift.setState(LiftState::hold);
	lift.update();

	// 6. retrace: back up to the back-off spot (aim 3 in short, on the stack side - mirrored), face the goal, drive in
	chassis.moveToPoint(backX + 3 * std::cos(goalRad), backY - 3 * std::sin(goalRad), 2000, {.forwards = false, .maxSpeed = 45});
	chassis.waitUntilDone();
	chassis.turnToHeading(atGoal.theta, 1000);
	chassis.waitUntilDone();
	chassis.moveToPoint(atGoal.x, atGoal.y, 1500, {.maxSpeed = 100, .minSpeed = 60});
	chassis.waitUntilDone();

	// 7. score the stack
	moveLiftTo(450, 500);
	claw.setState(ClawState::releasing);
	claw.update();
	wait(300);
	moveLiftTo(1700, 500);
	lift.setState(LiftState::hold);
	lift.update();
	pivot.setState(PivotState::hold);
	pivot.update();

	// back off the goal and turn toward the toggle (mirrored: x -0.3 -> 0.3, heading 45 -> -45)
	chassis.moveToPoint(0.3, 3.7, 500, {.maxSpeed = 50});
	chassis.waitUntilDone();
	chassis.turnToHeading(-45, 700);
	chassis.waitUntilDone();

	// drive forward a little while moving the lift and pivot to match load position
	drivetrain.powerMotors(70, 70);
	lift.setTarget(liftLoaderPosition);
	pivot.setTarget(pivotLoaderPosition);
	const std::uint32_t driveStart = pros::millis();
	while (pros::millis() - driveStart < 600) {   // same 600 ms drive as the right side
		lift.update();
		pivot.update();
		pros::delay(10);
	}

	// swing to face the toggle (mirrored: right side drives instead of left)
	drivetrain.powerMotors(0, 127);
	wait(500);
	drivetrain.powerMotors(0, 0);
	drivetrain.setBrakeMode(BrakeMode::Hold);

	// flip the toggle twice
	wait(200);
	toggles.toggleOnce();
	toggles.waitUntilDone();
	toggles.toggleOnce();
	toggles.waitUntilDone();

	// back off the toggle for safety
	drivetrain.powerMotors(-50, -50);
	wait(300);
	drivetrain.powerMotors(0, 0);

	// end in match load position: finish the lift/pivot move, claw ready to grab
	moveLiftAndPivot(liftLoaderPosition, pivotLoaderPosition, 500);
	lift.setState(LiftState::hold);
	lift.update();
	pivot.setState(PivotState::hold);
	pivot.update();
	claw.setState(ClawState::grabbing);
	claw.update();
}

void autonomous() {
	if (RUN_RIGHT_SIDE) {
		rightSideAuton();
	} else {
		backSideAuton();
	}
}

void opcontrol() { // Driver control
	// R1 scoring timer (internal - not settings)
	double r1LiftTarget = 0;
	std::uint32_t r1StartTime = 0;
	bool r1Waiting = false;

	lift.holdCurrentPosition();
	pivot.holdCurrentPosition();
	while (true) {
		macros.update();
		
		// Get joysticks
		int leftStick_Y = controller.get_analog(ANALOG_LEFT_Y);
		int rightStick_X = controller.get_analog(ANALOG_RIGHT_X);

		
		// Drive the robot
		drivetrain.simpleArcade(leftStick_Y, rightStick_X);

		// Control the shifter
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
			drivetrain.toggleShifter();
		}

		// Show the drive mode on the controller screen (only when it changes)
		static int shownMode = -1;                    // -1 = nothing shown yet
		static std::uint32_t lastControllerPrint = 0;
		const int mode = static_cast<int>(drivetrain.getShifterState());
		if (mode != shownMode && pros::millis() - lastControllerPrint >= 60) {
			lastControllerPrint = pros::millis();
			const char* text = (drivetrain.getShifterState() == ShifterState::highSpeed)
				? "SPEED   " : "TORQUE  ";
			if (controller.print(0, 0, "%s", text) == 1) {
				shownMode = mode;                     // only mark done if it worked
			}
		}
		
		// Control the lift
		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
			macros.cancel();
			lift.setState(LiftState::up);
		} else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
			macros.cancel();
			lift.setState(LiftState::down);
		} else if (lift.getState() == LiftState::up || lift.getState() == LiftState::down) { // In up or down mode, but no longer pressing the button
			lift.holdCurrentPosition(); // Hold where the manual button was released
		}
		lift.update();

		
		// Control the pivot
		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
			macros.cancel();
			pivot.setState(PivotState::up);
		} else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)) {
			macros.cancel();
			pivot.setState(PivotState::down);
		} else if (pivot.getState() == PivotState::up || pivot.getState() == PivotState::down) { // In up or down mode, but no longer pressing the button
			pivot.holdCurrentPosition(); // Hold where the manual button was released
		}
		pivot.update(); // updates automatic pivot positioning

		
		// Control the claw
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) { // the grab/off toggle
			//macros.cancel();
			if (claw.getState() == ClawState::grabbing) {
				claw.setState(ClawState::off);
			} else {
				claw.setState(ClawState::grabbing);
			}
		} else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) { // the release/off toggle
			//macros.cancel();
			if (claw.getState() == ClawState::releasing) {
				claw.setState(ClawState::off);
			} else {
				// Manual score: release, wait for the claw to let go, then lift up, in case being to low and knock over pin
				macros.cancel();
				claw.setState(ClawState::releasing);
				claw.update();                 							// start releasing right now
				pros::delay(200);              // give the pin time to come out

				// lift up to clear the pin, capped at liftTopPosition
				const double liftNow = lift.getPosition();
				if (std::isfinite(liftNow)) {
					double xTarget = liftNow + liftManualScoreRise;
					if (xTarget > liftTopPosition) xTarget = liftTopPosition; // don't push past the top
					if (xTarget > liftNow) lift.setTarget(xTarget);           // only ever go up
				}
			}
		}
		claw.update(); // Apply button and macro commands to the motor every loop.

		
		
		
		
		// Macro Configuration

		// Scoring Position	
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
			macros.start(liftScoringPosition,pivotFlatPosition,ClawState::grabbing);
		
		// Match Loader Position
		} else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
			macros.start(liftLoaderPosition, pivotLoaderPosition, ClawState::grabbing);
		

		// Score/Release the cup/pin
		// Rises liftR1ScoreRise to clear the pin, capped at liftTopPosition, never goes down
		} else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
			const double liftNow = lift.getPosition();
			r1LiftTarget = std::isfinite(liftNow) ? liftNow + liftR1ScoreRise : lift.getTarget();
			if (r1LiftTarget > liftTopPosition) r1LiftTarget = liftTopPosition; // don't push past the top
			if (std::isfinite(liftNow) && r1LiftTarget < liftNow) r1LiftTarget = liftNow; // never go DOWN to score
			macros.cancel();
			claw.setState(ClawState::releasing);   // claw lets go now
			claw.update();
			lift.setTarget(r1LiftTarget);          // lift starts rising now
			r1StartTime = pros::millis();
			r1Waiting = true;
		}

		// 0.2 s later, the arm (pivot) moves
		if (r1Waiting && pros::millis() - r1StartTime >= r1ArmDelayMs) {
			r1Waiting = false;
			macros.start(r1LiftTarget, pivotReleasePosition, ClawState::releasing);
		}

		// Driver hint: buzz once when a pin shows up in front of the distance sensor
		static bool pinBuzzed = false;
		static std::uint32_t pinLastSeen = 0;
		const std::int32_t pinDistance = distanceSensor.get_distance();
		const bool pinInRange = (pinDistance >= pinBuzzMin && pinDistance <= pinBuzzMax);
		if (pinInRange) {
			pinLastSeen = pros::millis();
			if (!pinBuzzed) {
				controller.rumble(".");   // one short buzz
				pinBuzzed = true;
			}
		} else if (pinBuzzed && pros::millis() - pinLastSeen >= pinRearmMs) {
			pinBuzzed = false;            // pin is really gone - ready for the next one
		}

		// Hold R2 to repeat full cycles; release finishes the current cycle.
		toggles.update(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2));

		
		

		

		// Print arm/lift encoder values
		static std::uint32_t lastDebugPrint = 0;
		if (pros::millis() - lastDebugPrint >= 100) {
			lastDebugPrint = pros::millis();
			
			lemlib::Pose pose = chassis.getPose();
			pros::lcd::print(0, "X: %.1f Y: %.1f H: %.1f",
				pose.x, pose.y, pose.theta);

			const double liftPosition = lift.getPosition();
			if (std::isfinite(liftPosition)) {
				pros::lcd::print(1, "Lift: %.1f / %.1f %s",
					liftPosition, lift.getTarget(),
					lift.atTarget() ? "READY" : "MOVING");
			} else {
				pros::lcd::print(1, "Lift: SENSOR ERR P%d / %.1f",
					std::abs(liftRotationPort), lift.getTarget());
			}

			pros::lcd::print(2, "Pivot: %.1f / %.1f %s",
				pivot.getPosition(), pivot.getTarget(),
				pivot.atTarget() ? "READY" : "MOVING");
			
			ClawState clawState = claw.getState();
			pros::lcd::print(3, "Claw: %s",
				clawState == ClawState::grabbing ? "GRABBING" :
				clawState == ClawState::releasing ? "RELEASING" :
				"OFF");

			pros::lcd::print(4, "Drive: %s | RPM: %.0f",
				drivetrain.getShifterState() == ShifterState::highSpeed
					? "SPEED" : "TORQUE",
				drivetrain.getRPM());

			const std::int32_t distanceMm = distanceSensor.get_distance();
			if (distanceMm >= 0 && distanceMm <= 2000) {
				pros::lcd::print(5, "Distance: %d mm (%.1f in)", distanceMm, distanceMm / 25.4);
			} else {
				pros::lcd::print(5, "Distance: nothing in range");
			}
			
		} // close debug print block
		pros::delay(20); // Yield on every driver-control iteration.
	} // close master while true loop	
}// close operator control function