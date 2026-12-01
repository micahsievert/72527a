#include "toggles.hpp"
#include "pros/rtos.hpp"
#include <cmath>

namespace {
constexpr int toggleVelocity = 1000; // RPM.
constexpr double toggleDegrees = 180.0;
constexpr double positionTolerance = 3.0;      // Motor degrees.
constexpr double maxDrift = 45.0;              // If a motor is this far off its target, start fresh from where it is
constexpr std::uint32_t cycleTimeoutMs = 1000; // Give up on a cycle after this long
}

Toggles::Toggles(int leftMotor, int rightMotor)
    : leftMotor(leftMotor), rightMotor(rightMotor) {
}

void Toggles::initialize() {
    leftMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    rightMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    leftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    rightMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
}

void Toggles::toggleOnce() {
    const double leftPosition = leftMotor.get_position();
    const double rightPosition = rightMotor.get_position();

    // Each side joins the cycle only if its motor is responding.
    leftActive = std::isfinite(leftPosition);
    rightActive = std::isfinite(rightPosition);
    if (!leftActive && !rightActive) return; // neither motor responding: nothing to do

    if (leftActive) {
        // First time, or the motor drifted / reset: start fresh from where it actually is
        if (!leftInitialized || std::abs(leftTarget - leftPosition) > maxDrift) leftTarget = leftPosition;
        leftInitialized = true;
        leftTarget += toggleDegrees;
        leftMotor.move_absolute(leftTarget, toggleVelocity);
    }
    if (rightActive) {
        if (!rightInitialized || std::abs(rightTarget - rightPosition) > maxDrift) rightTarget = rightPosition;
        rightInitialized = true;
        rightTarget += toggleDegrees;
        rightMotor.move_absolute(rightTarget, toggleVelocity);
    }

    cycleRunning = true;
    cycleStartMs = pros::millis();
}

void Toggles::waitUntilDone() {
    while (cycleRunning) {
        update(false);
        if (cycleRunning) pros::delay(10);
    }
}

void Toggles::update(bool pressed) {
    if (cycleRunning) {
        bool leftDone = true;   // a side that isn't in this cycle counts as done
        bool rightDone = true;

        if (leftActive) {
            const double leftPosition = leftMotor.get_position();
            if (!std::isfinite(leftPosition)) {
                leftActive = false;                       // dropped out mid-cycle: let the other side finish
            } else if (std::abs(leftTarget - leftPosition) > toggleDegrees + maxDrift) {
                leftMotor.move_velocity(0);               // reset mid-cycle: stop it instead of running away
                leftActive = false;
            } else {
                leftDone = std::abs(leftTarget - leftPosition) <= positionTolerance;
            }
        }

        if (rightActive) {
            const double rightPosition = rightMotor.get_position();
            if (!std::isfinite(rightPosition)) {
                rightActive = false;
            } else if (std::abs(rightTarget - rightPosition) > toggleDegrees + maxDrift) {
                rightMotor.move_velocity(0);
                rightActive = false;
            } else {
                rightDone = std::abs(rightTarget - rightPosition) <= positionTolerance;
            }
        }

        const bool timedOut = pros::millis() - cycleStartMs > cycleTimeoutMs;
        if (timedOut) {
            if (leftActive) leftMotor.move_velocity(0);   // stop and hold where they are
            if (rightActive) rightMotor.move_velocity(0);
            cycleRunning = false;
        } else if (leftDone && rightDone) {
            cycleRunning = false;
        }
    }

    // Queue no extra cycles: release lets the current position move finish.
    if (pressed && !cycleRunning) {
        toggleOnce();
    }
}