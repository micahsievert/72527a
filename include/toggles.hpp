#pragma once
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include <cstdint>

class Toggles {
public:
    Toggles(int leftMotor, int rightMotor);
    void initialize();

    void toggleOnce();
    // Blocks until every working motor reaches its cycle target (or the cycle times out).
    void waitUntilDone();
    void update(bool pressed);

private:
    pros::Motor leftMotor;
    pros::Motor rightMotor;
    bool leftInitialized = false;   // has this side been given a starting target yet
    bool rightInitialized = false;
    bool leftActive = false;        // is this side part of the current cycle
    bool rightActive = false;
    bool cycleRunning = false;
    double leftTarget = 0.0;
    double rightTarget = 0.0;
    std::uint32_t cycleStartMs = 0;
};