#pragma once
#include "pros/adi.hpp"
#include "pros/motors.hpp"

enum class BrakeMode {
    Coast,
    Brake,
    Hold
};

enum class ShifterState {
    highTorque,
    highSpeed
};

class Drivetrain {
public:
    Drivetrain(int left1, int left2, int left3, int right1, int right2, int right3, char shifterSolenoidPort);
    void initialize();

    void arcade(double forward, double turn);
    void setBrakeMode(BrakeMode mode);
    void powerMotors(double leftPower, double rightPower);
    void tank(double leftPower, double rightPower);
    void simpleTank(double leftPower, double rightPower);
    void simpleArcade(double forward, double turn);

    void setShifterState(ShifterState);
    ShifterState getShifterState() const;
    void toggleShifter();
    void update();

    void jiggleRobot();
    double getRPM();

private:
    pros::Motor leftFront;
    pros::Motor leftMiddle;
    pros::Motor leftBack;
    pros::Motor rightFront;
    pros::Motor rightMiddle;
    pros::Motor rightBack;
    pros::adi::DigitalOut shifter;

    ShifterState state = ShifterState::highSpeed;

    double prevForward = 0; // Don't edit
    double prevTurn = 0;    // Don't edit
    double slewStep(double current, double target, double accelStep, double decelStep);

    // Lateral (forward / back) rate limit
    double slewLateralAccelSeconds = 0.25; // OK to edit - seconds from stop to full speed
    double slewLateralDecelSeconds = 0.0; // OK to edit - seconds from full speed to stop

    double slewLateralAccel = 127.0 * 0.02 / slewLateralAccelSeconds; // Don't edit - calculated
    double slewLateralDecel = 127.0 * 0.02 / slewLateralDecelSeconds; // Don't edit - calculated

    // Turning rate limit
    double slewTurnAccelSeconds = 0.3; // OK to edit - seconds from no turn to full turn
    double slewTurnDecelSeconds = 0.0; // OK to edit - seconds from full turn to no turn

    double slewTurnAccel = 127.0 * 0.02 / slewTurnAccelSeconds; // Don't edit - calculated
    double slewTurnDecel = 127.0 * 0.02 / slewTurnDecelSeconds; // Don't edit - calculated

    double applyDeadband(double input);
    double applyCubicPowerRamp(double input);
    double applyQuadraticPowerRamp(double input);
    std::pair<double, double> mixForwardAndTurn(double forward, double turn);
    std::pair<double, double> normalizeMotorPowers(double left, double right);
    

    
};
