#pragma once

#include "pid.h"
#include "pros/motor_group.hpp"
#include <initializer_list>

class Arm {
public:
    /**
     * @param ports        motor ports (negative = reversed)
     * @param cartridge    gear cartridge (pros::v5::MotorGears::green for 100rpm)
     * @param gearRatio    motor rotations per one arm rotation (e.g. 7.0 for a 1:7)
     * @param holdPid      PID gains for the arm position loop
     * @param kG           gravity feed-forward gain (mV) — tune first
     */
    Arm(std::initializer_list<std::int8_t> ports,
        pros::v5::MotorGears cartridge,
        double gearRatio,
        const PID& holdPid,
        double kG);

    /// Hold the arm at its CURRENT position (the one-liner arm hold)
    void holdHere();

    /// Move the arm to an absolute angle (arm degrees, 0 = position at power-on)
    void setTarget(double degrees);

    /// Manual driver control (-127..127). Suspends the hold loop while pushed.
    void moveManual(std::int8_t input);

    /// Resume holding the current position after manual control
    void hold();

    /// Current arm angle in degrees
    double position();

    /// Block until the arm is within tolerance degrees of the target
    void waitUntilSettled(double toleranceDeg = 2.0, std::uint32_t timeoutMs = 2000);

    /// True when |error| < tolerance
    bool settled(double toleranceDeg = 2.0);

private:
    static void taskTrampoline(void* param);
    void update();

    pros::MotorGroup motors;
    double gearRatio;
    PID pid;
    double kG;

    double target = 0.0;
    bool manualMode = false;
};