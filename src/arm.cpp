#include "arm.hpp"

#include "pros/rtos.hpp"
#include <cmath>
#include <algorithm>

Arm::Arm(std::initializer_list<std::int8_t> ports,
         pros::v5::MotorGears cartridge,
         double gearRatio_,
         const PID& holdPid,
         double kG_)
    : motors(ports, cartridge),
      gearRatio(gearRatio_),
      pid(holdPid),
      kG(kG_) {

    target = position();
    pros::Task armTask(taskTrampoline, this, "Arm Hold Task");
}

double Arm::position() {
    return motors.get_position() / gearRatio;
}

void Arm::holdHere() {
    setTarget(position());
}

void Arm::setTarget(double degrees) {
    pid.reset();
    target = degrees;
}

void Arm::moveManual(std::int8_t input) {
    if (std::abs(input) > 5) {
        manualMode = true;
        motors.move(input * 120);
        target = position();
    }
}

void Arm::hold() {
    if (manualMode) {
        holdHere();
    }
}

void Arm::waitUntilSettled(double toleranceDeg, std::uint32_t timeoutMs) {
    std::uint32_t start = pros::millis();
    while (!settled(toleranceDeg) && pros::millis() - start < timeoutMs) {
        pros::delay(10);
    }
}

bool Arm::settled(double toleranceDeg) {
    return std::fabs(target - position()) < toleranceDeg;
}

void Arm::taskTrampoline(void* param) {
    static_cast<Arm*>(param)->update();
}

void Arm::update() {
    while (true) {
        if (!manualMode) {
            double error = target - position();
            double out = pid.compute(error);

            double armRad = position() * M_PI / 180.0;
            out += kG * std::cos(armRad);

            out = std::clamp(out, -12000.0, 12000.0);
            motors.move_voltage(static_cast<std::int32_t>(out));
        }

        pros::delay(10);
    }
}