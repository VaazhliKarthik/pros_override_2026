#pragma once

#include <cmath>
#include <algorithm>

class PID {
public:
    PID(double kP, double kI, double kD, double integralRange = 8.0,
        double maxIntegral = 0.0, double derivativeSlew = 0.0)
        : kP(kP), kI(kI), kD(kD),
          integralRange(integralRange),
          maxIntegralAddition(maxIntegral),
          derivativeSlew(derivativeSlew) {}

    /// Feed one new error, get the controller output
    double compute(double error) {
        if (std::fabs(error) < integralRange) {
            integral += error;
            if (maxIntegralAddition > 0.0) {
                integral = std::clamp(integral, -maxIntegralAddition, maxIntegralAddition);
            }
        } else {
            integral = 0.0;
        }

        double derivative = error - prevError;

        if (derivativeSlew > 0.0) {
            derivative = std::clamp(derivative,
                                    prevDerivative - derivativeSlew,
                                    prevDerivative + derivativeSlew);
        }

        prevError = error;
        prevDerivative = derivative;

        return kP * error + kI * integral + kD * derivative;
    }

    void reset() {
        integral = 0.0;
        prevError = 0.0;
        prevDerivative = 0.0;
    }

    void setGains(double p, double i, double d) {
        kP = p; kI = i; kD = d;
    }

    double getIntegral() const { return integral; }

private:
    double kP, kI, kD;
    double integralRange;
    double maxIntegralAddition;
    double derivativeSlew;

    double integral = 0.0;
    double prevError = 0.0;
    double prevDerivative = 0.0;
};