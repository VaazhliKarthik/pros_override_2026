#include "autonomous.hpp"

#include "robot.hpp"
#include "motion.hpp"
#include "field.hpp"

#include "pros/rtos.hpp"
#include <cmath>
#include <algorithm>

namespace auton {

// ===================== EDIT  =====================
int32_t CLAW_OPEN_DEG  = 30;      // claw motor angle = open
int32_t CLAW_CLOSE_DEG = -10;     // claw motor angle = clamped on object
int32_t CLAW_SPEED     = 100;     // claw motor speed

double ARM_PICKUP_DEG  = 20.0;    // arm target putting the claw at ring height
double ARM_CARRY_DEG   = 60.0;    // arm target while driving with a ring
double ARM_SCORE_DEG   = 85.0;    // arm target to drop onto a goal
// =====================================================================

void clawOpen()  { robot::claw.move_absolute(60.0,80); }
void clawClose() { robot::claw.move_absolute(10.0, 80); }

void armPickup() {robot::Arm.setTarget(2.0); robot::Arm.waitUntilSettled(3.0, 800); }
void armCarry()  {robot::Arm.setTarget(60.0);  robot::Arm.waitUntilSettled(3.0, 800); }
void armScore()  { robot::Arm.setTarget(85.0);  robot::Arm.waitUntilSettled(3.0, 800); }

double headingToCenter(double x, double y) {
    double h = std::atan2(-x, -y) * 180.0 / M_PI;
    h = std::fmod(h, 360.0);
    if (h < 0) h += 360.0;
    return h;
}

void pickup(double x, double y, double facingDeg,
            double standoffMm, double timeoutMs) {
    const double rad  = facingDeg * M_PI / 180.0;
    const double ax   = x - std::sin(rad) * standoffMm;   // standoff point
    const double ay   = y - std::cos(rad) * standoffMm;   // behind the target

    motion::chassis.moveToPoint(ax, ay, timeoutMs, {.forwards = true, .maxSpeed = 70}, false);
    motion::chassis.turnToHeading(facingDeg, 700, {}, false);

    clawOpen();
    armPickup();

    motion::chassis.moveToPoint(x, y, 900, {.forwards = true, .maxSpeed = 40}, false);
    pros::delay(120);
    clawClose();
    pros::delay(180);

    armCarry();
    motion::chassis.moveToPoint(ax, ay, 900, {.forwards = false, .maxSpeed = 50}, false);
}

void q1() {   // top-right, blue side
    pickup(field::pin_8_position[0],   field::pin_8_position[1],   headingToCenter(field::pin_8_position[0],   field::pin_8_position[1])   + 180.0);
    pickup(field::blue_goal_1[0],      field::blue_goal_1[1],      headingToCenter(field::blue_goal_1[0],      field::blue_goal_1[1])      + 180.0);
    pickup(field::pin_9_position[0],   field::pin_9_position[1],   headingToCenter(field::pin_9_position[0],   field::pin_9_position[1])   + 180.0);
}

void q2() {   // top-left
    pickup(field::pin_7_position[0],   field::pin_7_position[1],   headingToCenter(field::pin_7_position[0],   field::pin_7_position[1])   + 180.0);
    pickup(field::neutral_goal_4_top[0], field::neutral_goal_4_top[1], headingToCenter(field::neutral_goal_4_top[0], field::neutral_goal_4_top[1]) + 180.0);
    pickup(field::pin_5_position[0],   field::pin_5_position[1],   headingToCenter(field::pin_5_position[0],   field::pin_5_position[1])   + 180.0);
}

void q3() {   // bottom-left, red side
    pickup(field::pin_14_position[0],  field::pin_14_position[1],  headingToCenter(field::pin_14_position[0],  field::pin_14_position[1])  + 180.0);
    pickup(field::red_goal_3[0],       field::red_goal_3[1],       headingToCenter(field::red_goal_3[0],       field::red_goal_3[1])       + 180.0);
    pickup(field::pin_12_position[0],  field::pin_12_position[1],  headingToCenter(field::pin_12_position[0],  field::pin_12_position[1])  + 180.0);
}

void q4() {   // bottom-right
    pickup(field::pin_11_position[0],  field::pin_11_position[1],  headingToCenter(field::pin_11_position[0],  field::pin_11_position[1])  + 180.0);
    pickup(field::neutral_goal_1_right[0], field::neutral_goal_1_right[1], headingToCenter(field::neutral_goal_1_right[0], field::neutral_goal_1_right[1]) + 180.0);
    pickup(field::pin_16_position[0],  field::pin_16_position[1],  headingToCenter(field::pin_16_position[0],  field::pin_16_position[1])  + 180.0);
}

} // namespace auton