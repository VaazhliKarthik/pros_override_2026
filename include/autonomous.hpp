#pragma once

namespace auton {

/// Open / close the claw (tune angles for your claw geometry)
void clawOpen();
void clawClose();

/// Arm presets (tune targets for your arm)
void armPickup();   // claw down at ring height
void armCarry();    // ring held clear of the floor while driving
void armScore();    // raised to drop onto a goal

/// Core grab: approaches (x,y) from `facingDeg`, grabs, lifts, backs off to the standoff.
/// facingDeg: LemLib convention — 0 = +Y (top of field), positive = clockwise.
void pickup(double x, double y,
            double facingDeg,
            double standoffMm = 200.0,
            double timeoutMs = 2500.0);

/// Heading that faces a field position toward the center (0,0)
double headingToCenter(double x, double y);

/// Quadrant routines. Each assumes odometry is calibrated AND the chassis pose
/// has been set (chassis.setPose(...)) to that quadrant's real start BEFORE calling.
void q1();   // top-right (blue side):   x > 0, y > 0
void q2();   // top-left:                x < 0, y > 0
void q3();   // bottom-left (red side):  x < 0, y < 0
void q4();   // bottom-right:            x > 0, y < 0

} // namespace auton