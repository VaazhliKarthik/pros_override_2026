#include "motion.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "robot.hpp"

namespace motion {

lemlib::Drivetrain drivetrain(&robot::left_motors,
                              &robot::right_motors,
                              11,
                              lemlib::Omniwheel::NEW_325,
                              200,
                              2);

pros::Rotation vertical_encoder(-2);
lemlib::TrackingWheel vertical_tracking_wheel(
    &vertical_encoder, lemlib::Omniwheel::NEW_325, -5.75);
lemlib::OdomSensors sensors(&vertical_tracking_wheel,
                            nullptr,
                            nullptr,
                            nullptr,
                            &robot::drivetrain_imu);
pros::Rotation horizontal_encoder(3);
lemlib::TrackingWheel horizontal_tracking_wheel(
    &horizontal_encoder, lemlib::Omniwheel::NEW_325, 5.75);


lemlib::ControllerSettings lateral_controller(6.0,
                                               0.0,
                                               20,
                                               0,
                                               0,
                                               0,
                                               0,
                                               0,
                                               0);

lemlib::ControllerSettings angular_controller(1.5,
                                               0,
                                               8,
                                               0,
                                               0,
                                               0,
                                               0,
                                               0,
                                               0);

lemlib::ExpoDriveCurve throttle_curve(3, 10, 1.019);
lemlib::ExpoDriveCurve steer_curve(3, 10, 1.019);

lemlib::Chassis chassis(drivetrain,
                        lateral_controller,
                        angular_controller,
                        sensors,
                        &throttle_curve,
                        &steer_curve);

} // namespace motion
