#include "motion.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "robot.hpp"
#include "ekf.hpp"

namespace motion {

	// drivetrain settings
	lemlib::Drivetrain drivetrain(&robot::left_motors, // left motor group
									&robot::right_motors, // right motor group
									11, // 10 inch track width
									lemlib::Omniwheel::NEW_325, // using new 4" omnis
									200, // drivetrain rpm is 360
									2 // horizontal drift is 2 (for now)
		);

	// horizontal tracking wheel encoder
	//pros::Rotation horizontal_encoder(2);
	// vertical tracking wheel encoder
	// THE NEGATIVE SIGN because the roation sensor is mounted in the opposite direction
	pros::Rotation vertical_encoder(-2);
	//pros::adi::Encoder vertical_encoder('C', 'D', true);
	// horizontal tracking wheel
	//lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_275, -5.75);
	// vertical tracking wheel
	lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_325, -5.75);
		// create an imu on port 10
		//pros::Imu imu(9);
	lemlib::OdomSensors sensors(&vertical_tracking_wheel, // vertical tracking wheel 1
								nullptr, // vertical tracking wheel 2
								nullptr, // horizontal tracking wheel 1
								nullptr, // horizontal tracking wheel 2
								&robot::drivetrain_imu // inertial sensor
	);
	// lateral PID controller
	lemlib::ControllerSettings lateral_controller(10.32, // proportional gain (kP)
												0.01, // integral gain (kI)
												1.45, // derivative gain (kD)
												0, // anti windup
												0, // small error range, in inches
												0, // small error range timeout, in milliseconds
												0, // large error range, in inches
												0, // large error range timeout, in milliseconds
												0 // maximum acceleration (slew)
	);

	// angular PID controller
	lemlib::ControllerSettings angular_controller(2.5, // proportional gain (kP)
												0, // integral gain (kI)
												2, // derivative gain (kD)
												0, // anti windup
												0, // small error range, in degrees
												0, // small error range timeout, in milliseconds
												0, // large error range, in degrees
												0, // large error range timeout, in milliseconds
												0 // maximum acceleration (slew)
	);
	// input curve for throttle input during driver control
	lemlib::ExpoDriveCurve throttle_curve(3, // joystick deadband out of 127
										10, // minimum output where drivetrain will move out of 127
										1.019 // expo curve gain
	);

	// input curve for steer input during driver control
	lemlib::ExpoDriveCurve steer_curve(3, // joystick deadband out of 127
									10, // minimum output where drivetrain will move out of 127
									1.019 // expo curve gain
	);

	// create the chassis
	lemlib::Chassis chassis(drivetrain,
							lateral_controller,
							angular_controller,
							sensors,
							&throttle_curve,
							&steer_curve
	);

	/**
 * Re-localization helper for LemLib v0.5.6
 */
 #if 0 // GPS sync to Lemlib, done in KALMAN FILTER
void sync_gps_to_lemlib() {
    // VEX GPS outputs in meters. LemLib tracks in inches (1 meter = 39.3701 inches)
    double gps_x_inches = robot::gps.get_position_x() * 39.3701;
    double gps_y_inches = robot::gps.get_position_y() * 39.3701;
    
    // Get absolute heading in degrees from the GPS
    double gps_heading = robot::gps.get_heading();

    // Instantiate LemLib's specific Pose object
    // Structure: lemlib::Pose(float x, float y, float theta)
    lemlib::Pose current_gps_pose(gps_x_inches, gps_y_inches, gps_heading);

    // Feed it directly into the chassis
    // The second parameter defaults to false (meaning theta is in DEGREES)
    motion::chassis.setPose(current_gps_pose, false); 
}
#endif 
// THE ALL AMAZING ...
// ...KALMAN FILTER


double normalize_heading(double heading) {
    heading = std::fmod(heading, 360.0);
    return heading < 0 ? heading + 360.0 : heading;
}

struct ScalarKalmanFilter {
    bool initialized = false;
    double estimate = 0;
    double covariance = 0;

    double update(double measurement, double process_noise, double measurement_noise) {
        if (!initialized) {
            estimate = measurement;
            covariance = measurement_noise;
            initialized = true;
            return estimate;
        }

        covariance += process_noise;
        const double gain = covariance / (covariance + measurement_noise);
        estimate += gain * (measurement - estimate);
        covariance *= 1.0 - gain;
        return estimate;
    }
};

struct HeadingKalmanFilter {
    bool initialized = false;
    double estimate = 0;
    double covariance = 0;

    double update(double measurement, double process_noise, double measurement_noise) {
        measurement = normalize_heading(measurement);

        if (!initialized) {
            estimate = measurement;
            covariance = measurement_noise;
            initialized = true;
            return estimate;
        }

        covariance += process_noise;
        const double gain = covariance / (covariance + measurement_noise);
        const double difference = std::remainder(measurement - estimate, 360.0);
        estimate = normalize_heading(estimate + gain * difference);
        covariance *= 1.0 - gain;
        return estimate;
    }
};


void sync_kalman_filter_to_lemlib() {
    // Convert GPS position from meters to LemLib's inches.
    const double gps_x_inches = robot::gps.get_position_x() * 39.3701;
    const double gps_y_inches = robot::gps.get_position_y() * 39.3701;

    // Static filters retain their estimates between calls.
    static ScalarKalmanFilter x_filter;
    static ScalarKalmanFilter y_filter;
    static HeadingKalmanFilter heading_filter;

    const double filtered_x = x_filter.update(gps_x_inches, 0.25, 4.0);
    const double filtered_y = y_filter.update(gps_y_inches, 0.25, 4.0);

    // Fuse GPS heading with the IMU heading.
    heading_filter.update(robot::gps.get_heading(), 0.5, 25.0);
    const double filtered_heading =
        heading_filter.update(robot::drivetrain_imu.get_heading(), 0.5, 4.0);

    motion::chassis.setPose(
        lemlib::Pose(filtered_x, filtered_y, filtered_heading),
        false // Heading is in degrees.
    );
}

lemlib::Pose update_ekf_localization() {
	static localization::Ekf ekf;
	constexpr double meters_to_inches = 39.37007874;

	const pros::gps_position_s_t gps_position = robot::gps.get_position();
	return ekf.update(
		chassis.getPose(),
		gps_position.x * meters_to_inches,
		gps_position.y * meters_to_inches,
		robot::drivetrain_imu.get_heading());
}

// ...existing code...

}// namespace motion
// HIHI is a company which makes a variety of products, including the HIHI 3D printer. The company was founded in 2015 and is based in Shenzhen, China.