#include "main.h"
#include "auto_pid.hpp"
#include "blackbox.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "robot.hpp"
#include "motion.hpp"
#include "tests/test_chassis_stall.hpp"
//#include "pros/api.h"
#include "lemlib/api.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include <algorithm>
#include <cmath>

namespace {

const char* field_quadrant(double heading) {
	if (heading > 45 && heading < 135) return "Red right";
	if ((heading > 315 && heading < 360) || (heading > 0 && heading < 45)) return "Red left";
	if (heading > 135 && heading < 225) return "Blue left";
	if (heading > 225 && heading < 315) return "Blue right";
	return "Unknown";
}

} // namespace

namespace Wall_e{



void lift_weight() {
	double claw_position;
	double arm_position;
	robot::arm_left.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	robot::arm_right.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	//robot::controller.set_text(0, 0, "Arm logging");
	robot::controller.clear_line(1);
	robot::controller.clear_line(2);

	robot::claw_gripper.move_velocity(90);

	while (!robot::stop_requested.load()) {
				int throttle = -robot::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = -robot::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

		robot::claw_gripper.move_velocity(90);

		if (robot::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)> 5) {
			//robot::arm_left.move_velocity(50);
			//robot::arm_right.move_velocity(50);
			//robot::arm.move_velocity(50);
			robot::arm.move_velocity(100);
			TRACE("arm position %f \n", robot::arm.get_position(0));

		} else if (robot::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y) < -5) {
			//robot::arm_left.move_velocity(50);
			//robot::arm_right.move_velocity(50);
			robot::arm.move_velocity(-100);
			TRACE("arm position %f \n", robot::arm.get_position(0));

		} else {
			//robot::arm_left.move_velocity(0);
			//robot::arm_right.move_velocity(0);
			robot::arm.move_velocity(0);
			TRACE("arm position %f \n", robot::arm.get_position(0));
		}

		if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
			robot::wrist.move_velocity(100);
		} else if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
			robot::wrist.move_velocity(-100);
		} else {
			robot::wrist.move_velocity(0);
			robot::wrist.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			robot::wrist.brake();
		}

		if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
			robot::claw.move_velocity(100);
		} else if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
			robot::claw.move_velocity(-100);
			 claw_position = robot::claw.get_position();
			 TRACE("Claw position: %f\n", claw_position);
		} else {
			robot::claw.move_velocity(0);
			robot::claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			robot::claw.brake();
			 claw_position = robot::claw.get_position();
			TRACE("Claw position @ not pressed: %f\n", claw_position);
		}



		
#if 0
		FILE* file = std::fopen(logger::file_name, "a");
		if (file != nullptr) {
			std::fprintf(file, "%.3f,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.3f,%.3f,%.3f\n",
			             pros::millis() / 1000.0, robot::arm_left.get_position(), robot::arm_left.get_actual_velocity(),
			             robot::arm_left.get_torque(), robot::arm_left.get_power(), robot::arm_left.get_current_draw() / 1000.0,
			             robot::arm_right.get_position(), robot::arm_right.get_actual_velocity(), robot::arm_right.get_torque(),
			             robot::arm_right.get_power(), robot::arm_right.get_current_draw() / 1000.0);
			std::fclose(file);
		}
#endif
		pros::delay(10);

	}
}



} // namespace Wall_e


// void opcontrol() {
//     // loop forever
//     while (true) {
//         // get left y and right x positions
//         int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
//         int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);



//         // delay to save resources
//         pros::delay(25);
//     }
// }



void opcontrol() {
	auto_pid::disable();
	// Once X has halted the application, do not restart driver-control tasks.
	if (robot::stop_requested.load()) return;
	
	//create and start the lift_weight task
	//pros::Task lift_weight_task_handle(Wall_e::lift_weight);
	//lift_weight_task_handle.resume();



//    // loop forever
    while (!robot::stop_requested.load()) {
		if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
			robot::stop_requested.store(false); ///////!!!!!!!!!!
			break;
		}

        // get left y and right x positions
		int throttle = robot::controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
		int turn = robot::controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

		// arm up/down control
		if (robot::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y) > 0) {
			robot::arm.move_velocity(100);
		} else if (robot::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y) < 0) {
			robot::arm.move_velocity(-100);
		} else {
			robot::arm.move_velocity(1);
			robot::arm.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			robot::arm.brake();
		}

		if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
			robot::claw.move_velocity(100);
		} else if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
			robot::claw.move_velocity(-100);
		} else {
			robot::claw.move_velocity(0);
			robot::claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			robot::claw.brake();
		}

        // move the robot
        //motion::chassis.curvature(turn, throttle);

		
		//move the robot using arcade drive
		motion::chassis.arcade(throttle, turn);

    }

}




/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	TRACE("Entering initialize\n");
	// initialize the controller
	robot::controller.clear();

	//Do not initialize this if the robot is connected to the competition control system
	if (! pros::competition::is_connected()) {
		logger::load_recent_date();
		logger::edit_date_screen();
		if (!logger::log_file_created) logger::save_date_to_sd();
	}

	TRACE("Start callibration\n");
	robot::calibrate_sensors();
	pros::lcd::initialize(); // initialize brain screen
	
    // print position to brain screen
    pros::Task screen_task([&]() {
		while (!robot::stop_requested.load()) {
			const pros::gps_position_s_t gps_position = robot::gps.get_position();
			const double gps_heading = robot::gps.get_heading();
			pros::lcd::print(1, "GPS X: %.2f Y: %.2f H: %.2f",
			                 gps_position.x, gps_position.y, gps_heading);
			pros::lcd::print(2, "Field: %s", field_quadrant(gps_heading));

            // delay to save resources
            pros::delay(20);
			
        }
	});



		//create and start the log_to_controller task
	 pros::Task log_to_controller_task_handle(logger::log_to_controller);
	 log_to_controller_task_handle.resume();


	pros::Task inertial_sensors_task_handle(logger::log_inertial_sensors);
	inertial_sensors_task_handle.resume();

	pros::Task auto_pid_task_handle(auto_pid::monitor_trigger);
	auto_pid_task_handle.resume();
	#if 0
	pros::Task sd_logger_arm_task_handle([&]() {
		logger::Data_logger_to_sd log_arm_to_sd("arm_log");
		while (true) {
			log_arm_to_sd.save_arm_to_sd();
			pros::delay(100); // Log every 100 ms
		}
	});
	sd_logger_arm_task_handle.resume();
	#endif
	lemlib::Pose pose = motion::chassis.getPose();
	motion::chassis.setPose(-70,0,0);


} // end of initialize()



//} // end of initialize()


/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
	TRACE("Entering disabled\n");
	if (robot::stop_requested.load()) return;
	// run Torque test opcontrol when disabled
	//tester::test_opcontrol();
	
	logger::load_recent_date();
	logger::edit_date_screen();
/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() ;{
	TRACE("Entering disabled\n");
	if (robot::stop_requested.load()) return;
	// run Torque test opcontrol when disabled
	//tester::test_opcontrol();
	
	logger::load_recent_date();
	logger::edit_date_screen();
	if (!logger::log_file_created) logger::save_date_to_sd();

	//logger::save_date_to_sd();
} }
/* disabled() is implemented above. */

/*
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {

}
/* competition_initialize() is implemented above. */

void autonomous() {
	//auto_pid::disable();
	bool red_right = false;
	bool red_left = false;
	bool blue_left = false;
	bool blue_right = false;
	lemlib::Pose pose = motion::chassis.getPose();

	if (!std::isfinite(pose.theta)) {
		TRACE("Autonomous stopped: invalid chassis heading\n");
		return;
	}

	const double heading = std::fmod(pose.theta + 360.0, 360.0);
	if (heading > 45.0 && heading <= 135.0) {
		red_right = true;
		TRACE("Autonomous start pose: red right\n");
	} else if (heading > 315.0 || heading <= 45.0) {
		red_left = true;
		TRACE("Autonomous start pose: red left\n");
	} else if (heading > 135.0 && heading <= 225.0) {
		blue_left = true;
		TRACE("Autonomous start pose: blue left\n");
	} else if (heading > 225.0 && heading <= 315.0) {
		blue_right = true;
		TRACE("Autonomous start pose: blue right\n");
	}

	TRACE("Autonomous start pose: %s\n", 
		red_right ? "red right" : 
		red_left ? "red left" : 
		blue_left ? "blue left" : "blue right");
const pros::gps_position_s_t gpsPose = robot::gps.get_position();
const double heading_1 = robot::gps.get_heading();
if (1==1) {
	printf("GPS x=%.2f m, y=%.2f m, heading=%.1f deg\n",
		   gpsPose.x, gpsPose.y, heading_1);
	TRACE("GPS x=%.2f m, y=%.2f m, heading=%.1f deg\n",
		   gpsPose.x, gpsPose.y, heading_1);
}

    // Read the robot's current position and heading
    lemlib::Pose currentPose = motion::chassis.getPose();

    // Convert the heading from degrees to radians
    const double angleRadians =
        currentPose.theta * (M_PI / 180.0);

    // Calculate a point 10 inches in front of the robot
    const float targetX =
        currentPose.x + 10.0f * std::cos(angleRadians);

    const float targetY =
        currentPose.y + 10.0f * std::sin(angleRadians);

    // Move to that point, waiting for the move to finish
    motion::chassis.moveToPoint(
        targetX,
        targetY,
        3000, // timeout: 3 seconds
        {},
        false  // false means this call waits until movement finishes
    );

  //S
  //motion::chassis.moveToPoint(0, -48, 1000, {}, false);



}



