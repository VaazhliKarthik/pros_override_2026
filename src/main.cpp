#include "main.h"
#include "lemlib/asset.hpp"
#include "blackbox.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "robot.hpp"
#include "motion.hpp"
#include "field.hpp"
#include "tests/test_chassis_stall.hpp"
//#include "pros/api.h"
#include "lemlib/api.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include <algorithm>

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
	autonomous(); // run autonomous code in opcontrol for testing purposes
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
		
arm_moveManual(robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) * 127 -
                      robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) * 127);
        if (!robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) &&
            !robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            robot::Arm.hold();
                }

        pros::delay(10);
    }
}
		} else if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
			robot::claw.move_velocity(-100);
		
		} 
		else {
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
            // print robot location to the brain screen
            //pros::lcd::print(0, "X: %f", motion::chassis.getPose().x); // x
            //pros::lcd::print(1, "Y: %f", motion::chassis.getPose().y); // y
            //pros::lcd::print(2, "Theta: %f", motion::chassis.getPose().theta); // heading

			
			//pros::lcd::print(0, "X: %0.2f Y: %0.2f Theta: %0.2f", motion::chassis.getPose().x, motion::chassis.getPose().y, motion::chassis.getPose().theta);

			const lemlib::Pose estimated_pose = motion::update_ekf_localization();
			pros::lcd::print(0, "EKF X: %.2f Y: %.2f H: %.2f",
			                 estimated_pose.x, estimated_pose.y, estimated_pose.theta);
			pros::lcd::print(1, "GPS X: %.2f Y: %.2f H: %.2f",
			                 robot::gps.get_position().x, robot::gps.get_position().y,
			                 robot::gps.get_heading());


            // delay to save resources
            pros::delay(20);
			
        }
	});



		//create and start the log_to_controller task
	 pros::Task log_to_controller_task_handle(logger::log_to_controller);
	 log_to_controller_task_handle.resume();


	pros::Task inertial_sensors_task_handle(logger::log_inertial_sensors);
	inertial_sensors_task_handle.resume();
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

} // end of initialize()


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
	if (!logger::log_file_created) logger::save_date_to_sd();

	//logger::save_date_to_sd();
}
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

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
 ASSET(red_goal_3_txt);
 // -------------------------------------------------------------------------------------------------- //

// THIS IS THE LEGENDARY AUTONOMOUS CODE, MASTERPIECE OF THE HEAVENS

 // -------------------------------------------------------------------------------------------------- //
void autonomous() {

	robot::arm.move_relative(1000, 100);
	robot::arm.move_relative(000, 100);
	// robot::arm.setTarget(90.0); // hold at 90° through autonomous

	double start_x = motion::chassis.getPose().x;
	double start_y = motion::chassis.getPose().y;

	
// toggle twice
	//robot::left_motors.move_relative(const double position, const std::int32_t velocity);
	//robot::left_motors.move_relative(100, 100);



	TRACE("Autonomous started\n");

	// while(true){
	//TRACE("motion::chassis.getPose().x * robot::mm_to_inch: %f, motion::chassis.getPose().y * robot::mm_to_inch: %f, motion::chassis.getPose().theta: %f\n", motion::chassis.getPose().x * robot::mm_to_inch, motion::chassis.getPose().y * robot::mm_to_inch, motion::chassis.getPose().theta);
	
	//TRACE("robot::gps.get_position().x * robot::mm_to_inch: %f, robot::gps.get_position().y * robot::mm_to_inch: %f, robot::gps.get_heading(): %f\n", robot::gps.get_position().x * robot::mm_to_inch, robot::gps.get_position().y * robot::mm_to_inch, robot::gps.get_heading());
	const double inch_to_m = 0.0254;

	const double inch_to_mm = 25.4;
	const double mm_to_inch = 1.0 / inch_to_mm;
	const double m_to_inch = 1.0 / inch_to_m;

	TRACE("difference in x: %f, difference in y: %f, difference in heading: %f\n", motion::chassis.getPose().x - robot::gps.get_position().x, motion::chassis.getPose().y - robot::gps.get_position().y, motion::chassis.getPose().theta - robot::gps.get_heading());
	if (robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP) and robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
		TRACE("Both UP and DOWN buttons are pressed. Exiting autonomous.\n");
		//return;
		exit(0); // Exit the autonomous function to prevent further execution

	} 

	
	// Define which quadrant you're in based on the GPS theetha
	bool red_left = false;
	bool red_right = false;
	bool blue_left = false;
	bool blue_right = false;


	double gps_theeta = robot::gps.get_heading();


	 if  (45 < gps_theeta && gps_theeta < 135) {
		// (negative x, negative y) red quadrant 1
		red_right = true;
		TRACE("Robot is in red right quadrant %f\n", gps_theeta);
	}

	
	else if (315 < gps_theeta && gps_theeta < 360 || 0 < gps_theeta && gps_theeta < 45) {  
		red_left = true;
		TRACE("Robot is in red left quadrant %f\n", gps_theeta);
	}
	
	else if (135< gps_theeta && gps_theeta < 225) {
		// (positive x, negative y) blue quadrant 1
		blue_left = true;
		TRACE("Robot is in blue left quadrant %f\n", gps_theeta);
	}
	else if (225< gps_theeta && gps_theeta < 315) {
		// (positive x, positive y) blue quadrant 2
		blue_right = true;
		TRACE("Robot is in blue right quadrant %f\n", gps_theeta);
	}
	else {
		const bool incorrect_placement = true;
		TRACE ("GPS not active, exiting autonomous %f\n",  gps_theeta);
		
	}		

	// Quadrant names:
	double new_red_3 = field::red_goal_3[0]*robot::mm_to_inch -1;
	double new_red_2 = field::red_goal_2[0]*robot::mm_to_inch -1;
	double new_blue_2 = field::blue_goal_2[0]*robot::mm_to_inch -1;
	double new_blue_1 = field::blue_goal_1[0]*robot::mm_to_inch -1;
	double new_red_3_y = field::red_goal_3[1]*robot::mm_to_inch -1;
	double new_red_2_y = field::red_goal_2[1]*robot::mm_to_inch -1;
	double new_blue_2_y = field::blue_goal_2[1]*robot::mm_to_inch -1;
	double new_blue_1_y = field::blue_goal_1[1]*robot::mm_to_inch -1;

	if(red_left == true) {
		TRACE("Robot is in red left quadrant %f\n", gps_theeta);

		lemlib::lemlib::Chassis::follow(toggle.txt).draw(0, 0, 100, 100);


		motion::chassis.moveToPoint(start_x, start_y + 5, 350, {false}, false);
		motion::chassis.moveToPoint(start_x, start_y - 5, 500, {false}, false);
		motion::chassis.moveToPoint(start_x, start_y + 5, 350, {false}, false);
		motion::chassis.moveToPoint(start_x, start_y - 5, 350, {false}, false);
		robot::arm.move_relative(1000, 100);
        motion::chassis.setPose(600, 1200, 270);
        auton::q1();
        
}
	}
	if(red_right == true) {
		TRACE("Robot is in red right quadrant %f\n", gps_theeta);
		motion::chassis.moveToPoint(start_x + 5, start_y, 350, {false}, false);
		motion::chassis.moveToPoint(start_x - 5, start_y, 350, {false}, false);
		motion::chassis.moveToPoint(start_x + 5, start_y, 350, {false}, false);
		motion::chassis.moveToPoint(start_x - 5,  start_y , 350, {false}, false);
        motion::chassis.setPose(-600, 1200, 90);
        auton::q2();
	}
	else if(blue_left == true) {
		TRACE("Robot is in blue left quadrant %f\n", gps_theeta);
		motion::chassis.moveToPoint(start_x, start_y + 5, 500, {false}, false);
		motion::chassis.moveToPoint(start_x, start_y - 5, 500, {false}, false);
		motion::chassis.moveToPoint(start_x, start_y + 5, 500, {false}, false);
		motion::chassis.moveToPoint(start_x, start_y - 5, 500, {false}, false);
	    motion::chassis.setPose(-1740, -1490, 45);   // your loader_2_q3 corner
        auton::q3();

	}
	else if(blue_right == true) {
		TRACE("Robot is in blue right quadrant %f\n", gps_theeta);
		motion::chassis.moveToPoint(start_x + 5, start_y, 500, {false}, false);
		motion::chassis.moveToPoint(start_x - 5, start_y, 500, {false}, false);
		motion::chassis.moveToPoint(start_x + 5, start_y, 500, {false}, false);
		motion::chassis.moveToPoint(start_x - 5,  start_y , 500, {false}, false);
		motion::chassis.moveToPoint(new_blue_1, new_blue_1_y, 3000, {false}, false);
        motion::chassis.setPose(600, -1200, 315);
        auton::q4();
	}
}

 
 // HIHI is a company which makes a variety of products, including the HIHI 3D printer. The company was founded in 2015 and is based in Shenzhen, China.