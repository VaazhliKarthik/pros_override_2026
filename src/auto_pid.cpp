#include "auto_pid.hpp"

#include "motion.hpp"
#include "robot.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>

namespace auto_pid {
namespace {

constexpr std::uint32_t kHoldDurationMs = 2000;
constexpr int kLinearDistanceInches = 6;
constexpr int kTurnDegrees = 15;
constexpr int kMotionTimeoutMs = 3000;
constexpr int kMaxSpeed = 35;
constexpr double kPi = 3.14159265358979323846;
std::atomic<bool> pre_match_window{true};

struct TrialResult {
	bool completed;
	float overshoot;
	float final_error;
};

void show_status(const char* text) {
	const std::int32_t result = robot::controller.set_text(1, 0, text);
	if (result != 1) {
		std::printf("Auto PID display update failed: %d\n", result);
	}
}

bool should_continue() {
	return !pros::competition::is_connected() &&
	       pre_match_window.load() &&
	       !robot::stop_requested.load() &&
	       !robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
}

void stop_drive() {
	motion::chassis.cancelMotion();
	robot::left_motors.brake();
	robot::right_motors.brake();
}

TrialResult test_translation(const lemlib::Pose& start, float distance) {
	const double heading_radians = start.theta * kPi / 180.0;
	const float axis_x = static_cast<float>(std::sin(heading_radians));
	const float axis_y = static_cast<float>(std::cos(heading_radians));
	const float target_x = start.x + axis_x * distance;
	const float target_y = start.y + axis_y * distance;
	float max_progress = 0;

	lemlib::MoveToPointParams params;
	params.maxSpeed = kMaxSpeed;
	motion::chassis.moveToPoint(target_x, target_y, kMotionTimeoutMs, params, true);

	const std::uint32_t start_time = pros::millis();
	while (motion::chassis.isInMotion()) {
		if (!should_continue()) {
			stop_drive();
			return {false, 0, 0};
		}

		const lemlib::Pose pose = motion::chassis.getPose();
		const float progress = (pose.x - start.x) * axis_x + (pose.y - start.y) * axis_y;
		max_progress = std::max(max_progress, progress);

		if (pros::millis() - start_time >= kMotionTimeoutMs) {
			stop_drive();
			return {false, 0, 0};
		}
		pros::delay(10);
	}

	const lemlib::Pose end = motion::chassis.getPose();
	const float final_progress = (end.x - start.x) * axis_x + (end.y - start.y) * axis_y;
	if (pros::millis() - start_time >= kMotionTimeoutMs || final_progress < distance * 0.25F) {
		return {false, 0, 0};
	}
	return {true, std::max(0.0F, max_progress - distance),
	        std::fabs(distance - final_progress)};
}

TrialResult test_turn(float start_heading, float delta) {
	const float target_heading = start_heading + delta;
	float max_overshoot = 0;

	lemlib::TurnToHeadingParams params;
	params.maxSpeed = kMaxSpeed;
	motion::chassis.turnToHeading(target_heading, kMotionTimeoutMs, params, true);

	const std::uint32_t start_time = pros::millis();
	while (motion::chassis.isInMotion()) {
		if (!should_continue()) {
			stop_drive();
			return {false, 0, 0};
		}

		const float heading = motion::chassis.getPose().theta;
		float relative_heading = std::fmod(heading - start_heading + 540.0F, 360.0F) - 180.0F;
		max_overshoot = std::max(max_overshoot, relative_heading - delta);

		if (pros::millis() - start_time >= kMotionTimeoutMs) {
			stop_drive();
			return {false, 0, 0};
		}
		pros::delay(10);
	}

	const float final_heading = motion::chassis.getPose().theta;
	const float final_relative_heading =
	    std::fmod(final_heading - start_heading + 540.0F, 360.0F) - 180.0F;
	if (pros::millis() - start_time >= kMotionTimeoutMs || final_relative_heading < delta * 0.25F) {
		return {false, 0, 0};
	}
	return {true, std::max(0.0F, max_overshoot),
	        std::fabs(delta - final_relative_heading)};
}

float bounded_gain(float gain, float baseline, float multiplier) {
	return std::clamp(gain * multiplier, baseline * 0.5F, baseline * 1.5F);
}

void adjust_lateral_gains(const TrialResult& result) {
	float p = motion::lateral_controller.kP;
	float d = motion::lateral_controller.kD;
	if (result.overshoot > 0.75F) {
		p = bounded_gain(p, motion::lateral_controller.kP, 0.85F);
		d = bounded_gain(d, motion::lateral_controller.kD, 1.15F);
	} else if (result.final_error > 0.75F) {
		p = bounded_gain(p, motion::lateral_controller.kP, 1.1F);
		d = bounded_gain(d, motion::lateral_controller.kD, 0.9F);
	}
	motion::chassis.lateralPID.setGains(p, motion::lateral_controller.kI, d);
}

void adjust_angular_gains(const TrialResult& result) {
	float p = motion::angular_controller.kP;
	float d = motion::angular_controller.kD;
	if (result.overshoot > 3.0F) {
		p = bounded_gain(p, motion::angular_controller.kP, 0.85F);
		d = bounded_gain(d, motion::angular_controller.kD, 1.15F);
	} else if (result.final_error > 3.0F) {
		p = bounded_gain(p, motion::angular_controller.kP, 1.1F);
		d = bounded_gain(d, motion::angular_controller.kD, 0.9F);
	}
	motion::chassis.angularPID.setGains(p, motion::angular_controller.kI, d);
}

void run_calibration() {
	const lemlib::Pose start = motion::chassis.getPose();
	if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.theta)) {
		show_status("Pose invalid");
		return;
	}

	show_status("PID running");
	const TrialResult translation = test_translation(start, kLinearDistanceInches);
	if (!translation.completed || !should_continue()) {
		stop_drive();
		show_status("PID cancelled");
		return;
	}

	lemlib::MoveToPointParams return_params;
	return_params.maxSpeed = kMaxSpeed;
	return_params.forwards = false;
	motion::chassis.moveToPoint(start.x, start.y, kMotionTimeoutMs, return_params, true);
	const std::uint32_t return_started = pros::millis();
	while (motion::chassis.isInMotion()) {
		if (!should_continue() || pros::millis() - return_started >= kMotionTimeoutMs) {
			stop_drive();
			show_status("PID cancelled");
			return;
		}
		pros::delay(10);
	}
	const lemlib::Pose returned = motion::chassis.getPose();
	if (pros::millis() - return_started >= kMotionTimeoutMs ||
	    std::hypot(returned.x - start.x, returned.y - start.y) > 1.5F) {
		stop_drive();
		show_status("Return failed");
		return;
	}

	const float start_heading = motion::chassis.getPose().theta;
	const TrialResult turn = test_turn(start_heading, kTurnDegrees);
	if (!turn.completed || !should_continue()) {
		stop_drive();
		show_status("PID cancelled");
		return;
	}
	motion::chassis.turnToHeading(start_heading, kMotionTimeoutMs, {}, true);
	const std::uint32_t turn_back_started = pros::millis();
	while (motion::chassis.isInMotion()) {
		if (!should_continue() || pros::millis() - turn_back_started >= kMotionTimeoutMs) {
			stop_drive();
			show_status("PID cancelled");
			return;
		}
		pros::delay(10);
	}
	const float final_heading = motion::chassis.getPose().theta;
	const float heading_error =
	    std::fabs(std::fmod(final_heading - start_heading + 540.0F, 360.0F) - 180.0F);
	if (pros::millis() - turn_back_started >= kMotionTimeoutMs || heading_error > 5.0F) {
		stop_drive();
		show_status("Return failed");
		return;
	}
	adjust_lateral_gains(translation);
	adjust_angular_gains(turn);
	motion::chassis.lateralPID.reset();
	motion::chassis.angularPID.reset();
	stop_drive();
	show_status("PID gains ready");
}

} // namespace

void disable() {
	pre_match_window.store(false);
}

void monitor_trigger() {
	bool holding = false;
	bool armed = false;
	std::uint32_t hold_started = 0;

	show_status("CLEAR HOLD Y 2S");
	while (pre_match_window.load() && !pros::competition::is_connected()) {
		const bool y_pressed = robot::controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
		if (y_pressed && !holding) {
			holding = true;
			hold_started = pros::millis();
		} else if (!y_pressed) {
			if (armed) {
				run_calibration();
				return;
			}
			holding = false;
		}

		if (holding && !armed && pros::millis() - hold_started >= kHoldDurationMs) {
			armed = true;
			show_status("Release Y: GO");
		}
		pros::delay(20);
	}
	if (pros::competition::is_connected()) {
		show_status("FMS locked");
	}
}

} // namespace auto_pid
