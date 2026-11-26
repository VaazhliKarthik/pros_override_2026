#pragma once

#include "lemlib/pose.hpp"

#include <cmath>

namespace localization {

/**
 * Small three-state EKF that fuses LemLib odometry with GPS position and IMU
 * heading. Position is in inches and heading is in degrees.
 *
 * Example (call periodically after sensors are calibrated):
 *
 *   static localization::Ekf ekf;
 *   const lemlib::Pose odom = motion::chassis.getPose();
 *   const auto estimate = ekf.update(
 *       odom,
 *       robot::gps.get_position_x() * 39.37007874,
 *       robot::gps.get_position_y() * 39.37007874,
 *       robot::drivetrain_imu.get_heading());
 *
 * GPS coordinates supplied here must first be mapped to the same field origin
 * and axis convention as LemLib. Do not feed the returned estimate into
 * chassis.setPose() every cycle without handling the resulting odometry
 * feedback; use it for telemetry or deliberate relocalization instead.
 */
class Ekf {
public:
    struct Noise {
        // Variance added per update (inches^2 / degrees^2).
        double odom_position = 0.05;
        double odom_heading = 0.25;

        // Measurement variances (inches^2 / degrees^2).
        double gps_position = 25.0;
        double imu_heading = 9.0;
    };

    Ekf() = default;
    explicit Ekf(const Noise& noise) : noise_(noise) {}

    void reset(const lemlib::Pose& initial_pose) {
        state_[0] = initial_pose.x;
        state_[1] = initial_pose.y;
        state_[2] = wrap_degrees(initial_pose.theta);

        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                covariance_[row][col] = 0.0;
            }
        }
        covariance_[0][0] = 9.0;
        covariance_[1][1] = 9.0;
        covariance_[2][2] = 36.0;

        last_odom_ = initial_pose;
        initialized_ = true;
    }

    /**
     * Predict from the latest LemLib pose and correct with sensor readings.
     * Pass NaN for any measurement that is unavailable for this update.
     */
    lemlib::Pose update(const lemlib::Pose& odom_pose,
                        double gps_x_inches,
                        double gps_y_inches,
                        double imu_heading_degrees) {
        if (!initialized_) {
            reset(odom_pose);
        } else {
            state_[0] += static_cast<double>(odom_pose.x - last_odom_.x);
            state_[1] += static_cast<double>(odom_pose.y - last_odom_.y);
            state_[2] = wrap_degrees(
                state_[2] + shortest_angle_delta(last_odom_.theta, odom_pose.theta));

            covariance_[0][0] += noise_.odom_position;
            covariance_[1][1] += noise_.odom_position;
            covariance_[2][2] += noise_.odom_heading;
        }
        last_odom_ = odom_pose;

        correct(0, gps_x_inches, noise_.gps_position);
        correct(1, gps_y_inches, noise_.gps_position);
        correct(2, imu_heading_degrees, noise_.imu_heading, true);

        return lemlib::Pose(static_cast<float>(state_[0]),
                            static_cast<float>(state_[1]),
                            static_cast<float>(state_[2]));
    }

private:
    static double wrap_degrees(double degrees) {
        degrees = std::fmod(degrees, 360.0);
        return degrees < 0.0 ? degrees + 360.0 : degrees;
    }

    static double shortest_angle_delta(double from, double to) {
        return std::remainder(to - from, 360.0);
    }

    void correct(int index, double measurement, double measurement_variance,
                 bool angular = false) {
        if (!std::isfinite(measurement) || !std::isfinite(measurement_variance) ||
            measurement_variance <= 0.0) {
            return;
        }

        double innovation = measurement - state_[index];
        if (angular) {
            innovation = shortest_angle_delta(state_[index], measurement);
        }

        const double innovation_variance =
            covariance_[index][index] + measurement_variance;
        if (innovation_variance <= 0.0) {
            return;
        }

        double gain[3];
        double prior_row[3];
        for (int i = 0; i < 3; ++i) {
            gain[i] = covariance_[i][index] / innovation_variance;
            prior_row[i] = covariance_[index][i];
        }

        for (int i = 0; i < 3; ++i) {
            state_[i] += gain[i] * innovation;
        }
        state_[2] = wrap_degrees(state_[2]);

        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                covariance_[row][col] -= gain[row] * prior_row[col];
            }
        }

        // Reduce floating-point asymmetry in the covariance matrix.
        for (int row = 0; row < 3; ++row) {
            for (int col = row + 1; col < 3; ++col) {
                const double average =
                    0.5 * (covariance_[row][col] + covariance_[col][row]);
                covariance_[row][col] = average;
                covariance_[col][row] = average;
            }
        }
    }

    Noise noise_;
    bool initialized_ = false;
    double state_[3] = {0.0, 0.0, 0.0};
    double covariance_[3][3] = {};
    lemlib::Pose last_odom_{0.0f, 0.0f, 0.0f};
};

} // namespace localization