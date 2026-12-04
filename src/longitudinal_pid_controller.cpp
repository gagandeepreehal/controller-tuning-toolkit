#include "longitudinal_pid_controller.hpp"

#include <cmath>
#include <stdexcept>

namespace controller_tuning {

PIDController::PIDController(double kp, double ki, double kd)
    : kp_(kp), ki_(ki), kd_(kd) {
    if (!std::isfinite(kp_) || !std::isfinite(ki_) || !std::isfinite(kd_)) {
        throw std::invalid_argument("PID gains must be finite");
    }
}

double PIDController::Compute(double setpoint_mps, double current_speed_mps, double dt_s) {
    if (!std::isfinite(dt_s) || dt_s <= 0.0) {
        throw std::invalid_argument("simulation timestep must be finite and positive");
    }
    if (!std::isfinite(setpoint_mps) || !std::isfinite(current_speed_mps)) {
        throw std::invalid_argument("setpoint and current speed must be finite");
    }

    const double error = setpoint_mps - current_speed_mps;
    const double integral = integral_ + error * dt_s;
    const double derivative = (error - previous_error_) / dt_s;
    const double output = kp_ * error + ki_ * integral + kd_ * derivative;
    if (!std::isfinite(output)) {
        throw std::overflow_error("PID acceleration is not finite");
    }

    integral_ = integral;
    previous_error_ = error;
    return output;
}

}  // namespace controller_tuning
