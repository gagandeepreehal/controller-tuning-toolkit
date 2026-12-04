#pragma once

namespace controller_tuning {

// Stateful longitudinal PID for simulated acceleration in m/s². Use a
// fresh instance for each run and provide the actual simulation timestep.
class PIDController {
public:
    PIDController(double kp, double ki, double kd);

    double Compute(double setpoint_mps, double current_speed_mps, double dt_s);

private:
    double kp_;
    double ki_;
    double kd_;
    double integral_ = 0.0;
    double previous_error_ = 0.0;
};

}  // namespace controller_tuning
