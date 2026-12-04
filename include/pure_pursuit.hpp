#pragma once

#include <cstddef>
#include <optional>
#include <span>

namespace controller_tuning {

struct Waypoint {
    double right_m;
    double forward_m;
};

struct PurePursuitSettings {
    double wheelbase_m;
    double lookahead_gain_s;
    double lookahead_bias_m;
    double steering_gain = 1.0;
    double integral_gain = 0.0;
    double max_steering_rate_rps = 4.0;
    double max_steering_rad = 0.65;
};

struct SteeringResult {
    double steering_rad;
    std::optional<std::size_t> waypoint_index;
};

// Follow a forward-facing trajectory in the current body frame. Positive
// steering turns right. Create a fresh controller for each trajectory run.
class PurePursuit {
public:
    explicit PurePursuit(PurePursuitSettings settings);

    SteeringResult Compute(std::span<const Waypoint> waypoints,
                           double speed_mps, double dt_s);

private:
    PurePursuitSettings settings_;
    double previous_steering_ = 0.0;
    double integral_ = 0.0;
};

}  // namespace controller_tuning
