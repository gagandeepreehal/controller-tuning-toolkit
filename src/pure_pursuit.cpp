#include "pure_pursuit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace controller_tuning {

PurePursuit::PurePursuit(PurePursuitSettings settings) : settings_(settings) {
    const double values[] = {
        settings.wheelbase_m, settings.lookahead_gain_s, settings.lookahead_bias_m,
        settings.steering_gain, settings.integral_gain,
        settings.max_steering_rate_rps, settings.max_steering_rad,
    };
    for (double value : values) {
        if (!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument("Pure Pursuit settings must be finite and nonnegative");
        }
    }
    if (settings.wheelbase_m == 0 || settings.lookahead_bias_m == 0
        || settings.max_steering_rate_rps == 0 || settings.max_steering_rad == 0
        || settings.max_steering_rad >= std::numbers::pi / 2) {
        throw std::invalid_argument("invalid wheelbase, lookahead bias or steering bounds");
    }
}

SteeringResult PurePursuit::Compute(std::span<const Waypoint> waypoints,
                                    double speed_mps, double dt_s) {
    if (!std::isfinite(speed_mps) || speed_mps < 0.0
        || !std::isfinite(dt_s) || dt_s <= 0.0) {
        throw std::invalid_argument("speed must be nonnegative and timestep must be positive");
    }
    const double lookahead =
        settings_.lookahead_bias_m + speed_mps * settings_.lookahead_gain_s;
    double nearest_distance = std::numeric_limits<double>::infinity();
    double farthest_distance = 0.0;
    std::optional<std::size_t> nearest;
    std::optional<std::size_t> farthest;
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        const auto point = waypoints[i];
        if (!std::isfinite(point.right_m) || !std::isfinite(point.forward_m)) {
            throw std::invalid_argument("waypoints must be finite");
        }
        if (point.forward_m <= 0.0) {
            continue;
        }
        const double distance = std::hypot(point.right_m, point.forward_m);
        if (distance >= lookahead && distance < nearest_distance) {
            nearest = i;
            nearest_distance = distance;
        }
        if (distance > farthest_distance) {
            farthest = i;
            farthest_distance = distance;
        }
    }

    const auto index = nearest ? nearest : farthest;
    double steering = 0.0;
    if (index) {
        const double distance = nearest ? nearest_distance : farthest_distance;
        const double right = waypoints[*index].right_m;
        const double bound = settings_.max_steering_rad;
        integral_ = std::clamp(integral_ + settings_.integral_gain * dt_s * right, -bound, bound);
        // right / distance is the sine of the heading error.
        steering = std::clamp(settings_.steering_gain
                              * std::atan2(2 * settings_.wheelbase_m * (right / distance), distance)
                              + integral_, -bound, bound);
    }

    const double delta = settings_.max_steering_rate_rps * dt_s;
    previous_steering_ = std::clamp(steering, previous_steering_ - delta, previous_steering_ + delta);
    return {previous_steering_, index};
}

}  // namespace controller_tuning
