#include "pure_pursuit.hpp"

#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {

void usage(std::ostream& output) {
    output << "Usage: controller-pursuit WHEELBASE LOOKAHEAD_GAIN LOOKAHEAD_BIAS "
              "[STEERING_GAIN INTEGRAL_GAIN MAX_STEERING_RATE MAX_STEERING]\n"
              "Read dt_s,speed_mps[,right_m,forward_m,...] and write steering_rad,waypoint_index.\n";
}

double parse_number(const char* value) {
    const std::string text(value);
    std::size_t end = 0;
    const double number = std::stod(text, &end);
    if (end != text.size()) {
        throw std::invalid_argument("invalid setting: " + text);
    }
    return number;
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        usage(std::cout);
        return 0;
    }
    if (argc != 4 && argc != 8) {
        usage(std::cerr);
        return 2;
    }
    try {
        controller_tuning::PurePursuitSettings settings{
            parse_number(argv[1]), parse_number(argv[2]), parse_number(argv[3])};
        if (argc == 8) {
            settings.steering_gain = parse_number(argv[4]);
            settings.integral_gain = parse_number(argv[5]);
            settings.max_steering_rate_rps = parse_number(argv[6]);
            settings.max_steering_rad = parse_number(argv[7]);
        }
        controller_tuning::PurePursuit controller(settings);
        std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
        std::vector<controller_tuning::Waypoint> waypoints;
        std::string line;
        while (std::getline(std::cin, line)) {
            std::istringstream csv(line);
            double dt = 0.0;
            double speed = 0.0;
            char comma = '\0';
            if (!(csv >> dt >> comma >> speed) || comma != ',') {
                throw std::invalid_argument("expected dt_s,speed_mps followed by waypoint pairs");
            }
            waypoints.clear();
            while (!(csv >> std::ws).eof()) {
                controller_tuning::Waypoint point{};
                if (!(csv >> comma) || comma != ','
                    || !(csv >> point.right_m >> comma >> point.forward_m) || comma != ',') {
                    throw std::invalid_argument("expected comma-separated waypoint pairs");
                }
                waypoints.push_back(point);
            }
            const auto command = controller.Compute(waypoints, speed, dt);
            std::cout << command.steering_rad << ',';
            if (command.waypoint_index) {
                std::cout << *command.waypoint_index;
            } else {
                std::cout << -1;
            }
            std::cout << std::endl;
        }
        return std::cin.bad() ? 1 : 0;
    } catch (const std::exception& error) {
        std::cerr << "controller-pursuit: " << error.what() << '\n';
        return 1;
    }
}
