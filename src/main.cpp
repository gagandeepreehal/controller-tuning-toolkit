#include "longitudinal_pid_controller.hpp"

#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

void usage(std::ostream& output) {
    output << "Usage: controller KP KI KD\n"
              "Read dt_s,target_mps,measured_mps on stdin and write "
              "one acceleration (m/s^2) per row.\n";
}

double parse_gain(const char* argument) {
    const std::string value(argument);
    std::size_t end = 0;
    const double gain = std::stod(value, &end);
    if (end != value.size()) {
        throw std::invalid_argument("invalid gain: " + value);
    }
    return gain;
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        usage(std::cout);
        return 0;
    }
    if (argc != 4) {
        usage(std::cerr);
        return 2;
    }

    try {
        controller_tuning::PIDController controller(
            parse_gain(argv[1]), parse_gain(argv[2]), parse_gain(argv[3]));
        std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
        std::string line;
        while (std::getline(std::cin, line)) {
            std::istringstream sample(line);
            double dt = 0.0;
            double target = 0.0;
            double speed = 0.0;
            char first_delimiter = '\0';
            char second_delimiter = '\0';
            if (!(sample >> dt >> first_delimiter >> target >> second_delimiter >> speed)
                || first_delimiter != ',' || second_delimiter != ','
                || !(sample >> std::ws).eof()) {
                throw std::invalid_argument("expected dt_s,target_mps,measured_mps");
            }
            std::cout << controller.Compute(target, speed, dt) << std::endl;
        }
        if (std::cin.bad()) {
            throw std::runtime_error("could not read stdin");
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "controller: " << error.what() << '\n';
        return 1;
    }
}
