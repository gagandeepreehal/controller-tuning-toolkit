"""Generate the original tuning scenarios or replay recorded ENU waypoints."""

from argparse import ArgumentParser
import json
import math
from pathlib import Path
from time import monotonic, sleep

import numpy as np
from scipy.integrate import quad
from scipy.optimize import root_scalar

from .controller_bench_pb2 import Trajectory
from .recording import ego_coordinates, read_poses

WINDOW_SIZE = 7


def parse_arguments():
    """
    Parses command-line arguments.

    Returns
    -------
    Namespace
        Parsed arguments.
    """
    parser = ArgumentParser(description="Trajectory sender script")
    parser.add_argument(
        "-gp",
        "--generate-programatically",
        "--generate-programmatically",
        action="store_true",
        help="Generate Trajectory programmatically using a predefined pattern.",
    )
    parser.add_argument(
        "-o",
        "--output-path",
        help="Directory for position and speed CSVs and plots",
    )
    parser.add_argument(
        "-ij",
        "--input-json-path",
        help="Path to input json file for multipattern trajectory generation",
    )
    parser.add_argument(
        "-im", "--input-mcap-path", help="Path to input MCAP file or directory"
    )
    parser.add_argument(
        "-pf",
        "--publish-fps",
        type=int,
        default=5,
        help="MCAP replay publish rate in Hz. Generated references use the trajectory rate (default: 5)",
    )
    parser.add_argument(
        "-tf",
        "--trajectory-fps",
        type=int,
        default=2,
        help="Trajectory FPS (default: 2)",
    )
    parser.add_argument(
        "-gn",
        "--channel-gps",
        type=str,
        default="gnss",
        help="GPS channel name (default: gnss)",
    )
    parser.add_argument(
        "-m",
        "--mode",
        type=str,
        choices=["velocity", "path", "smooth_path"],
        default="velocity",
        help="Mode of operation for trajectory generation. (default: velocity)",
    )
    parser.add_argument(
        "-t",
        "--generation-time",
        type=int,
        default=3,
        help="Time in seconds for trajectory generation. (default: 3)",
    )
    parser.add_argument(
        "-kl",
        "--keep-looping",
        action="store_true",
        help="Keep publishing trajectory indefinitely. (default: False)",
    )
    parser.add_argument(
        "-pa",
        "--publish-all",
        action="store_true",
        help="Publish the whole trajecytory in one go. (default: False)",
    )
    parser.add_argument(
        "-pd",
        "--publish-dummy",
        action="store_true",
        help="Publish a dummy trajectory at the start. (default: False)",
    )
    parser.add_argument(
        "-v",
        "--initial-velocity",
        type=float,
        default=1.0,
        help="Base velocity for trajectory generation. \
            Ignored if mode is smooth_path (default: 1.0)",
    )
    parser.add_argument(
        "-a",
        "--acceleration",
        type=float,
        default=0.0,
        help="Acceleration value for trajectory generation. \
            Ignored if mode is velocity or smooth_path (default: 0.0)",
    )
    parser.add_argument(
        "-am",
        "--amplitude",
        type=float,
        default=1.0,
        help="Amplitude value for trajectory generation. (default: 1.0)",
    )
    parser.add_argument(
        "-ax",
        "--amplitude-x",
        type=float,
        default=-1.0,
        help="Amplitude value for x axis for eight-shape trajectory generation.",
    )
    parser.add_argument(
        "-ay",
        "--amplitude-y",
        type=float,
        default=-1.0,
        help="Amplitude value for y axis for eight-shape trajectory generation.",
    )
    parser.add_argument(
        "-tp",
        "--trajectory-pattern",
        type=str,
        choices=["circular", "sigmoid", "cubic", "sinusoidal", "eight"],
        help="Specify the trajectory pattern for programmatic generation. Mode: velocity is invalid for pattern: circular (default: cubic)",
        default="cubic",
    )
    parser.add_argument(
        "-n",
        "--negative-pattern",
        action="store_true",
        help="Generate the 'negative' of the pattern when applicable. Currently, \
            clockwise vs counterclockwise when using circular trajectory, \
            or rising vs falling when using sinusoidal/sigmoid trajectory",
    )
    parser.add_argument(
        "-fw",
        "--full-wave",
        action="store_true",
        help="Generate a sin/sigmoid/eight wave that is full wave. (default: False)",
    )
    parser.add_argument(
        "-ds",
        "--angle-deg-start",
        type=float,
        default=0.0,
        help="Angle in degrees for circular trajectory generation. (default: 0.0)",
    )
    parser.add_argument(
        "-de",
        "--angle-deg-end",
        type=float,
        default=90.0,
        help="Angle in degrees for circular trajectory generation. (default: 90.0)",
    )
    parser.add_argument(
        "-swc",
        "--sin-wave-count",
        type=int,
        default=1,
        help="Number of times to repeat the sin wave. (default: 1)",
    )
    parser.add_argument(
        "-es",
        "--extended-sigmoid",
        action="store_true",
        help="Generate a sigmoid wave that is extended. (default: False)",
    )
    parser.add_argument(
        "-c",
        "--cubic-vars",
        type=float,
        nargs=4,
        default=[0.0, 0.0, 0.0, 1.0],
        help="Variables for cubic pattern generation. f(x) = ax^3+bx^2+cx+d. \
            Please give a b c d in order. (default: 0.0 0.0 0.0 1.0)",
    )
    parser.add_argument(
        "--offline", action="store_true", help="Generate or replay without eCAL"
    )
    parser.add_argument("--topic", default="trajectory", help="eCAL trajectory topic")
    parser.add_argument(
        "--discovery-timeout",
        type=float,
        default=0.0,
        help="Wait up to this many seconds for a subscriber",
    )
    parser.add_argument("--plot", action="store_true", help="Display plots")
    return parser.parse_args()


class TrajectoryGenerator:
    """
    Base class for trajectory generators.
    """

    def __init__(self, **kwargs):
        # Set default values for parameters if not provided
        self.fps = max(kwargs.get("fps", 5), 0.01)
        self.time = max(
            kwargs.get("time", (WINDOW_SIZE - 1) / self.fps),
            (WINDOW_SIZE - 1) / self.fps,
        )
        self.num_points = max(WINDOW_SIZE, round(self.fps * self.time))
        self.mode = kwargs.get("mode", "velocity")
        self.initial_velocity = kwargs.get("initial_velocity", 1.0)
        self.acceleration = kwargs.get("acceleration", 0.0)
        self.amplitude = kwargs.get("amplitude", 1.0)
        self.amplitude_x = kwargs.get("amplitude_x", -1.0)
        self.amplitude_y = kwargs.get("amplitude_y", -1.0)

        self.amplitude_x = self.amplitude_x if self.amplitude_x >= 0 else self.amplitude
        self.amplitude_y = self.amplitude_y if self.amplitude_y >= 0 else self.amplitude

        self.negative_pattern = kwargs.get("negative_pattern", False)
        self.angle_deg_start = kwargs.get("angle_deg_start", 90.0)
        self.angle_deg_end = kwargs.get("angle_deg_end", 90.0)
        self.cubic_vars = kwargs.get("cubic_vars", [0.0, 0.0, 0.0, 0.0])
        self.trajectory_pattern = kwargs.get("trajectory_pattern", "cubic")
        self.full_wave = kwargs.get("full_wave", False)
        self.sin_wave_count = kwargs.get("sin_wave_count", 1)
        self.extended_sigmoid = kwargs.get("extended_sigmoid", False)

    def x(self, t):
        raise NotImplementedError("x(t) method must be implemented by subclasses.")

    def y(self, t):
        raise NotImplementedError("y(t) method must be implemented by subclasses.")

    def dx_dt(self, t):
        raise NotImplementedError("dx_dt(t) method must be implemented by subclasses.")

    def dy_dt(self, t):
        raise NotImplementedError("dy_dt(t) method must be implemented by subclasses.")

    def d2x_dt2(self, t):
        raise NotImplementedError(
            "d2x_dt2(t) method must be implemented by subclasses."
        )

    def d2y_dt2(self, t):
        raise NotImplementedError(
            "d2y_dt2(t) method must be implemented by subclasses."
        )

    def get_points(self):
        raise NotImplementedError(
            "get_points() method must be implemented by subclasses."
        )

    def yaw(self, t):
        # Heading is clockwise from north in the ENU transform.
        return np.arctan2(self.dx_dt(t), self.dy_dt(t))

    # Define the arc length integrand for the parametric curve
    def arc_length_integrand(self, t):
        return np.sqrt(self.dx_dt(t) ** 2 + self.dy_dt(t) ** 2)

    # Compute arc length numerically from t1 to t2
    def arc_length(self, t1, t2):
        result, _ = quad(self.arc_length_integrand, t1, t2)
        return result

    # Solve for t2 given t1 and the arc length L
    def find_endpoint(self, t1, L):
        def objective(t2):
            return self.arc_length(t1, t2) - L

        def objective_prime(t2):
            # First derivative of the objective function with respect to t2
            return self.arc_length_integrand(t2)

        def objective_double_prime(t2):
            # Second derivative of the objective function with respect to t2
            numerator = (self.dx_dt(t2) * self.d2x_dt2(t2)) + (
                self.dy_dt(t2) * self.d2y_dt2(t2)
            )
            denominator = np.sqrt(self.dx_dt(t2) ** 2 + self.dy_dt(t2) ** 2)
            return numerator / denominator

        # Use root_scalar to find the root of the objective function
        # Use halley method for faster computation
        sol = root_scalar(
            objective,
            fprime=objective_prime,
            fprime2=objective_double_prime,
            x0=t1,
            method="halley",
        )
        if sol.converged:
            return sol.root
        else:
            raise ValueError("Root finding did not converge.")

    def generate(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        x = np.zeros(self.num_points)
        y = np.zeros(self.num_points)
        yaw = np.zeros(self.num_points) + np.pi / 2  # north is 0 and east is 90 degrees

        points = self.get_points()
        if points.shape[0] != self.num_points:
            raise ValueError(
                f"Invalid number of points: {points.shape[0]} != {self.num_points}"
            )

        if self.mode == "velocity" and self.trajectory_pattern not in [
            "circular",
            "eight",
        ]:
            speeds = self.y(points)
            min_speed = speeds.min()
            speeds = speeds + self.initial_velocity - min(0, min_speed)

            x = np.cumsum(speeds * (1 / self.fps))

        elif self.mode == "path":
            t = np.arange(0, self.num_points) / self.fps
            speeds = (
                self.initial_velocity + self.acceleration * t
            )  # Linear acceleration

            p1 = points[0]
            x[0] = self.x(p1)
            y[0] = self.y(p1)
            yaw[0] = self.yaw(p1)

            for i in range(1, self.num_points):
                L = self.initial_velocity * (
                    t[i] - t[i - 1]
                ) + 0.5 * self.acceleration * (t[i] ** 2 - t[i - 1] ** 2)
                if L < 0:
                    raise ValueError("path acceleration produces negative speed")
                p2 = p1 if L == 0 else self.find_endpoint(p1, L)
                x[i] = self.x(p2)
                y[i] = self.y(p2)
                yaw[i] = self.yaw(p2)
                p1 = p2

        elif self.mode == "smooth_path":
            x = self.x(points)
            y = self.y(points)
            yaw = self.yaw(points)
            if points[-1] < points[0]:
                yaw += np.pi
            arc_lengths = np.array(
                [
                    abs(self.arc_length(points[i], points[i + 1]))
                    for i in range(self.num_points - 1)
                ]
            )
            speeds = arc_lengths * self.fps
            speeds = np.append(speeds, speeds[-1])

        else:
            raise ValueError(
                f"Invalid mode: {self.mode} for {self.trajectory_pattern} trajectory"
            )

        return x - x[0], y - y[0], speeds, yaw


class SinusoidalGenerator(TrajectoryGenerator):
    def x(self, t):
        return t

    def y(self, t):
        if not self.negative_pattern:
            return self.amplitude * np.sin(t)  # y = sin(t)
        else:
            return self.amplitude * (-np.sin(t))  # y = -sin(t)

    def dx_dt(self, t):
        return np.ones_like(t)  # dx/dt = 1

    def dy_dt(self, t):
        if not self.negative_pattern:
            return self.amplitude * np.cos(t)  # dy/dt = cos(t)
        else:
            return self.amplitude * (-np.cos(t))  # dy/dt = -cos(t)

    def d2x_dt2(self, t):
        return np.zeros_like(t)  # d2x/dt2 = 0

    def d2y_dt2(self, t):
        if not self.negative_pattern:
            return self.amplitude * (-np.sin(t))  # d2y/dt2 = -sin(t)
        else:
            return self.amplitude * np.sin(t)  # d2y/dt2 = sin(t)

    def get_points(self):
        waves_count = self.sin_wave_count
        if waves_count < 1:
            raise ValueError("sin-wave-count must be positive")
        end_point = 1 if self.full_wave else 0.5
        points = (
            2
            * np.pi
            * (np.linspace(0, end_point, math.ceil(self.num_points / waves_count)))
        )
        points = np.tile(points, waves_count)[: self.num_points]
        return points


class SigmoidGenerator(TrajectoryGenerator):
    def x(self, t):
        return t

    def y(self, t):
        if not self.negative_pattern:
            return self.amplitude * np.tanh(t)
        else:
            return self.amplitude * (-np.tanh(t))

    def dx_dt(self, t):
        return np.ones_like(t)  # dx/dt = 1

    def dy_dt(self, t):
        if not self.negative_pattern:
            return self.amplitude * (1 - np.tanh(t) ** 2)
        else:
            return self.amplitude * (-(1 - np.tanh(t) ** 2))

    def d2x_dt2(self, t):
        return np.zeros_like(t)  # d2x/dt2 = 0

    def d2y_dt2(self, t):
        if not self.negative_pattern:
            return -2 * self.amplitude * np.tanh(t) * (1 - np.tanh(t) ** 2)
        else:
            return 2 * self.amplitude * np.tanh(t) * (1 - np.tanh(t) ** 2)

    def get_points(self):
        default_len = 6 if self.extended_sigmoid else 3
        start_point = -1 * default_len if self.full_wave else 0
        points = np.linspace(start_point, default_len, self.num_points)
        return points


class CubicGenerator(TrajectoryGenerator):
    def x(self, t):
        return t

    def y(self, t):
        a, b, c, d = self.cubic_vars
        return a * t**3 + b * t**2 + c * t + d

    def dx_dt(self, t):
        return np.ones_like(t)

    def dy_dt(self, t):
        a, b, c, d = self.cubic_vars
        return 3 * a * t**2 + 2 * b * t + c

    def d2x_dt2(self, t):
        return np.zeros_like(t)

    def d2y_dt2(self, t):
        a, b, c, d = self.cubic_vars
        return 6 * a * t + 2 * b

    def get_points(self):
        return np.arange(self.num_points) / self.fps


class CircularGenerator(TrajectoryGenerator):
    def x(self, t):
        return self.amplitude * np.cos(t)

    def y(self, t):
        if not self.negative_pattern:
            return self.amplitude * np.sin(t)
        else:
            return self.amplitude * (-np.sin(t))

    def dx_dt(self, t):
        return self.amplitude * (-np.sin(t))

    def dy_dt(self, t):
        if not self.negative_pattern:
            return self.amplitude * np.cos(t)
        else:
            return self.amplitude * (-np.cos(t))

    def d2x_dt2(self, t):
        return self.amplitude * (-np.cos(t))

    def d2y_dt2(self, t):
        if not self.negative_pattern:
            return self.amplitude * (-np.sin(t))
        else:
            return self.amplitude * np.sin(t)

    def get_points(self):
        points = np.linspace(
            np.radians(self.angle_deg_start),
            np.radians(self.angle_deg_end),
            self.num_points,
        )
        return points


class EightGenerator(TrajectoryGenerator):
    def x(self, t):
        return self.amplitude_x * np.sin(t)

    def y(self, t):
        if not self.negative_pattern:
            return self.amplitude_y * np.sin(t) * np.cos(t)
        else:
            return -self.amplitude_y * np.sin(t) * np.cos(t)

    def dx_dt(self, t):
        return self.amplitude_x * np.cos(t)

    def dy_dt(self, t):
        if not self.negative_pattern:
            return self.amplitude_y * (np.cos(t) ** 2 - np.sin(t) ** 2)
        else:
            return -self.amplitude_y * (np.cos(t) ** 2 - np.sin(t) ** 2)

    def d2x_dt2(self, t):
        return -self.amplitude_x * np.sin(t)

    def d2y_dt2(self, t):
        if not self.negative_pattern:
            return -self.amplitude_y * (4 * np.sin(t) * np.cos(t))
        else:
            return self.amplitude_y * (4 * np.sin(t) * np.cos(t))

    def get_points(self):
        # Generate evenly spaced points in the range [0, 2*pi]
        max_angle = 2 * np.pi if self.full_wave else np.pi
        points = np.linspace(0, max_angle, self.num_points)
        return points


GENERATORS = {
    "circular": CircularGenerator,
    "sigmoid": SigmoidGenerator,
    "cubic": CubicGenerator,
    "sinusoidal": SinusoidalGenerator,
    "eight": EightGenerator,
}


def get_trajectory_data(args):
    base_params = {
        "time": args.generation_time,
        "mode": args.mode,
        "initial_velocity": args.initial_velocity,
        "acceleration": args.acceleration,
        "amplitude": args.amplitude,
        "negative_pattern": args.negative_pattern,
        "angle_deg_start": args.angle_deg_start,
        "angle_deg_end": args.angle_deg_end,
        "cubic_vars": args.cubic_vars,
        "trajectory_pattern": args.trajectory_pattern,
        "full_wave": args.full_wave,
        "sin_wave_count": args.sin_wave_count,
        "extended_sigmoid": args.extended_sigmoid,
        "amplitude_x": args.amplitude_x,
        "amplitude_y": args.amplitude_y,
    }
    patterns = [{}]
    if args.input_json_path:
        with open(args.input_json_path) as file:
            patterns = json.load(file).get("patterns")
        if not isinstance(patterns, list) or not patterns:
            raise ValueError("scenario must contain a nonempty patterns list")

    combined = []
    x_offset = y_offset = 0.0
    for pattern in patterns:
        if not isinstance(pattern, dict):
            raise ValueError("each scenario pattern must be an object")
        params = {**base_params, **pattern, "fps": args.trajectory_fps}
        if params["trajectory_pattern"] not in GENERATORS:
            raise ValueError(f"unknown pattern {params['trajectory_pattern']!r}")
        generator = GENERATORS[params["trajectory_pattern"]](**params)
        x, y, speeds, yaws = generator.generate()
        if np.any(speeds < 0) or not all(
            np.isfinite(series).all() for series in (x, y, speeds, yaws)
        ):
            raise ValueError("scenario produced invalid coordinates or speeds")
        x, y = x + x_offset, y + y_offset
        combined.append((x, y, speeds, yaws))
        x_offset, y_offset = x[-1], y[-1]
    return tuple(np.concatenate(columns) for columns in zip(*combined))


def select_indices(times, start, fps):
    period_ns = round(1_000_000_000 / fps)
    if period_ns < 1:
        raise ValueError("sampling period must be at least one nanosecond")
    indices = []
    next_time = times[start]
    for index in range(start, len(times)):
        if times[index] >= next_time:
            indices.append(index)
            next_time += period_ns
            if next_time <= times[index]:
                next_time = times[index] + period_ns
    return indices


def generated_frames(x, y, speeds, yaws, publish_all):
    count = len(x) if publish_all else WINDOW_SIZE
    for start in range(len(x) - count + 1):
        end = start + count
        ego_x, ego_y = ego_coordinates(x[start:end], y[start:end], yaw=yaws[start])
        yield ego_x[1:], ego_y[1:], speeds[start + 1 : end], None


def recorded_frames(poses, publish_fps, trajectory_fps, publish_all):
    times = np.array([pose[0] for pose in poses], dtype=np.int64)
    coordinates = np.array([pose[1:] for pose in poses])
    for start in select_indices(times, 0, publish_fps):
        selected = select_indices(times, start, trajectory_fps)
        if not publish_all:
            selected = selected[:WINDOW_SIZE]
        if len(selected) < 2 or (not publish_all and len(selected) < WINDOW_SIZE):
            break
        east, north, roll, pitch, yaw = coordinates[selected].T
        x, y = ego_coordinates(east, north, roll[0], pitch[0], yaw[0])
        intervals = np.diff(times[selected]) * 1e-9
        speed = np.hypot(np.diff(east), np.diff(north)) / intervals
        yield x[1:], y[1:], speed, int(times[start])
        if publish_all:
            break


def save_output(output_path, plot, x, y, times, speeds):
    if output_path:
        path = Path(output_path)
        path.mkdir(parents=True, exist_ok=True)
        for suffix, columns, header in (
            ("X_Y", (x, y), "X,Y"),
            ("T_Speed", (times, speeds), "T,Speed"),
        ):
            np.savetxt(
                path / f"{path.resolve().name}{suffix}.csv",
                np.column_stack(columns),
                delimiter=",",
                header=header,
                comments="",
                fmt="%.10g",
            )
    if plot or output_path:
        from matplotlib import pyplot as plt

        for title, x_values, y_values, labels in (
            ("Plot of X vs Y", x, y, ("X (m)", "Y (m)")),
            ("Plot of T vs Speed", times, speeds, ("Time (s)", "Speed (m/s)")),
        ):
            fig, axes = plt.subplots()
            axes.plot(x_values, y_values)
            axes.set(title=title, xlabel=labels[0], ylabel=labels[1])
            axes.grid()
            if output_path:
                fig.savefig(path / f"{title}.png")
        if plot:
            plt.show()
        plt.close("all")


def publish(args, make_frames, fps):
    from .transport import ecal_session, make_publisher, wait_for_subscriber

    with ecal_session("controller-trajectory") as ecal:
        publisher = make_publisher(ecal, args.topic, Trajectory)
        try:
            if args.discovery_timeout:
                wait_for_subscriber(publisher, args.discovery_timeout)
            if args.publish_dummy:
                zeros = np.zeros(WINDOW_SIZE - 1)
                for _ in range(3 * fps):
                    send_frame(publisher, -1, zeros, np.ones_like(zeros), zeros, None)
                    sleep(1 / fps)

            frame_id = 0
            while True:
                previous_id = frame_id
                for x, y, speeds, timestamp in make_frames():
                    tick = monotonic()
                    frame_id += 1
                    send_frame(publisher, frame_id, x, y, speeds, timestamp)
                    sleep(max(0, 1 / fps - (monotonic() - tick)))
                if frame_id == previous_id:
                    raise ValueError(
                        "replay is too short for a trajectory window; try --publish-all"
                    )
                if not args.keep_looping:
                    break
        finally:
            del publisher


def send_frame(publisher, frame_id, x, y, speeds, timestamp):
    message = Trajectory(frame_id=frame_id, is_valid=True, command=Trajectory.FORWARD)
    if timestamp is None:
        message.timestamp.GetCurrentTime()
    else:
        message.timestamp.FromNanoseconds(timestamp)
    for x_m, y_m, speed_mps in zip(x, y, speeds):
        message.points.add(x_m=x_m, y_m=y_m, speed_mps=speed_mps)
    publisher.send(message.SerializeToString())


def main():
    args = parse_arguments()
    if bool(args.input_mcap_path) == args.generate_programatically:
        raise SystemExit("select recorded MCAP or --generate-programmatically")
    if (
        min(args.publish_fps, args.trajectory_fps) <= 0
        or not math.isfinite(args.discovery_timeout)
        or args.discovery_timeout < 0
    ):
        raise SystemExit("rates must be positive and discovery timeout nonnegative")
    try:
        if args.generate_programatically:
            x, y, speeds, yaws = get_trajectory_data(args)
            fps = args.trajectory_fps
            times = np.arange(len(x)) / fps

            def make_frames():
                return generated_frames(x, y, speeds, yaws, args.publish_all)

        else:
            poses = read_poses(args.input_mcap_path, args.channel_gps)
            east, north, roll, pitch, yaw = np.array([pose[1:] for pose in poses]).T
            times = np.array([pose[0] - poses[0][0] for pose in poses]) * 1e-9
            x, y = ego_coordinates(east, north, roll[0], pitch[0], yaw[0])
            speeds = np.r_[
                0.0, np.hypot(np.diff(east), np.diff(north)) / np.diff(times)
            ]
            fps = args.publish_fps

            def make_frames():
                return recorded_frames(
                    poses, fps, args.trajectory_fps, args.publish_all
                )

        save_output(args.output_path, args.plot, x, y, times, speeds)
        if not args.offline:
            publish(args, make_frames, fps)
    except (ValueError, OSError, ImportError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from exc
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
