"""Follow a CSV reference with native Pure Pursuit and a kinematic bicycle."""

from argparse import ArgumentParser
from contextlib import nullcontext
from csv import DictReader, DictWriter
from math import atan2, cos, dist, isfinite, pi, sin, tan
from pathlib import Path

from controller_tuning.harness import Proportional, Step

from .native import add_pursuit_arguments, native_controller, native_pursuit


def read_reference(path):
    reference = []
    with path.open(newline="") as stream:
        reader = DictReader(stream)
        if not {"X", "Y"}.issubset(reader.fieldnames or []):
            raise ValueError("reference CSV must have X and Y columns")
        for row in reader:
            point = float(row["X"]), float(row["Y"])
            if not all(map(isfinite, point)):
                raise ValueError("reference coordinates must be finite")
            if not reference or point != reference[-1]:
                reference.append(point)
    if len(reference) < 2:
        raise ValueError("reference must have at least two distinct points")
    return reference


def body_points(position, heading, candidates):
    x, y = position
    heading_sin, heading_cos = sin(heading), cos(heading)
    for target_x, target_y in candidates:
        dx, dy = target_x - x, target_y - y
        yield dx * heading_sin - dy * heading_cos, dx * heading_cos + dy * heading_sin


def track(args, reference, speed_controller, pursuit):
    x, y = reference[0]
    next_x, next_y = reference[1]
    heading = atan2(next_y - y, next_x - x)
    speed, closest = 0.0, 0
    last = len(reference) - 1
    for index in range(args.max_steps):
        search = range(closest, min(last + 1, closest + 32))
        closest = min(search, key=lambda i: dist((x, y), reference[i]))
        reached = (
            closest == last and dist((x, y), reference[last]) <= args.goal_tolerance
        )
        candidates = reference[closest : closest + 32]
        steering, goal = pursuit.step(
            args.dt, speed, body_points((x, y), heading, candidates)
        )
        goal_x, goal_y = candidates[goal] if goal >= 0 else reference[closest]
        target_speed = args.target_speed if goal >= 0 and not reached else 0.0
        acceleration = speed_controller.step(
            Step(index * args.dt, args.dt, target_speed, speed)
        )
        yield {
            "s_x": x,
            "s_y": y,
            "s_yaw": heading,
            "s_v": speed,
            "east": x,
            "north": y,
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": pi / 2 - heading,
            "cx": goal_x,
            "cy": goal_y,
            "time_s": index * args.dt,
            "steering_rad": steering,
            "target_mps": target_speed,
            "requested_mps2": acceleration,
        }
        if reached:
            return

        # Rear-axle kinematic bicycle with bounded longitudinal acceleration.
        speed = max(0.0, speed + max(-3.0, min(3.0, acceleration)) * args.dt)
        travel = speed * args.dt
        yaw_change = -travel * tan(steering) / args.wheelbase
        x += travel * cos(heading + yaw_change * 0.5)
        y += travel * sin(heading + yaw_change * 0.5)
        heading += yaw_change
    raise ValueError("tracking did not reach the endpoint within --max-steps")


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument(
        "reference", type=Path, help="CSV with X,Y reference coordinates in metres"
    )
    parser.add_argument(
        "--csv", required=True, type=Path, help="Write the controller-state trace"
    )
    parser.add_argument(
        "--native-controller",
        type=Path,
        help="Path to the CMake-built longitudinal PID",
    )
    parser.add_argument("--target-speed", type=float, default=2.0)
    parser.add_argument("--gain", type=float, default=1.0)
    parser.add_argument("--ki", type=float, default=0.0)
    parser.add_argument("--kd", type=float, default=0.0)
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--goal-tolerance", type=float, default=0.35)
    parser.add_argument("--max-steps", type=int, default=10000)
    add_pursuit_arguments(parser, required=True)
    args = parser.parse_args()

    if not all(
        isfinite(value) and value > 0
        for value in (args.dt, args.target_speed, args.goal_tolerance, args.max_steps)
    ):
        parser.error("timestep, speed, goal tolerance, and step count must be positive")
    gains = (args.gain, args.ki, args.kd)
    if not all(map(isfinite, gains)) or (
        not args.native_controller and (args.ki or args.kd)
    ):
        parser.error(
            "gains must be finite and integral/derivative gains require --native-controller"
        )
    if not args.native_controller and args.gain <= 0:
        parser.error("proportional gain must be positive")

    try:
        reference = read_reference(args.reference)
        if args.csv.resolve() == args.reference.resolve():
            raise ValueError("the reference and state CSV must use different paths")
        speed_control = (
            native_controller(args.native_controller, gains)
            if args.native_controller
            else nullcontext(Proportional(args.gain))
        )
        with speed_control as speed_controller, native_pursuit(args) as pursuit:
            samples = track(args, reference, speed_controller, pursuit)
            first = next(samples)
            args.csv.parent.mkdir(parents=True, exist_ok=True)
            with args.csv.open("w", newline="") as output:
                writer = DictWriter(output, fieldnames=first.keys())
                writer.writeheader()
                writer.writerow(first)
                writer.writerows(samples)
    except (OSError, ValueError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    main()
