"""Run a simulated controller on the eCAL trajectory topic."""

from argparse import ArgumentParser
from contextlib import nullcontext
from math import cos, isfinite, pi, sin, tan
from pathlib import Path
from queue import Empty, SimpleQueue

from controller_tuning.harness import Proportional, Step

from .controller_bench_pb2 import ControllerOutput, Pose, Trajectory
from .native import add_pursuit_arguments, native_controller, native_pursuit
from .transport import (
    ecal_session,
    make_publisher,
    make_subscriber,
    wait_for_subscriber,
)


def simulate(args, controller, pursuit):
    messages = SimpleQueue()

    def enqueue(_topic, message):
        if (
            message.is_valid
            and message.frame_id > 0
            and message.points
            and all(
                isfinite(point.speed_mps) and point.speed_mps >= 0
                for point in message.points
            )
        ):
            messages.put(message)

    with ecal_session("controller-simulation") as ecal:
        pose_pub = make_publisher(ecal, args.gnss_topic, Pose)
        controller_pub = make_publisher(ecal, args.controller_topic, ControllerOutput)
        subscriber = make_subscriber(ecal, args.trajectory_topic, Trajectory, enqueue)
        try:
            if args.discovery_timeout:
                wait_for_subscriber(pose_pub, args.discovery_timeout)
                wait_for_subscriber(controller_pub, args.discovery_timeout)
            count = 0
            speed = east = north = 0.0
            heading = pi / 2
            while ecal.ok() and (args.frames is None or count < args.frames):
                try:
                    trajectory = messages.get(timeout=args.input_timeout)
                except Empty as exc:
                    raise TimeoutError(
                        "no valid trajectory received before the input timeout"
                    ) from exc

                target = trajectory.points[0].speed_mps
                steering = 0.0
                if pursuit is not None:
                    steering, waypoint = pursuit.step(
                        args.dt,
                        speed,
                        ((point.x_m, point.y_m) for point in trajectory.points),
                    )
                    target = (
                        trajectory.points[waypoint].speed_mps if waypoint >= 0 else 0.0
                    )
                if trajectory.command == Trajectory.STOP:
                    target = 0.0
                result = controller.step(Step(count * args.dt, args.dt, target, speed))
                output = ControllerOutput(
                    frame_id=trajectory.frame_id,
                    target_mps=target,
                    measured_mps=speed,
                    requested_mps2=result,
                    steering_rad=steering,
                )
                output.timestamp.GetCurrentTime()
                controller_pub.send(output.SerializeToString())

                pose = Pose()
                pose.timestamp.CopyFrom(output.timestamp)
                pose.enu.east_m = east
                pose.enu.north_m = north
                pose.orientation.yaw_rad = heading
                pose_pub.send(pose.SerializeToString())

                speed = max(0.0, speed + min(3.0, max(-3.0, result)) * args.dt)
                travel = speed * args.dt
                yaw_change = (
                    travel * tan(steering) / args.wheelbase
                    if pursuit is not None
                    else 0.0
                )
                east += travel * sin(heading + yaw_change * 0.5)
                north += travel * cos(heading + yaw_change * 0.5)
                heading += yaw_change
                count += 1
            print(f"Simulated {count} trajectory frames")
        finally:
            subscriber.remove_receive_callback()
            del subscriber, pose_pub, controller_pub


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory-topic", default="trajectory")
    parser.add_argument("--gnss-topic", default="gnss")
    parser.add_argument("--controller-topic", default="controller")
    parser.add_argument(
        "--native-controller", type=Path, help="Path to the CMake-built controller"
    )
    parser.add_argument("--gain", type=float, default=1.0, help="Proportional gain")
    parser.add_argument("--ki", type=float, default=0.0, help="Native integral gain")
    parser.add_argument("--kd", type=float, default=0.0, help="Native derivative gain")
    parser.add_argument(
        "--dt", type=float, default=0.2, help="Fixed simulation timestep in seconds"
    )
    parser.add_argument(
        "--frames", type=int, help="Exit after processing this many trajectories"
    )
    parser.add_argument("--input-timeout", type=float, default=12.0)
    parser.add_argument("--discovery-timeout", type=float, default=0.0)
    add_pursuit_arguments(parser)
    args = parser.parse_args()

    gains = (args.gain, args.ki, args.kd)
    topics = (args.trajectory_topic, args.gnss_topic, args.controller_topic)
    if len(set(topics)) != 3 or not all(topics):
        parser.error("topics must have distinct, nonempty names")
    if not all(
        isfinite(value)
        for value in (*gains, args.dt, args.input_timeout, args.discovery_timeout)
    ):
        parser.error("gains, timestep and timeouts must be finite")
    if min(args.dt, args.input_timeout) <= 0 or args.discovery_timeout < 0:
        parser.error(
            "timestep and input timeout must be positive and discovery timeout nonnegative"
        )
    if args.frames is not None and args.frames <= 0:
        parser.error("frame count must be positive")
    if not args.native_controller and (args.ki or args.kd):
        parser.error("--ki and --kd require --native-controller")

    try:
        speed_control = (
            native_controller(args.native_controller, gains)
            if args.native_controller
            else nullcontext(Proportional(args.gain))
        )
        steering_control = native_pursuit(args) if args.pursuit else nullcontext()
        with speed_control as controller, steering_control as pursuit:
            simulate(args, controller, pursuit)
    except (OSError, ImportError, ValueError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from exc
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
