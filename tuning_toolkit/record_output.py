"""Record a controller tuning session to self-describing protobuf MCAP."""

from argparse import ArgumentParser
from datetime import datetime
from math import isfinite, pi
from pathlib import Path
from queue import Empty, SimpleQueue
from time import monotonic, time_ns

from mcap_protobuf.writer import Writer

from .controller_bench_pb2 import ControllerOutput, Pose, Trajectory


def record(destination, topics, start_timeout, idle_timeout):
    from .transport import ecal_session, make_subscriber

    messages = SimpleQueue()

    def enqueue(topic, message):
        messages.put((topic, message, time_ns()))

    with ecal_session("controller-tuning-recorder") as ecal:
        subscribers = [
            make_subscriber(ecal, topic, message_type, enqueue)
            for topic, message_type in topics.items()
        ]
        try:
            deadline = monotonic() + start_timeout
            first = None
            while monotonic() < deadline and ecal.ok():
                try:
                    entry = messages.get(
                        timeout=min(0.1, max(0, deadline - monotonic()))
                    )
                except Empty:
                    continue
                if topics[entry[0]] is Trajectory:
                    first = entry
                    break
            if first is None:
                raise TimeoutError(
                    "no trajectory received before the recording start timeout"
                )

            with destination.open("wb") as stream, Writer(stream) as writer:
                write_message(writer, *first)
                deadline = monotonic() + idle_timeout
                while ecal.ok() and monotonic() < deadline:
                    try:
                        entry = messages.get(
                            timeout=min(0.1, max(0, deadline - monotonic()))
                        )
                    except Empty:
                        continue
                    write_message(writer, *entry)
                    if topics[entry[0]] is Trajectory:
                        deadline = monotonic() + idle_timeout
        finally:
            for subscriber in subscribers:
                subscriber.remove_receive_callback()
            subscribers.clear()
            del subscriber


def write_message(writer, topic, message, received_ns):
    published_ns = (
        message.timestamp.ToNanoseconds()
        if message.HasField("timestamp")
        else received_ns
    )
    writer.write_message(
        topic, message, log_time=received_ns, publish_time=published_ns
    )


def write_sample(destination, trajectory_topic, gnss_topic, controller_topic):
    """Write an eastbound straight-line bench example at 5 m/s."""
    epoch_ns = 1_700_000_000_000_000_000
    with destination.open("wb") as stream, Writer(stream) as writer:
        for i in range(41):
            timestamp_ns = epoch_ns + i * 100_000_000
            pose = Pose()
            pose.timestamp.FromNanoseconds(timestamp_ns)
            pose.enu.east_m = i * 0.5
            pose.orientation.yaw_rad = pi / 2
            write_message(writer, gnss_topic, pose, timestamp_ns)

            trajectory = Trajectory(
                frame_id=i + 1, is_valid=True, command=Trajectory.FORWARD
            )
            trajectory.timestamp.CopyFrom(pose.timestamp)
            for j in range(1, 7):
                trajectory.points.add(y_m=j * 0.5, speed_mps=5.0)
            write_message(writer, trajectory_topic, trajectory, timestamp_ns)

            controller = ControllerOutput(
                frame_id=i + 1, target_mps=5.0, measured_mps=5.0
            )
            controller.timestamp.CopyFrom(pose.timestamp)
            write_message(writer, controller_topic, controller, timestamp_ns)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument(
        "-o",
        "--output-path",
        type=Path,
        help="MCAP file or a directory for controller_output.mcap",
    )
    parser.add_argument(
        "--sample", action="store_true", help="Write a synthetic MCAP without eCAL"
    )
    parser.add_argument("--trajectory-topic", default="trajectory")
    parser.add_argument("--gnss-topic", default="gnss")
    parser.add_argument("--controller-topic", default="controller")
    parser.add_argument("--start-timeout", type=float, default=30)
    parser.add_argument("--idle-timeout", type=float, default=1)
    args = parser.parse_args()

    topics = {
        args.trajectory_topic: Trajectory,
        args.gnss_topic: Pose,
        args.controller_topic: ControllerOutput,
    }
    if len(topics) != 3 or not all(topics):
        parser.error("topics must have distinct, nonempty names")
    if not all(
        isfinite(timeout) and timeout > 0
        for timeout in (args.start_timeout, args.idle_timeout)
    ):
        parser.error("start and idle timeouts must be positive")
    path = args.output_path or Path(
        datetime.now().strftime("controller_session_%Y%m%d_%H%M%S")
    )
    destination = (
        path if path.suffix.lower() == ".mcap" else path / "controller_output.mcap"
    )
    try:
        destination.parent.mkdir(parents=True, exist_ok=True)
        if args.sample:
            write_sample(
                destination,
                args.trajectory_topic,
                args.gnss_topic,
                args.controller_topic,
            )
        else:
            record(destination, topics, args.start_timeout, args.idle_timeout)
    except (ValueError, OSError, TimeoutError, ImportError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from exc
    except KeyboardInterrupt:
        return
    print(destination)


if __name__ == "__main__":
    main()
