"""Stream simulation samples through the CMake-built controller executables."""

from contextlib import contextmanager
from pathlib import Path
from subprocess import PIPE, Popen, TimeoutExpired


def exchange(process, fields):
    process.stdin.write(",".join(map(str, fields)) + "\n")
    process.stdin.flush()
    answer = process.stdout.readline()
    if not answer:
        raise RuntimeError("native controller stopped before replying")
    return answer


class NativePursuit:
    def __init__(self, process):
        self.process = process

    def step(self, dt, speed, points):
        fields = [dt, speed]
        for right, forward in points:
            fields.extend((right, forward))
        steering, index = exchange(self.process, fields).split(",")
        return float(steering), int(index)


def add_pursuit_arguments(parser, *, required=False):
    parser.add_argument(
        "--pursuit",
        type=Path,
        required=required,
        help="Path to the CMake-built controller-pursuit",
    )
    parser.add_argument("--wheelbase", type=float, default=2.5)
    parser.add_argument("--lookahead-gain", type=float, default=1.0)
    parser.add_argument("--lookahead-bias", type=float, default=1.0)
    parser.add_argument("--steering-gain", type=float, default=1.0)
    parser.add_argument("--steering-integral-gain", type=float, default=0.0)
    parser.add_argument("--max-steering-rate", type=float, default=4.0)
    parser.add_argument("--max-steering", type=float, default=0.65)


@contextmanager
def native_pursuit(args):
    settings = (
        args.wheelbase,
        args.lookahead_gain,
        args.lookahead_bias,
        args.steering_gain,
        args.steering_integral_gain,
        args.max_steering_rate,
        args.max_steering,
    )
    with native_process(args.pursuit, settings) as process:
        yield NativePursuit(process)


class NativePid:
    def __init__(self, process):
        self.process = process

    def step(self, sample):
        return float(
            exchange(
                self.process, (sample.dt_s, sample.target_mps, sample.measured_mps)
            )
        )


@contextmanager
def native_process(path, arguments):
    with Popen(
        [str(path.resolve()), *map(str, arguments)], stdin=PIPE, stdout=PIPE, text=True
    ) as process:
        try:
            yield process
        finally:
            process.stdin.close()
            try:
                process.wait(timeout=3)
            except TimeoutExpired:
                process.kill()
                process.wait()


@contextmanager
def native_controller(path, gains):
    with native_process(path, gains) as process:
        yield NativePid(process)
