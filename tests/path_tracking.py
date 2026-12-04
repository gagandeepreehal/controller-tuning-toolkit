"""Verify the native controllers can follow a curved synthetic reference."""

from csv import DictReader, writer
from math import cos, dist, pi, sin
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from unittest import TestCase


def main():
    check = TestCase()
    speed_controller, pursuit = sys.argv[1:]
    with TemporaryDirectory() as temp:
        root = Path(temp)
        reference = root / "reference.csv"
        result = root / "state.csv"
        with reference.open("w", newline="") as stream:
            csv_writer = writer(stream)
            csv_writer.writerow(["X", "Y"])
            for index in range(101):
                theta = index * pi / 200
                csv_writer.writerow((10 * sin(theta), 10 * (1 - cos(theta))))

        run = subprocess.run(
            [
                sys.executable,
                "-m",
                "tuning_toolkit.track_path",
                str(reference),
                "--csv",
                str(result),
                "--native-controller",
                speed_controller,
                "--pursuit",
                pursuit,
                "--target-speed",
                "2",
            ],
            capture_output=True,
            text=True,
            check=False,
            timeout=10,
        )
        check.assertEqual(run.returncode, 0, run.stdout + run.stderr)
        with result.open() as stream:
            state = [
                {name: float(value) for name, value in row.items()}
                for row in DictReader(stream)
            ]
        check.assertGreater(len(state), 30)
        check.assertGreater(state[-1]["s_y"], 9.5)
        check.assertLess(dist((state[-1]["s_x"], state[-1]["s_y"]), (10, 10)), 0.4)
        check.assertLess(min(row["steering_rad"] for row in state), -0.1)
        check.assertLess(
            max(abs(dist((0, 10), (row["s_x"], row["s_y"])) - 10) for row in state), 0.4
        )
        print(
            f"Native controllers followed a quarter-circle in {len(state)} simulated steps"
        )


if __name__ == "__main__":
    main()
