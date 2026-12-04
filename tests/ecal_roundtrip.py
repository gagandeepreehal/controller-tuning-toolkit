"""Exercise the protobuf trajectory, simulated controller and recorded MCAP over eCAL."""

from collections import Counter
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from unittest import TestCase
from uuid import uuid4

from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory

ROOT = Path(__file__).resolve().parents[1]
PYTHON = sys.executable


def main():
    check = TestCase()
    with TemporaryDirectory() as temp:
        path = Path(temp) / "roundtrip.mcap"
        prefix = f"controller-bench-{uuid4().hex}"
        trajectory = f"{prefix}/trajectory"
        pose = f"{prefix}/gnss"
        output = f"{prefix}/controller"
        topics = [
            "--trajectory-topic",
            trajectory,
            "--gnss-topic",
            pose,
            "--controller-topic",
            output,
        ]
        env = {**os.environ, "ECAL_DATA": str(ROOT / "examples")}
        recorder = subprocess.Popen(
            [
                PYTHON,
                "-m",
                "tuning_toolkit.record_output",
                "-o",
                str(path),
                "--start-timeout",
                "12",
                *topics,
            ],
            cwd=ROOT,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        native_args = ["--native-controller", sys.argv[1]] if len(sys.argv) > 1 else []
        curved = len(sys.argv) > 2
        if curved:
            native_args.extend(("--pursuit", sys.argv[2]))
        curve = (
            ["-m", "smooth_path", "-tp", "circular", "-am", "12", "-de", "45"]
            if curved
            else []
        )
        worker = subprocess.Popen(
            [
                PYTHON,
                "-m",
                "tuning_toolkit.controller_demo",
                "--dt",
                "0.2",
                "--frames",
                "14",
                "--discovery-timeout",
                "8",
                *topics,
                *native_args,
            ],
            cwd=ROOT,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        try:
            sender = subprocess.run(
                [
                    PYTHON,
                    "-m",
                    "tuning_toolkit.emulate_trajectory",
                    "-gp",
                    "-tf",
                    "5",
                    "-t",
                    "5",
                    "--topic",
                    trajectory,
                    "--discovery-timeout",
                    "9",
                    *curve,
                ],
                cwd=ROOT,
                env=env,
                text=True,
                capture_output=True,
                timeout=20,
            )
            check.assertEqual(sender.returncode, 0, sender.stdout + sender.stderr)
            worker_output = worker.communicate(timeout=16)[0]
            check.assertEqual(worker.returncode, 0, worker_output)
            recorder_output = recorder.communicate(timeout=16)[0]
            check.assertEqual(recorder.returncode, 0, recorder_output)
        finally:
            for process in (worker, recorder):
                if process.poll() is None:
                    process.kill()
                process.communicate()

        with path.open("rb") as stream:
            reader = make_reader(stream, decoder_factories=[DecoderFactory()])
            messages = [
                (channel.topic, message)
                for _, channel, _, message in reader.iter_decoded_messages()
            ]
        counts = Counter(topic for topic, _ in messages)
        for topic in (trajectory, pose, output):
            check.assertGreaterEqual(counts[topic], 10, counts)
        controls = [message for topic, message in messages if topic == output]
        if curved:
            from math import pi

            check.assertAlmostEqual(controls[0].target_mps, 12 * (pi / 4) * 5 / 24)
            check.assertLess(min(message.steering_rad for message in controls), -0.1)
            poses = [message for topic, message in messages if topic == pose]
            check.assertGreater(poses[-1].enu.north_m, 0.3)
        else:
            check.assertAlmostEqual(controls[0].target_mps, 2.0)
        check.assertGreater(controls[-1].measured_mps, controls[0].measured_mps)
        check.assertGreater(controls[-1].measured_mps, 1.7)
        print(f"Verified eCAL protobuf round trip: {counts}")


if __name__ == "__main__":
    main()
