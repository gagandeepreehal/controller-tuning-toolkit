"""Verify requests complete exactly once against a stateful JSON eCAL worker."""

from csv import DictReader
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from unittest import TestCase
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
STATEFUL_CONTROLLER = """
class Counter:
    def __init__(self):
        self.calls = 0

    def step(self, sample):
        self.calls += 1
        return self.calls

make_controller = Counter
"""


# Drop a real response at the transport boundary after the worker has stepped.
DROP_FIRST_RESPONSE = """
from controller_tuning.__main__ import main
from controller_tuning.transport import EcalController

receive = EcalController._receive
dropped = False

def receive_after_loss(self, *args):
    global dropped
    if not dropped:
        dropped = True
        return
    receive(self, *args)

EcalController._receive = receive_after_loss
main()
"""


def main():
    check = TestCase()
    with TemporaryDirectory() as temp:
        path = Path(temp)
        csv = path / "run.csv"
        (path / "counter_controller.py").write_text(STATEFUL_CONTROLLER)
        env = {
            **os.environ,
            "ECAL_DATA": str(ROOT / "examples"),
            "PYTHONPATH": f"{path}{os.pathsep}{ROOT}",
        }
        command = [sys.executable, "-m", "controller_tuning"]
        topic = f"controller-tuning-json-{uuid4().hex}"
        worker = subprocess.Popen(
            [
                *command,
                "--ecal",
                "worker",
                "--topic",
                topic,
                "--controller",
                "counter_controller:make_controller",
            ],
            cwd=ROOT,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        try:
            run = subprocess.run(
                [
                    sys.executable,
                    "-c",
                    DROP_FIRST_RESPONSE,
                    "--ecal",
                    "client",
                    "--topic",
                    topic,
                    "--csv",
                    str(csv),
                ],
                cwd=ROOT,
                env=env,
                check=False,
                timeout=20,
                capture_output=True,
                text=True,
            )
            check.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            with csv.open() as file:
                requested = [float(row["requested_mps2"]) for row in DictReader(file)]
            check.assertEqual(requested, list(range(1, 101)))
            print("Verified 100 JSON eCAL steps against a stateful worker")
        finally:
            worker.terminate()
            try:
                worker.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                worker.kill()
                worker.communicate()


if __name__ == "__main__":
    main()
