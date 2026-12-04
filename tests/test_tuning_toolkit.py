"""Test the standalone scenario, replay and visualization workflow."""

import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ToolkitTest(unittest.TestCase):
    def run_tool(self, tool, *args):
        result = subprocess.run(
            [sys.executable, "-m", f"tuning_toolkit.{tool}", *map(str, args)],
            cwd=ROOT,
            check=False,
            text=True,
            capture_output=True,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_original_constant_speed_preset_exports_csv(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.run_tool(
                "emulate_trajectory",
                "-gp",
                "-ij",
                ROOT / "tuning_toolkit/params/params_const_velocity.json",
                "--offline",
                "-o",
                tmp,
                "-tf",
                "5",
            )
            prefix = Path(tmp).name
            with (Path(tmp) / f"{prefix}T_Speed.csv").open() as file:
                samples = list(csv.DictReader(file))
            self.assertGreater(len(samples), 20)
            self.assertAlmostEqual(float(samples[1]["T"]), 0.2)
            self.assertTrue(
                all(math.isclose(float(row["Speed"]), 7.0) for row in samples)
            )

    def test_circular_trajectory_points_forward_in_ego_coordinates(self):
        from tuning_toolkit.emulate_trajectory import (
            CircularGenerator,
            generated_frames,
        )

        for end in (90, -90):
            with self.subTest(end=end):
                generator = CircularGenerator(
                    mode="smooth_path",
                    fps=5,
                    time=4,
                    amplitude=5,
                    angle_deg_start=0,
                    angle_deg_end=end,
                )
                x, y, speeds, yaws = generator.generate()
                points_x, points_y, _, _ = next(
                    generated_frames(x, y, speeds, yaws, False)
                )
                self.assertGreater(points_y[0], 0.35)
                self.assertLess(abs(points_x[0]), 0.025)

    def test_synthetic_mcap_pose_replay_and_visualization(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = Path(tmp) / "poses.mcap"
            self.run_tool("record_output", "--sample", "-o", record)
            self.assertGreater(record.stat().st_size, 512)
            self.run_tool("emulate_trajectory", "-im", record, "--offline", "-o", tmp)
            csv_path = Path(tmp) / f"{Path(tmp).name}X_Y.csv"
            self.assertTrue(csv_path.exists())
            with csv_path.open() as file:
                samples = list(csv.DictReader(file))
            self.assertGreater(len(samples), 6)
            self.assertTrue(all(abs(float(row["X"])) < 1e-5 for row in samples))
            self.assertAlmostEqual(float(samples[1]["Y"]), 0.5)
            output = Path(tmp) / "comparison.png"
            self.run_tool("visualizer", "-igc", csv_path, "-itm", record, "-o", output)
            self.assertGreater(output.stat().st_size, 1024)


if __name__ == "__main__":
    unittest.main()
