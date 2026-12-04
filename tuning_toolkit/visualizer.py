"""Compare recorded GNSS, controller state and generated trajectories."""

from argparse import ArgumentParser
from csv import DictReader
from pathlib import Path

import numpy as np

from .recording import ego_coordinates, read_poses


def read_csv_paths(path):
    with Path(path).open(newline="") as input_file:
        reader = DictReader(input_file)
        fields = set(reader.fieldnames or [])
        rows = list(reader)
    if not rows:
        raise ValueError(f"{path} has no samples")

    def columns(*names):
        return np.array([[float(row[name]) for name in names] for row in rows]).T

    if {"X", "Y"} <= fields:
        return {"CSV path": columns("X", "Y")}

    paths = {}
    if {"s_x", "s_y"} <= fields:
        paths["Controller state"] = columns("s_x", "s_y")
    if {"cx", "cy"} <= fields:
        paths["Desired state"] = columns("cx", "cy")
    if {"east", "north", "roll", "pitch", "yaw"} <= fields:
        east, north, roll, pitch, yaw = columns("east", "north", "roll", "pitch", "yaw")
        paths["Recorded position"] = ego_coordinates(
            east, north, roll[0], pitch[0], yaw[0]
        )
    if not paths:
        raise ValueError(f"{path} has no recognized coordinate columns")
    return paths


def mcap_path(path, topic):
    east, north, roll, pitch, yaw = np.array(
        [pose[1:] for pose in read_poses(path, topic)]
    ).T
    return ego_coordinates(east, north, roll[0], pitch[0], yaw[0])


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("-ig", "--input-ground-truth-mcap")
    parser.add_argument("-igc", "--input-ground-truth-csv")
    parser.add_argument("-itm", "--input-test-data-mcap")
    parser.add_argument("-itc", "--input-test-data-csv")
    parser.add_argument("-cg", "--channel-ground-truth", default="gnss")
    parser.add_argument("-ct", "--channel-test-data", default="gnss")
    parser.add_argument(
        "-o", "--output-path", type=Path, help="Save a PNG instead of displaying it"
    )
    args = parser.parse_args()

    if not (args.input_ground_truth_csv or args.input_ground_truth_mcap):
        parser.error("select ground-truth CSV or MCAP")
    if not (args.input_test_data_csv or args.input_test_data_mcap):
        parser.error("select test-data CSV or MCAP")
    from matplotlib import pyplot as plt

    try:
        paths = {}
        if args.input_ground_truth_mcap:
            paths["Ground truth MCAP"] = mcap_path(
                args.input_ground_truth_mcap, args.channel_ground_truth
            )
        if args.input_ground_truth_csv:
            paths.update(
                {
                    f"Ground truth: {label}": coords
                    for label, coords in read_csv_paths(
                        args.input_ground_truth_csv
                    ).items()
                }
            )
        if args.input_test_data_mcap:
            paths["Test MCAP"] = mcap_path(
                args.input_test_data_mcap, args.channel_test_data
            )
        if args.input_test_data_csv:
            paths.update(
                {
                    f"Test: {label}": coords
                    for label, coords in read_csv_paths(
                        args.input_test_data_csv
                    ).items()
                }
            )
        fig, axes = plt.subplots()
        for label, (x, y) in paths.items():
            axes.plot(x, y, label=label)
        axes.set(title="Trajectory comparison", xlabel="X (m)", ylabel="Y (m)")
        axes.axis("equal")
        axes.grid()
        axes.legend()
        if args.output_path:
            args.output_path.parent.mkdir(parents=True, exist_ok=True)
            fig.savefig(args.output_path)
        else:
            plt.show()
        plt.close(fig)
    except (ValueError, OSError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    main()
