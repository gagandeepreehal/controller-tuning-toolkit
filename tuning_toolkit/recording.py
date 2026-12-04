"""Shared MCAP and ENU helpers."""

from pathlib import Path
import re

from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory
import numpy as np
from pyquaternion import Quaternion


def _numeric_suffix(path):
    match = re.search(r"_(\d+)$", path.stem)
    return (int(match.group(1)) if match else 0, path.name)


def read_poses(source, topic):
    path = Path(source)
    files = (
        sorted(path.glob("*.mcap"), key=_numeric_suffix) if path.is_dir() else [path]
    )
    poses = {}
    for file in files:
        with file.open("rb") as stream:
            reader = make_reader(stream, decoder_factories=[DecoderFactory()])
            for _, _, record, pose in reader.iter_decoded_messages(topics=[topic]):
                if not all(
                    hasattr(pose, field)
                    for field in ("timestamp", "enu", "orientation")
                ):
                    raise ValueError(
                        f"{topic!r} must contain a protobuf timestamp, enu and orientation"
                    )
                timestamp = (
                    pose.timestamp.ToNanoseconds()
                    if pose.HasField("timestamp")
                    else record.log_time
                )
                enu, orientation = pose.enu, pose.orientation
                poses[timestamp] = (
                    enu.east_m,
                    enu.north_m,
                    orientation.roll_rad,
                    orientation.pitch_rad,
                    orientation.yaw_rad,
                )
    if len(poses) < 2:
        raise ValueError(
            f"need at least two poses with distinct timestamps on {topic!r}"
        )
    return [(timestamp, *poses[timestamp]) for timestamp in sorted(poses)]


def ego_coordinates(east, north, roll=0, pitch=0, yaw=0):
    """Make the initial point the origin and the initial heading positive Y."""
    east, north = np.asarray(east), np.asarray(north)
    offsets = np.column_stack((east - east[0], north - north[0], np.zeros(len(east))))
    rotation = (
        Quaternion(axis=[1, 0, 0], angle=roll)
        * Quaternion(axis=[0, 1, 0], angle=pitch)
        * Quaternion(axis=[0, 0, 1], angle=-yaw)
    )
    transformed = offsets @ rotation.inverse.rotation_matrix.T
    return transformed[:, 0], transformed[:, 1]
