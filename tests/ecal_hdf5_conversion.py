"""Build a measurement with the public eCAL writer and replay its converted poses."""

from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from unittest import TestCase

from ecal.measurement.writer import Encoding, MeasurementWriter
from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory

from tuning_toolkit.controller_bench_pb2 import Pose
from tuning_toolkit.recording import read_poses


def write_part(directory, name, offset):
    writer = MeasurementWriter(str(directory), name, 10)
    channel = writer.create_channel("gnss", Encoding.PROTOBUF, Pose)
    for index in range(offset, offset + 3):
        us = 1_000_000 + 100_000 * index
        pose = Pose()
        pose.timestamp.FromMicroseconds(us)
        pose.enu.east_m = index * 0.5
        # eCAL 6.1 forwards the positional arguments as send, receive to HDF5.
        channel.write_entry(pose, us + 100, us + 150)
    del writer


def main():
    check = TestCase()
    with TemporaryDirectory() as temp:
        root = Path(temp)
        archive = root / "archive"
        archive.mkdir()
        write_part(archive, "drive_2", 0)
        write_part(archive, "drive_3", 3)
        check.assertEqual(len(list(archive.glob("*.hdf5"))), 2)
        output = root / "drive.mcap"
        result = subprocess.run(
            [
                sys.executable,
                "-m",
                "tuning_toolkit.ecal_hdf5_2_mcap",
                "-i",
                str(archive),
                "-o",
                str(output),
                "--combine",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        check.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        with output.open("rb") as stream:
            reader = make_reader(stream, decoder_factories=[DecoderFactory()])
            records = list(reader.iter_decoded_messages())
        check.assertEqual(len(records), 6)
        check.assertEqual({channel.id for _, channel, _, _ in records}, {1})
        _, _, first_record, first_pose = records[0]
        check.assertEqual(first_record.log_time, 1_000_150_000)
        check.assertEqual(first_record.publish_time, 1_000_100_000)
        check.assertEqual(first_pose.timestamp.ToNanoseconds(), 1_000_000_000)
        check.assertEqual(
            [record[1] for record in read_poses(output, "gnss")],
            [0, 0.5, 1, 1.5, 2, 2.5],
        )
        print(
            "Converted and replayed six recorded GNSS messages from two eCAL HDF5 segments"
        )


if __name__ == "__main__":
    main()
