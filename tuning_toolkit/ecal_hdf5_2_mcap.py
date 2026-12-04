"""Convert protobuf channels in eCAL HDF5 measurements to self-describing MCAP."""

from argparse import ArgumentParser
from pathlib import Path

from mcap.writer import Writer

from .recording import _numeric_suffix


def write_measurement(sources, destination):
    from ecal.measurement.measurement import Measurement

    destination.parent.mkdir(parents=True, exist_ok=True)
    stream = destination.open("xb")
    try:
        with stream:
            writer = Writer(stream)
            writer.start(profile="protobuf")
            schemas = {}
            channels = {}
            count = 0
            for source in sources:
                measurement = Measurement(
                    str(source),
                    channel_access_mode=Measurement.ChannelAccessMode.BINARY,
                )
                for topic in sorted(measurement.channel_names):
                    channel = measurement[topic]
                    if channel.type_encoding != "proto":
                        continue
                    descriptor = channel.type_descriptor
                    if not descriptor:
                        raise ValueError(
                            f"{source}: {topic!r} has no protobuf descriptor"
                        )
                    key = (channel.type_name, descriptor)
                    if key not in schemas:
                        schemas[key] = writer.register_schema(
                            name=channel.type_name, encoding="protobuf", data=descriptor
                        )
                    channel_key = (topic, schemas[key])
                    if channel_key not in channels:
                        channels[channel_key] = writer.register_channel(
                            topic=topic,
                            message_encoding="protobuf",
                            schema_id=schemas[key],
                        )
                    for message in channel:
                        log_ns = message.rcv_timestamp * 1_000
                        publish_ns = message.snd_timestamp * 1_000
                        if log_ns < 0:
                            raise ValueError(
                                f"{source}: {topic!r} has a negative receive timestamp"
                            )
                        writer.add_message(
                            channel_id=channels[channel_key],
                            log_time=log_ns,
                            publish_time=publish_ns if publish_ns >= 0 else log_ns,
                            data=message.msg,
                        )
                        count += 1
            if not count:
                raise ValueError(
                    "the selected eCAL measurement contains no protobuf messages"
                )
            writer.finish()
    except BaseException:
        destination.unlink()
        raise


def convert(source, output, combine):
    source = source.expanduser()
    output = output.expanduser() if output else None
    if source.is_dir():
        parts = sorted(source.glob("*.hdf5"), key=_numeric_suffix)
        if not parts:
            raise ValueError(f"{source}: no .hdf5 files")
        if combine:
            destination = output or source / f"{source.name}.mcap"
            write_measurement(parts, destination)
            return [destination]
        directory = output or source
        destinations = [directory / part.with_suffix(".mcap").name for part in parts]
        for part, destination in zip(parts, destinations):
            write_measurement([part], destination)
        return destinations

    if not source.is_file() or source.suffix != ".hdf5":
        raise ValueError("provide an existing eCAL .hdf5 file or measurement directory")
    destination = output or source.with_suffix(".mcap")
    if destination.is_dir() and not combine:
        destination = destination / source.with_suffix(".mcap").name
    write_measurement([source], destination)
    return [destination]


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("-i", "--input-ecal-path", required=True, type=Path)
    parser.add_argument("-o", "--output-mcap-path", type=Path)
    parser.add_argument(
        "--combine", action="store_true", help="Combine segments into a single file"
    )
    args = parser.parse_args()
    try:
        for output in convert(
            args.input_ecal_path, args.output_mcap_path, args.combine
        ):
            print(output)
    except (ImportError, ValueError, OSError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    main()
