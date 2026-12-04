"""Typed protobuf topics over the public eCAL 6 API."""

from contextlib import contextmanager
from time import monotonic, sleep

from mcap_protobuf.schema import build_file_descriptor_set


@contextmanager
def ecal_session(name):
    import ecal.nanobind_core as ecal

    if not ecal.initialize(name):
        raise RuntimeError("could not initialize eCAL")
    try:
        yield ecal
    finally:
        ecal.finalize()


def data_type_info(ecal, message_type):
    descriptor = message_type.DESCRIPTOR
    schema = build_file_descriptor_set(message_type).SerializeToString()
    return ecal.DataTypeInformation(
        name=descriptor.full_name, encoding="proto", descriptor=schema
    )


def make_publisher(ecal, topic, message_type):
    return ecal.Publisher(topic, data_type_info(ecal, message_type))


def make_subscriber(ecal, topic, message_type, receive):
    def decode(_topic, _data_type, data):
        from google.protobuf.message import DecodeError

        try:
            message = message_type.FromString(bytes(data.buffer))
        except DecodeError:
            return
        receive(topic, message)

    subscriber = ecal.Subscriber(topic, data_type_info(ecal, message_type))
    subscriber.set_receive_callback(decode)
    return subscriber


def wait_for_subscriber(publisher, timeout):
    deadline = monotonic() + timeout
    while not publisher.get_subscriber_count():
        if monotonic() >= deadline:
            raise TimeoutError(
                f"eCAL did not discover a subscriber on {publisher.get_topic_name()!r}"
            )
        sleep(0.05)
