"""Optional eCAL JSON request/reply adapter for a simulated bench."""
from dataclasses import asdict
import json
from queue import Empty, Full, Queue
from threading import Lock
from time import monotonic, sleep
from uuid import uuid4

from .harness import Step


class EcalController:
    def __init__(self, ecal, topic, timeout_s=3.0):
        self.publisher = ecal.Publisher(topic + "/step")
        self.subscriber = ecal.Subscriber(topic + "/output")
        self.responses = Queue(maxsize=16)
        self.timeout_s = timeout_s
        self.subscriber.set_receive_callback(self._receive)

    def _receive(self, _topic, _type, data):
        try:
            response = json.loads(bytes(data.buffer))
            if isinstance(response, dict):
                self.responses.put_nowait(response)
        except (ValueError, TypeError, UnicodeError, Full):
            pass

    def wait_for_worker(self, discovery_timeout_s=10.0):
        deadline = monotonic() + discovery_timeout_s
        while monotonic() < deadline:
            if self.publisher.get_subscriber_count() and self.subscriber.get_publisher_count():
                return
            sleep(0.05)
        raise TimeoutError("eCAL did not discover both worker topics")

    def step(self, sample):
        request_id = uuid4().hex
        request = json.dumps({"id": request_id, "sample": asdict(sample)}).encode()
        deadline = monotonic() + self.timeout_s
        while monotonic() < deadline:
            self.publisher.send(request)
            retry_at = min(deadline, monotonic() + 0.1)
            while monotonic() < retry_at:
                try:
                    response = self.responses.get(timeout=max(0, retry_at - monotonic()))
                except Empty:
                    break
                if response.get("id") == request_id:
                    return float(response["acceleration_mps2"])
        raise TimeoutError("no matching controller response; check worker and eCAL discovery")


def serve(ecal, topic, controller):
    publisher = ecal.Publisher(topic + "/output")
    subscriber = ecal.Subscriber(topic + "/step")
    recent_replies = {}
    lock = Lock()

    def receive(_topic, _type, data):
        try:
            request = json.loads(bytes(data.buffer))
            request_id = request["id"]
            if not isinstance(request_id, str):
                return
            with lock:
                reply = recent_replies.get(request_id)
                if reply is None:
                    value = float(controller.step(Step(**request["sample"])))
                    reply = json.dumps({
                        "id": request_id, "acceleration_mps2": value,
                    }, allow_nan=False).encode()
                    recent_replies[request_id] = reply
                    if len(recent_replies) > 64:
                        del recent_replies[next(iter(recent_replies))]
            publisher.send(reply)
        except (ValueError, KeyError, TypeError):
            return

    subscriber.set_receive_callback(receive)
    while ecal.ok():
        sleep(0.1)
