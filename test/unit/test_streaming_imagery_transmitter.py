"""Unit tests for src/tmtc/streaming_imagery_transmitter.py (no Isaac Sim, no Yamcs server).

python -m pytest -v test/unit/test_streaming_imagery_transmitter.py
"""

import socket
import struct
import threading
import time

import pytest

from src.configurations.robot_camera_confs import parse_cameras
from src.tmtc import camera_naming
from src.tmtc.ccsds_tm_encoder import UdpTmSender
from src.tmtc.streaming_imagery_transmitter import IMAGERY_HEADER, MAX_PAYLOAD_SIZE, StreamingImageryTransmitter

BUCKET = "images_NavCam_left_streaming"


def _parse(packet: bytes) -> dict:
    packet_id, sequence, length = struct.unpack(">HHH", packet[:6])
    seconds, subseconds = struct.unpack(">IH", packet[6:12])
    number, index, count = IMAGERY_HEADER.unpack(packet[12:20])
    return {
        "secondary_header": bool(packet_id >> 11 & 1),
        "type_tm": not packet_id >> 12 & 1,
        "apid": packet_id & 0x7FF,
        "flags": sequence >> 14,
        "count": sequence & 0x3FFF,
        "length_ok": length == len(packet) - 7,
        "time": seconds + subseconds / 65536,
        "number": number,
        "index": index,
        "fragments": count,
        "payload": packet[20:],
    }


class ListSender:
    def __init__(self, error=None):
        self.packets, self.error = [], error

    def send(self, packet):
        if self.error:
            raise self.error
        self.packets.append(packet)


def test_image_is_cut_into_segmented_packets_on_the_camera_apid():
    transmitter = StreamingImageryTransmitter({BUCKET: 120}, ListSender(), max_payload_size=4)
    packets = [_parse(p) for p in transmitter.packets(BUCKET, 7, b"0123456789", 1700000000.5)]
    assert [p["payload"] for p in packets] == [b"0123", b"4567", b"89"]
    assert [p["flags"] for p in packets] == [0b01, 0b00, 0b10]  # first, continuation, last
    assert [p["index"] for p in packets] == [0, 1, 2]
    assert all(p["fragments"] == 3 and p["number"] == 7 and p["apid"] == 120 for p in packets)
    assert all(p["secondary_header"] and p["type_tm"] and p["length_ok"] for p in packets)
    assert all(p["time"] == 1700000000.5 for p in packets)
    assert [p["count"] for p in packets] == [0, 1, 2]


def test_small_image_is_one_standalone_packet_and_counts_continue_per_apid():
    transmitter = StreamingImageryTransmitter({BUCKET: 120, "images_B_streaming": 121}, ListSender(), 100)
    first = _parse(transmitter.packets(BUCKET, 0, b"png", 0.0)[0])
    other = _parse(transmitter.packets("images_B_streaming", 0, b"png", 0.0)[0])
    second = _parse(transmitter.packets(BUCKET, 1, b"png", 0.0)[0])
    assert first["flags"] == 0b11 and first["fragments"] == 1 and first["payload"] == b"png"
    assert (first["count"], other["count"], second["count"]) == (0, 0, 1)


def test_transmit_sends_every_packet_and_reports_errors():
    sender = ListSender()
    transmitter = StreamingImageryTransmitter({BUCKET: 120}, sender, 2)
    assert transmitter.queue_for_transmit(BUCKET, 0, b"abcde", 0.0) and len(sender.packets) == 3
    assert transmitter.handles(BUCKET) and not transmitter.handles("images_lander")
    logs = []
    failing = StreamingImageryTransmitter({BUCKET: 120}, ListSender(ConnectionRefusedError("refused")), 2, logs.append)
    assert not failing.queue_for_transmit(BUCKET, 3, b"abcde", 0.0)
    assert logs == [f"[Yamcs] streaming image 3 of {BUCKET}: not sent: refused"]


@pytest.mark.parametrize("size", [0, MAX_PAYLOAD_SIZE + 1])
def test_max_payload_size_is_checked(size):
    with pytest.raises(ValueError, match="max_payload_size"):
        StreamingImageryTransmitter({BUCKET: 120}, ListSender(), size)


def test_largest_payload_fits_a_ccsds_packet_and_a_udp_datagram():
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(("127.0.0.1", 0))
    sender = UdpTmSender("127.0.0.1", receiver.getsockname()[1])
    try:
        transmitter = StreamingImageryTransmitter({BUCKET: 120}, sender, MAX_PAYLOAD_SIZE)
        assert transmitter.queue_for_transmit(BUCKET, 0, bytes(MAX_PAYLOAD_SIZE), 0.0)
        assert _parse(receiver.recv(70000))["length_ok"]
    finally:
        sender.close()
        receiver.close()


CAMERAS = [
    {"name": "depth", "prim_path": "/d", "type": ["depth"], "resolutions": {"high": [4, 3]}},
    {"name": "left", "prim_path": "/l", "type": ["rgba"], "resolutions": {"low": [4, 3]}},
    {"name": "right", "prim_path": "/r", "type": ["rgba"], "resolutions": {"low": [4, 3]}},
]


def _yamcs_tmtc(buckets):
    return {"images": {"buckets": buckets}}


def test_streaming_imagery_apids_follow_the_rgba_cameras_then_the_streaming_buckets():
    buckets = {
        "lander": {"name": "images_lander", "path": "/Lander/camera/images_oncommand"},
        "monitoring": {"name": "images_monitoring", "path": "/Admin/camera/images_monitoring", "streaming": True},
    }
    assert camera_naming.streaming_imagery_apids(parse_cameras(CAMERAS), _yamcs_tmtc(buckets)) == [
        ("left", 120, "images_left_streaming", "/Rover/camera/left/streaming"),
        ("right", 121, "images_right_streaming", "/Rover/camera/right/streaming"),
        ("monitoring", 122, "images_monitoring", "/Admin/camera/images_monitoring"),
    ]


def test_streaming_imagery_apids_are_limited():
    buckets = {f"b{i}": {"name": f"images_b{i}", "path": f"/B/{i}", "streaming": True} for i in range(9)}
    with pytest.raises(ValueError, match="at most 10 image streams, got 11"):
        camera_naming.streaming_imagery_apids(parse_cameras(CAMERAS), _yamcs_tmtc(buckets))


def test_paced_transmitter_sends_in_the_background_at_the_bitrate():
    sender = ListSender()
    transmitter = StreamingImageryTransmitter({BUCKET: 120}, sender, 100, bitrate=8 * 100 * 1000)  # 1 ms per packet
    start = time.monotonic()
    assert transmitter.queue_for_transmit(BUCKET, 0, bytes(1000), 0.0)
    transmitter.wait_until_sent()
    assert len(sender.packets) == 10
    assert time.monotonic() - start >= 10 * 120 / (100 * 1000)  # 10 packets of 120 bytes at 100 kB/s


def test_paced_transmitter_drops_whole_images_when_the_queue_is_full():
    gate = threading.Event()

    class BlockedSender(ListSender):
        def send(self, packet):
            gate.wait()
            super().send(packet)

    sender, logs = BlockedSender(), []
    transmitter = StreamingImageryTransmitter({BUCKET: 120}, sender, 100, logs.append, bitrate=1e9, max_queued_images=1)
    assert transmitter.queue_for_transmit(BUCKET, 0, b"a", 0.0)  # taken by the sending thread, blocked
    deadline = time.monotonic() + 2
    while not transmitter._queue.empty() and time.monotonic() < deadline:
        time.sleep(0.001)
    assert transmitter.queue_for_transmit(BUCKET, 1, b"b", 0.0)  # waits in the queue
    assert not transmitter.queue_for_transmit(BUCKET, 2, b"c", 0.0)  # queue full: dropped whole
    gate.set()
    transmitter.wait_until_sent()
    assert [_parse(p)["number"] for p in sender.packets] == [0, 1]
    assert [_parse(p)["count"] for p in sender.packets] == [0, 1]  # the dropped image used no sequence count
    assert logs == [
        f"[Yamcs] streaming image 2 of {BUCKET}: not sent, 1 images already wait for the link (bitrate too low?)"
    ]
