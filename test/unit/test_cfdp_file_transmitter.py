"""Unit tests for src/tmtc/cfdp_file_transmitter.py (no Isaac Sim, no Yamcs server).

The ground is a cfdp-py destination handler run in the test, behind fake links that unwrap and wrap the Space Packets
as the Yamcs cfdp-in and cfdp-out links do, so the CFDP class 2 procedures (ACK, NAK, Finished) run for real.

python -m pytest -v test/unit/test_cfdp_file_transmitter.py
"""

import os
import queue
import struct
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip("cfdppy")

from cfdppy.handler import DestHandler, LocalEntityConfig, RemoteEntityConfig, RemoteEntityConfigTable  # noqa: E402
from cfdppy.mib import IndicationConfig  # noqa: E402
from spacepackets.cfdp import ChecksumType, TransmissionMode  # noqa: E402
from spacepackets.cfdp.pdu import FileDataPdu, MetadataPdu, PduFactory  # noqa: E402
from spacepackets.util import UnsignedByteField  # noqa: E402

from src.tmtc.cfdp_file_transmitter import (  # noqa: E402
    ENTITY_ID_BYTES,
    CfdpFileTransmitter,
    MemoryFilestore,
    _CheckTimers,
    _Faults,
    _User,
)

APID = 130
ROVER, GROUND = 2, 1


class GroundFilestore(MemoryFilestore):
    """The files the ground receives, in memory."""

    def files(self) -> dict[Path, bytes]:
        return dict(self._files)

    def create_file(self, file):
        self._files[file] = b""

    def truncate_file(self, file):
        self._files[file] = b""

    def write_data(self, file, data, offset):
        current = self._files.get(file, b"")
        offset = len(current) if offset is None else offset
        current = current.ljust(offset, b"\0")
        self._files[file] = current[:offset] + data + current[offset + len(data) :]

    def delete_file(self, file):
        self._files.pop(file, None)


class Ground:
    """The Yamcs side: a CFDP destination entity behind the cfdp-in and cfdp-out links.

    drop_file_data: drop the first transmission of every n-th file data PDU (by offset); reply: whether the ground
    answers at all."""

    def __init__(self, drop_file_data: int = 0, reply: bool = True):
        self.filestore = GroundFilestore()
        self._user = _User(self.filestore)
        remote = RemoteEntityConfig(
            entity_id=UnsignedByteField(ROVER, ENTITY_ID_BYTES),
            max_file_segment_len=None,
            max_packet_len=4096,
            closure_requested=True,
            crc_on_transmission=False,
            default_transmission_mode=TransmissionMode.ACKNOWLEDGED,
            crc_type=ChecksumType.MODULAR,
            positive_ack_timer_interval_seconds=0.2,
        )
        self._handler = DestHandler(
            LocalEntityConfig(UnsignedByteField(GROUND, ENTITY_ID_BYTES), IndicationConfig(), _Faults()),
            self._user,
            RemoteEntityConfigTable([remote]),
            _CheckTimers(0.2),
        )
        self._drop_file_data = drop_file_data
        self._file_data_seen: set[int] = set()
        self._reply = reply
        self._replies: queue.Queue = queue.Queue()
        self.tm_packets: list[bytes] = []
        self.pdus_in: list = []
        self.dropped = 0
        self.pdus_out: list = []

    # cfdp-in link: Space Packet -> PDU
    def send(self, packet: bytes) -> None:
        self.tm_packets.append(packet)
        pdu = PduFactory.from_raw(packet[12:])
        self.pdus_in.append(pdu)
        if isinstance(pdu, FileDataPdu) and self._drop_file_data and pdu.offset not in self._file_data_seen:
            self._file_data_seen.add(pdu.offset)
            if len(self._file_data_seen) % self._drop_file_data == 0:
                self.dropped += 1
                return
        self._handler.state_machine(pdu)
        self._flush()

    # cfdp-out link: PDU -> Space Packet
    def receive(self, timeout: float) -> bytes | None:
        self._handler.state_machine()  # timers (NAK, check limit)
        self._flush()
        try:
            return self._replies.get(timeout=timeout) if timeout > 0 else self._replies.get_nowait()
        except queue.Empty:
            return None

    def _flush(self) -> None:
        while (holder := self._handler.get_next_packet()) is not None:
            self.pdus_out.append(holder.pdu)
            if self._reply:
                pdu = holder.pdu.pack()
                header = struct.pack(">HHH", (1 << 12) | APID, (0b11 << 14), len(pdu) - 1)
                self._replies.put(header + pdu)

    def directives_out(self) -> list[str]:
        return [pdu.directive_type.name for pdu in self.pdus_out if hasattr(pdu, "directive_type")]


def _transmitter(ground, logs, **kwargs) -> CfdpFileTransmitter:
    kwargs.setdefault("max_pdu_size", 512)
    kwargs.setdefault("bitrate", None)  # no pacing
    return CfdpFileTransmitter(
        ground, ground, local_entity_id=ROVER, remote_entity_id=GROUND, apid=APID, log=logs.append, **kwargs
    )


def _png(size: int = 20_000) -> bytes:
    return b"\x89PNG\r\n\x1a\n" + os.urandom(size)


def test_file_arrives_complete_in_its_bucket():
    ground, logs = Ground(), []
    transmitter = _transmitter(ground, logs)
    data = _png()
    assert transmitter.queue_for_transmit("images_lander", "images_lander_0001.png", data)
    transmitter.wait_until_sent()

    assert ground.filestore.files() == {Path("images_lander:images_lander_0001.png"): data}
    assert "FINISHED_PDU" in ground.directives_out()
    assert logs == []


def test_lost_file_data_is_requested_again_and_sent():
    ground, logs = Ground(drop_file_data=4), []
    transmitter = _transmitter(ground, logs)
    data = _png()
    transmitter.queue_for_transmit("images_lander", "images_lander_0002.png", data)
    transmitter.wait_until_sent()

    assert ground.dropped > 0
    assert "NAK_PDU" in ground.directives_out()
    assert ground.filestore.files()[Path("images_lander:images_lander_0002.png")] == data
    assert logs == []


def test_files_are_sent_one_after_the_other():
    ground, logs = Ground(), []
    transmitter = _transmitter(ground, logs)
    files = {f"images_monitoring_{i:04d}.png": _png(3000) for i in range(3)}
    for name, data in files.items():
        assert transmitter.queue_for_transmit("images_monitoring", name, data)
    transmitter.wait_until_sent()

    assert ground.filestore.files() == {Path(f"images_monitoring:{name}"): data for name, data in files.items()}
    metadata = [pdu for pdu in ground.pdus_in if isinstance(pdu, MetadataPdu)]
    numbers = [pdu.transaction_seq_num.value for pdu in metadata]
    assert numbers == [numbers[0], numbers[0] + 1, numbers[0] + 2]
    assert logs == []


def test_pdus_travel_in_tm_space_packets_with_a_sequence_count():
    ground, logs = Ground(), []
    transmitter = _transmitter(ground, logs)
    before = time.time()
    transmitter.queue_for_transmit("images_lander", "images_lander_0003.png", _png(2000))
    transmitter.wait_until_sent()

    for count, packet in enumerate(ground.tm_packets):
        first, second, length = struct.unpack(">HHH", packet[:6])
        assert first == (1 << 11) | APID  # version 0, type TM, secondary header flag, APID
        assert second == (0b11 << 14) | count  # standalone, sequence count
        assert length == len(packet) - 7
        seconds, _ = struct.unpack(">IH", packet[6:12])
        assert abs(seconds - before) <= 2
    assert isinstance(ground.pdus_in[0], MetadataPdu)
    assert ground.pdus_in[0].dest_file_name == "images_lander:images_lander_0003.png"


def test_transaction_numbers_start_from_the_clock():
    """Yamcs ignores a transaction ID it has already completed: numbers must not restart at 0 with OmniLRS."""
    now_ms = int(time.time() * 1000) % 2**32
    ground, logs = Ground(), []
    transmitter = _transmitter(ground, logs)
    transmitter.queue_for_transmit("images_lander", "images_lander_0004.png", _png(100))
    transmitter.wait_until_sent()
    number = ground.pdus_in[0].transaction_seq_num.value
    assert 0 <= (number - now_ms) % 2**32 < 10_000


def test_no_answer_from_the_ground_is_logged_and_the_next_file_still_goes():
    ground, logs = Ground(reply=False), []
    transmitter = _transmitter(ground, logs, ack_timer_seconds=0.05, ack_timer_limit=2, transaction_timeout=2.0)
    transmitter.queue_for_transmit("images_lander", "images_lander_0005.png", _png(100))
    transmitter.wait_until_sent()
    assert len(logs) == 1 and "images_lander_0005.png" in logs[0] and "failed" in logs[0]

    ground._reply = True
    ground._handler.reset()  # this test ground runs one transaction at a time (Yamcs runs them in parallel)
    transmitter.queue_for_transmit("images_lander", "images_lander_0006.png", _png(100))
    transmitter.wait_until_sent()
    assert Path("images_lander:images_lander_0006.png") in ground.filestore.files()


def test_packets_that_are_not_cfdp_replies_are_ignored():
    ground, logs = Ground(), []
    noise = [b"\x00", struct.pack(">HHH", (1 << 12) | 999, 0xC000, 0) + b"\x00", struct.pack(">HHH", APID, 0, 0) + b"x"]
    receive = ground.receive

    def noisy_receive(timeout):
        return noise.pop() if noise else receive(timeout)

    transmitter = CfdpFileTransmitter(
        ground,
        type("R", (), {"receive": staticmethod(noisy_receive)})(),
        ROVER,
        GROUND,
        APID,
        512,
        None,
        log=logs.append,
    )
    data = _png(1000)
    transmitter.queue_for_transmit("images_lander", "images_lander_0007.png", data)
    transmitter.wait_until_sent()
    assert ground.filestore.files()[Path("images_lander:images_lander_0007.png")] == data
    assert len(logs) == 3 and all("ignored" in line for line in logs)


def test_a_full_queue_refuses_the_file():
    release = threading.Event()

    class BlockedLink:
        def send(self, packet):
            release.wait()

        def receive(self, timeout):
            return None

    logs = []
    transmitter = CfdpFileTransmitter(
        BlockedLink(),
        BlockedLink(),
        ROVER,
        GROUND,
        APID,
        512,
        None,
        log=logs.append,
        max_queued_files=1,
        transaction_timeout=0.1,
    )
    assert transmitter.queue_for_transmit("images_lander", "a.png", b"a")  # taken by the thread, which blocks on send
    deadline = time.time() + 2
    while transmitter._queue.qsize() and time.time() < deadline:
        time.sleep(0.01)
    assert transmitter.queue_for_transmit("images_lander", "b.png", b"b")  # waits in the queue
    assert not transmitter.queue_for_transmit("images_lander", "c.png", b"c")
    assert "c.png: not sent" in logs[-1]
    release.set()


def test_invalid_settings_are_refused():
    with pytest.raises(ValueError, match="apid"):
        CfdpFileTransmitter(None, None, ROVER, GROUND, apid=2048, max_pdu_size=512, bitrate=None)
    with pytest.raises(ValueError, match="bitrate"):
        CfdpFileTransmitter(None, None, ROVER, GROUND, apid=APID, max_pdu_size=512, bitrate=0)
