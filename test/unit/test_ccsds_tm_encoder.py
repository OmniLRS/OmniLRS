"""Unit tests for the CCSDS TM packets of src/tmtc/ccsds_tm_encoder.py (no Isaac Sim or Yamcs server required).

python -m pytest -v test/unit/test_ccsds_tm_encoder.py
"""

import socket
import struct
from enum import IntEnum, StrEnum

import pytest

from src.tmtc.ccsds_tm_encoder import (
    CcsdsTmPacketizer,
    CcsdsTmTransmitter,
    UdpTmSender,
    encode_value,
    primary_header,
    secondary_header,
)
from src.tmtc.tm_collector import TMCollector

UINT8 = {"kind": "int", "size_bits": 8, "byte_order": "big", "signed": False}
UINT16 = {"kind": "int", "size_bits": 16, "byte_order": "big", "signed": False}
INT32 = {"kind": "int", "size_bits": 32, "byte_order": "big", "signed": True}
FLOAT32 = {"kind": "float", "size_bits": 32, "byte_order": "big"}
STATE = {"kind": "enum", "size_bits": 8, "byte_order": "big", "mapping": {0: "OFF", 1: "ON"}}
POSE = {
    "kind": "aggregate",
    "members": [
        ("position", {"kind": "aggregate", "members": [("x", FLOAT32), ("y", FLOAT32)]}),
        ("heading", FLOAT32),
    ],
}
ENCODERS = {"kind": "array", "element": UINT16, "length": 3}


class PowerState(StrEnum):
    OFF = "OFF"
    ON = "ON"


class GoNogo(IntEnum):
    NOGO = 0
    GO = 1


def test_primary_header_bits():
    header = primary_header(apid=100, sequence_count=5, data_length=20)
    packet_id, sequence, length = struct.unpack(">HHH", header)
    assert packet_id >> 13 == 0  # version
    assert (packet_id >> 12) & 1 == 0  # type TM
    assert (packet_id >> 11) & 1 == 1  # secondary header present
    assert packet_id & 0x7FF == 100
    assert sequence >> 14 == 0b11  # standalone
    assert sequence & 0x3FFF == 5
    assert length == 19  # data length - 1


def test_primary_header_rejects_an_out_of_range_apid():
    with pytest.raises(ValueError, match="APID 2048"):
        primary_header(apid=2048, sequence_count=0, data_length=6)


def test_secondary_header_is_seconds_and_65536ths():
    assert secondary_header(1_700_000_000.5) == struct.pack(">IH", 1_700_000_000, 32768)
    assert secondary_header(1_700_000_000.99999) == struct.pack(">IH", 1_700_000_000, 65535)  # never rounds up


@pytest.mark.parametrize(
    "spec, value, expected",
    [
        (UINT8, 37, b"\x25"),
        (INT32, -87, struct.pack(">i", -87)),
        (UINT16, 1023.0, struct.pack(">H", 1023)),  # integral float, e.g. from numpy
        (FLOAT32, 1234, struct.pack(">f", 1234.0)),  # int for a float parameter (obc_uptime)
        (FLOAT32, 0.1, struct.pack(">f", 0.1)),
        (STATE, "ON", b"\x01"),
        (STATE, PowerState.OFF, b"\x00"),
        (STATE, 1, b"\x01"),
        ({**STATE, "mapping": {0: "NOGO", 1: "GO"}}, GoNogo.GO, b"\x01"),
        ({"kind": "bool", "size_bits": 8, "byte_order": "big", "mapping": {}}, True, b"\x01"),
        ({**UINT16, "byte_order": "little"}, 1, b"\x01\x00"),
    ],
)
def test_encode_scalars(spec, value, expected):
    assert encode_value(spec, value) == expected


def test_encode_aggregate_in_member_order_and_array():
    value = {"heading": 3.0, "position": {"y": 2.0, "x": 1.0}}
    assert encode_value(POSE, value) == struct.pack(">fff", 1.0, 2.0, 3.0)
    assert encode_value(ENCODERS, [0, 512, 1023]) == struct.pack(">HHH", 0, 512, 1023)
    assert encode_value(ENCODERS, (1, 2, 3)) == struct.pack(">HHH", 1, 2, 3)


@pytest.mark.parametrize(
    "spec, value, message",
    [
        (UINT8, 256, "does not fit a unsigned 8-bit integer"),
        (UINT8, -1, "does not fit a unsigned 8-bit integer"),
        (UINT8, 1.5, "expected an integer"),
        (UINT8, True, "expected an integer"),
        (FLOAT32, "1.0", "expected a number"),
        (FLOAT32, 1e39, "does not fit a 32-bit float"),
        (STATE, "STANDBY", "is not one of"),
        (STATE, 7, "is not one of"),
        (POSE, {"heading": 1.0}, r"missing members \['position'\]"),
        (POSE, [1.0, 2.0], "expected a mapping"),
        (ENCODERS, [1, 2], "expected 3 values, got 2"),
        (ENCODERS, "abc", "expected a sequence"),
    ],
)
def test_encode_rejects_values_that_do_not_fit(spec, value, message):
    with pytest.raises(ValueError, match=message):
        encode_value(spec, value, "param")


def test_encode_error_names_the_member():
    with pytest.raises(ValueError, match=r"pose\.position\.x"):
        encode_value(POSE, {"heading": 1.0, "position": {"x": "a", "y": 1.0}}, "pose")


PACKETS = {
    "/Rover/tm_hk": {"name": "tm_hk", "apid": 100, "header_bits": 96, "entries": ["/Rover/state", "/Rover/rssi"]},
    "/Rover/tm_motors": {"name": "tm_motors", "apid": 104, "header_bits": 96, "entries": ["/Rover/encoders"]},
}
TYPES = {"/Rover/state": STATE, "/Rover/rssi": INT32, "/Rover/encoders": ENCODERS}
VALUES = {"/Rover/state": PowerState.ON, "/Rover/rssi": -87, "/Rover/encoders": [1, 2, 3]}


def test_build_packet():
    packet = CcsdsTmPacketizer(PACKETS, TYPES).build("/Rover/tm_hk", VALUES, gentime=1_700_000_000.25)
    assert packet == (
        primary_header(apid=100, sequence_count=0, data_length=6 + 5)
        + struct.pack(">IH", 1_700_000_000, 16384)
        + b"\x01"
        + struct.pack(">i", -87)
    )
    assert struct.unpack(">H", packet[4:6])[0] == len(packet) - 7


def test_sequence_count_per_apid_wraps_at_14_bits():
    packetizer = CcsdsTmPacketizer(PACKETS, TYPES)

    def sequence_count(name):
        return struct.unpack(">H", packetizer.build(name, VALUES, 0.0)[2:4])[0] & 0x3FFF

    assert [sequence_count("/Rover/tm_hk") for _ in range(3)] == [0, 1, 2]
    assert sequence_count("/Rover/tm_motors") == 0
    packetizer._sequence_counts["/Rover/tm_hk"] = (1 << 14) - 1
    assert [sequence_count("/Rover/tm_hk") for _ in range(2)] == [(1 << 14) - 1, 0]


def test_build_without_a_value_or_with_a_bad_one_does_not_advance_the_sequence_count():
    packetizer = CcsdsTmPacketizer(PACKETS, TYPES)
    with pytest.raises(ValueError, match=r"no value for \['/Rover/rssi'\]"):
        packetizer.build("/Rover/tm_hk", {**VALUES, "/Rover/rssi": None}, 0.0)
    with pytest.raises(ValueError, match="/Rover/state"):
        packetizer.build("/Rover/tm_hk", {**VALUES, "/Rover/state": "STANDBY"}, 0.0)
    assert struct.unpack(">H", packetizer.build("/Rover/tm_hk", VALUES, 0.0)[2:4])[0] & 0x3FFF == 0


def test_packetizer_rejects_packets_it_cannot_encode():
    packets = {
        **PACKETS,
        "/Rover/tm_bad": {"name": "tm_bad", "apid": 1, "header_bits": 48, "entries": ["/Rover/url"]},
    }
    with pytest.raises(ValueError) as exc:
        CcsdsTmPacketizer(packets, TYPES)
    assert "header of 48 bits, expected 96" in str(exc.value)
    assert "no data encoding for /Rover/url" in str(exc.value)


def test_udp_sender_sends_one_datagram_per_packet():
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(("127.0.0.1", 0))
    receiver.settimeout(2)
    sender = UdpTmSender("127.0.0.1", receiver.getsockname()[1])
    try:
        packet = CcsdsTmPacketizer(PACKETS, TYPES).build("/Rover/tm_motors", VALUES, 0.0)
        sender.send(packet)
        assert receiver.recv(65535) == packet
    finally:
        sender.close()
        receiver.close()


class ListSender:
    def __init__(self, error: Exception | None = None):
        self.packets = []
        self.error = error

    def send(self, packet: bytes) -> None:
        if self.error is not None:
            raise self.error
        self.packets.append(packet)


def _transmitter(sender=None):
    collector = TMCollector()
    collector.define_parameters(TYPES)
    logs = []
    transmitter = CcsdsTmTransmitter(CcsdsTmPacketizer(PACKETS, TYPES), sender or ListSender(), log=logs.append)
    return collector, transmitter, logs


def test_transmit_sends_every_packet_every_time_even_if_unchanged():
    collector, transmitter, logs = _transmitter()
    collector.update_many(VALUES)
    assert transmitter.transmit(collector.take_snapshot(), 0.0) == ["/Rover/tm_hk", "/Rover/tm_motors"]
    # nothing updated since: everything is sent again, so the ground knows the (unchanged) data is fresh
    assert transmitter.transmit(collector.take_snapshot(), 1.0) == ["/Rover/tm_hk", "/Rover/tm_motors"]
    collector.update("/Rover/rssi", -90)
    assert transmitter.transmit(collector.take_snapshot(), 2.0) == ["/Rover/tm_hk", "/Rover/tm_motors"]
    assert logs == []


def test_transmit_waits_until_every_parameter_of_a_packet_has_a_value_and_reports_it_once():
    collector, transmitter, logs = _transmitter()
    collector.update("/Rover/state", "ON")
    assert transmitter.transmit(collector.take_snapshot(), 0.0) == []
    collector.update("/Rover/state", "OFF")
    assert transmitter.transmit(collector.take_snapshot(), 0.0) == []
    assert logs == [
        "[Yamcs] TM packet tm_hk: not sent until these have a value: ['/Rover/rssi'] (reported once)",
        "[Yamcs] TM packet tm_motors: not sent until these have a value: ['/Rover/encoders'] (reported once)",
    ]
    collector.update("/Rover/rssi", -87)
    assert transmitter.transmit(collector.take_snapshot(), 0.0) == ["/Rover/tm_hk"]


def test_transmit_skips_a_packet_with_a_value_that_does_not_fit_and_sends_the_others():
    collector, transmitter, logs = _transmitter()
    collector.update_many({**VALUES, "/Rover/state": "STANDBY"})
    assert transmitter.transmit(collector.take_snapshot(), 0.0) == ["/Rover/tm_motors"]
    collector.update_many({**VALUES, "/Rover/state": "STANDBY"})
    transmitter.transmit(collector.take_snapshot(), 0.0)
    assert len(logs) == 1 and "tm_hk: not sent, a value does not fit its encoding" in logs[0]


def test_transmit_survives_send_errors():
    collector, transmitter, logs = _transmitter(ListSender(error=ConnectionRefusedError("refused")))
    collector.update_many(VALUES)
    assert transmitter.transmit(collector.take_snapshot(), 0.0) == []
    assert logs == [
        "[Yamcs] TM packet tm_hk: send failed: refused",
        "[Yamcs] TM packet tm_motors: send failed: refused",
    ]
