"""CCSDS Space Packets (CCSDS 133.0-B) of the rover TM, encoded from the packet containers of the Yamcs server MDB.

The layout of every packet is defined in the MDB (yamcs-mission-control-pragyaan, mdb/generate_mdb_rover.py,
"TM data link") and read at startup by MdbParsingService (ServerMdb.tm_packets and ServerMdb.tm_types). Big-endian:

    primary header    6 bytes   version 0, type TM, secondary header flag 1, APID (11 bits);
                                sequence flags 0b11 (standalone), source sequence count per APID (14 bits);
                                packet data length = total length - 7
    secondary header  6 bytes   generation time: uint32 seconds + uint16 1/65536 s since 1970-01-01 UTC
    user data                   the parameters of the container, in order, with their MDB data encodings

Yamcs receives them on the udp-in link (CfsPacketPreprocessor, time epoch UNIX). Standard library only, so it runs
without Isaac Sim.
"""

__author__ = "Aleksa Stanivuk"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import numbers
import socket
import struct
from enum import Enum
from typing import Any, Callable, Mapping

PRIMARY_HEADER_BYTES = 6
SECONDARY_HEADER_BYTES = 6
HEADER_BITS = 8 * (PRIMARY_HEADER_BYTES + SECONDARY_HEADER_BYTES)
MAX_APID = (1 << 11) - 1
SEQUENCE_COUNT_MODULO = 1 << 14
# Sequence flags: a packet is standalone, or one segment of a larger unit of user data (e.g. a streaming image)
CONTINUATION = 0b00
FIRST_SEGMENT = 0b01
LAST_SEGMENT = 0b10
STANDALONE = 0b11
MAX_PACKET_BYTES = 65542  # packet data length is 16 bits: up to 65536 bytes after the primary header


def encode_value(spec: dict, value: Any, name: str = "value") -> bytes:
    """Encode `value` as the MDB encoding spec (ServerMdb.tm_types) says. `name` is used in error messages.

    Enumerations take a label (str, StrEnum) or the raw value (int, IntEnum); aggregates a mapping of their members;
    arrays a sequence of their length. Raises ValueError if the value does not fit the encoding.
    """
    kind = spec["kind"]
    if kind == "aggregate":
        if not isinstance(value, Mapping):
            raise ValueError(f"{name}: expected a mapping of {[m for m, _ in spec['members']]}, got {value!r}")
        missing = [member for member, _ in spec["members"] if member not in value]
        if missing:
            raise ValueError(f"{name}: missing members {missing}")
        return b"".join(
            encode_value(member_spec, value[member], f"{name}.{member}") for member, member_spec in spec["members"]
        )
    if kind == "array":
        if isinstance(value, (str, bytes, Mapping)) or not hasattr(value, "__len__"):
            raise ValueError(f"{name}: expected a sequence of {spec['length']} values, got {value!r}")
        if len(value) != spec["length"]:
            raise ValueError(f"{name}: expected {spec['length']} values, got {len(value)}")
        return b"".join(encode_value(spec["element"], item, f"{name}[{i}]") for i, item in enumerate(value))
    if kind == "float":
        if not isinstance(value, numbers.Real) or isinstance(value, bool):
            raise ValueError(f"{name}: expected a number, got {value!r}")
        fmt = {32: "f", 64: "d"}.get(spec["size_bits"])
        if fmt is None:
            raise ValueError(f"{name}: unsupported float size {spec['size_bits']} bits")
        try:
            return struct.pack((">" if spec["byte_order"] == "big" else "<") + fmt, float(value))
        except OverflowError as exc:
            raise ValueError(f"{name}: {value!r} does not fit a {spec['size_bits']}-bit float") from exc
    if kind == "enum":
        return _encode_int(spec, _enum_raw_value(spec, value, name), False, name)
    if kind == "bool":
        if not isinstance(value, (bool, numbers.Integral)) or value not in (0, 1):
            raise ValueError(f"{name}: expected a boolean, got {value!r}")
        return _encode_int(spec, int(value), False, name)
    if kind == "int":
        if isinstance(value, bool):
            raise ValueError(f"{name}: expected an integer, got {value!r}")
        if isinstance(value, numbers.Integral):
            raw = int(value)
        elif isinstance(value, numbers.Real) and float(value).is_integer():
            raw = int(value)
        else:
            raise ValueError(f"{name}: expected an integer, got {value!r}")
        return _encode_int(spec, raw, spec["signed"], name)
    raise ValueError(f"{name}: unsupported encoding kind {kind!r}")


def _enum_raw_value(spec: dict, value: Any, name: str) -> int:
    if isinstance(value, Enum) and not isinstance(value, str):
        value = value.value  # IntEnum and plain Enum: their value (a StrEnum is a str, matched as a label below)
    if isinstance(value, str):
        raw = next((raw for raw, label in spec["mapping"].items() if label == str(value)), None)
        if raw is None:
            raise ValueError(f"{name}: {value!r} is not one of {sorted(spec['mapping'].values())}")
        return raw
    if isinstance(value, numbers.Integral) and not isinstance(value, bool):
        if int(value) not in spec["mapping"]:
            raise ValueError(f"{name}: {value!r} is not one of {sorted(spec['mapping'])}")
        return int(value)
    raise ValueError(f"{name}: expected an enumeration label or value, got {value!r}")


def _encode_int(spec: dict, raw: int, signed: bool, name: str) -> bytes:
    size_bits = spec["size_bits"]
    if size_bits % 8:
        raise ValueError(f"{name}: unsupported integer size {size_bits} bits (not whole bytes)")
    try:
        return raw.to_bytes(size_bits // 8, byteorder=spec["byte_order"], signed=signed)
    except OverflowError as exc:
        kind = "signed" if signed else "unsigned"
        raise ValueError(f"{name}: {raw} does not fit a {kind} {size_bits}-bit integer") from exc


def primary_header(apid: int, sequence_count: int, data_length: int, sequence_flags: int = STANDALONE) -> bytes:
    """Primary header of a TM packet with a secondary header; data_length is the number of bytes after it."""
    if not 0 <= apid <= MAX_APID:
        raise ValueError(f"APID {apid} out of range 0..{MAX_APID}")
    if not 1 <= data_length <= MAX_PACKET_BYTES - PRIMARY_HEADER_BYTES:
        raise ValueError(f"packet data length {data_length} out of range")
    packet_id = (0 << 13) | (0 << 12) | (1 << 11) | apid  # version 0, type TM, secondary header present
    if sequence_flags not in (CONTINUATION, FIRST_SEGMENT, LAST_SEGMENT, STANDALONE):
        raise ValueError(f"sequence flags {sequence_flags} out of range")
    sequence = (sequence_flags << 14) | (sequence_count % SEQUENCE_COUNT_MODULO)
    return struct.pack(">HHH", packet_id, sequence, data_length - 1)


def secondary_header(gentime: float) -> bytes:
    """Generation time in seconds since 1970-01-01 UTC, as uint32 seconds + uint16 1/65536 s."""
    seconds = int(gentime)
    subseconds = min(int((gentime - seconds) * 65536), 65535)
    return struct.pack(">IH", seconds, subseconds)


class CcsdsTmPacketizer:
    """Builds the TM packets of the MDB packet containers, with a source sequence count per APID.

    packets: ServerMdb.tm_packets; types: ServerMdb.tm_types. Raises ValueError at construction if a container does not
    have the header above or has a parameter without an encoding OmniLRS can write.
    """

    def __init__(self, packets: Mapping[str, dict], types: Mapping[str, dict]) -> None:
        problems = []
        for name, packet in packets.items():
            if packet["header_bits"] != HEADER_BITS:
                problems.append(
                    f"{name}: header of {packet['header_bits']} bits, expected {HEADER_BITS} "
                    "(CCSDS primary header + 6-byte time)"
                )
            problems += [f"{name}: no data encoding for {param}" for param in packet["entries"] if param not in types]
        if problems:
            raise ValueError("TM packets of the MDB that OmniLRS cannot encode:\n  " + "\n  ".join(problems))
        self._packets = dict(packets)
        self._types = dict(types)
        self._sequence_counts = {name: 0 for name in packets}

    @property
    def packets(self) -> dict[str, dict]:
        return self._packets

    def build(self, packet_name: str, values: Mapping[str, Any], gentime: float) -> bytes:
        """The packet `packet_name` (a key of ServerMdb.tm_packets) with the values of its parameters (qualified
        name -> value) and generation time `gentime` (s since 1970-01-01 UTC). The sequence count of its APID only
        advances once the packet is built, so a value that cannot be encoded does not leave a gap."""
        packet = self._packets[packet_name]
        missing = [param for param in packet["entries"] if values.get(param) is None]
        if missing:
            raise ValueError(f"{packet_name}: no value for {missing}")
        user_data = b"".join(encode_value(self._types[param], values[param], param) for param in packet["entries"])
        data = secondary_header(gentime) + user_data
        header = primary_header(packet["apid"], self._sequence_counts[packet_name], len(data))
        self._sequence_counts[packet_name] = (self._sequence_counts[packet_name] + 1) % SEQUENCE_COUNT_MODULO
        return header + data


class UdpTmSender:
    """Sends each packet as one UDP datagram to the Yamcs TM link (udp-in)."""

    def __init__(self, address: str, port: int) -> None:
        self._target = (address, int(port))
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, packet: bytes) -> None:
        self._socket.sendto(packet, self._target)

    def close(self) -> None:
        self._socket.close()


class CcsdsTmTransmitter:
    """Sends the snapshots of a TM collector (TMCollector.take_snapshot: name -> latest value) as the TM packets of
    the MDB.

    Every packet is sent on every call once all of its parameters have a value, whether or not they changed since
    the previous call: the fresh generation time tells the ground that the data is current even when unchanged, so a
    silent packet means a problem (transmission, flight software) rather than steady values. A packet that is not
    sent because a value is missing or does not fit its encoding is reported once per packet and reason, through
    `log`.
    """

    def __init__(self, packetizer: CcsdsTmPacketizer, sender, log: Callable[[str], None] = print) -> None:
        self._packetizer = packetizer
        self._sender = sender
        self._log = log
        self._reported: set[tuple[str, str]] = set()

    def transmit(self, snapshot: Mapping[str, Any], gentime: float) -> list[str]:
        """Send the packets of `snapshot` with generation time `gentime` (s since 1970-01-01 UTC); returns the names
        of the packets sent."""
        values = snapshot
        sent = []
        for name, packet in self._packetizer.packets.items():
            entries = packet["entries"]
            missing = [param for param in entries if values.get(param) is None]
            if missing:
                self._report_once(name, "missing", f"not sent until these have a value: {missing}")
                continue
            try:
                self._sender.send(self._packetizer.build(name, values, gentime))
            except ValueError as exc:
                self._report_once(name, "encoding", f"not sent, a value does not fit its encoding: {exc}")
                continue
            except OSError as exc:
                self._log(f"[Yamcs] TM packet {packet['name']}: send failed: {exc}")
                continue
            sent.append(name)
        return sent

    def _report_once(self, packet_name: str, reason: str, message: str) -> None:
        if (packet_name, reason) in self._reported:
            return
        self._reported.add((packet_name, reason))
        self._log(f"[Yamcs] TM packet {self._packetizer.packets[packet_name]['name']}: {message} (reported once)")
