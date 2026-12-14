"""Images as files over CFDP (CCSDS File Delivery Protocol, CCSDS 727.0-B), class 2, on their own Yamcs links.

Every image but the streaming ones (on-command, depth, lander, monitoring, payload) is sent as one CFDP transaction to
the CfdpService of Yamcs (yamcs-mission-control-pragyaan, etc/yamcs.workshop.yaml), with cfdp-py as the source entity.
Class 2 (acknowledged): Yamcs acknowledges the EOF, requests lost file data with NAKs and ends the transaction with a
Finished PDU telling whether the file is complete, which this side acknowledges. The destination file name is
<bucket>:<object name>: Yamcs stores the file in that bucket (allowRemoteProvidedBucket) and its CfdpImageryService
sets the image metadata parameters (number, name, url_*).

Each PDU travels in one CCSDS Space Packet (CCSDS 133.0-B) per UDP datagram, big-endian:

    to Yamcs (cfdp-in link)     TM packet: primary header (version 0, type TM, secondary header flag 1, APID,
                                sequence flags 0b11, sequence count per APID), 6-byte generation time (uint32 s +
                                uint16 1/65536 s since 1970-01-01 UTC), then the PDU. The same header as the TM packets,
                                read by the CfsPacketPreprocessor; Yamcs strips its 12 bytes before the CfdpService.
    from Yamcs (cfdp-out link)  TC packet: primary header (version 0, type TC, no secondary header, APID, sequence flags
                                0b11), then the PDU (ACK, NAK, Finished). Yamcs: CfdpUdpOutLink.

The PDUs are sent by a background thread at `bitrate` (bits/s), as a link of that rate would. Files wait in a queue of
at most `max_queued_files`; a file that does not fit is not sent (and logged). One transaction runs at a time.

The transaction sequence number starts from the clock (milliseconds, modulo 2^32) at every start: Yamcs ignores a
transaction whose ID (source entity, sequence number) it has already completed, and acknowledges its EOF without ever
sending its Finished PDU, so the numbers must not restart at 0 when OmniLRS restarts.
"""

__author__ = "Aleksa Stanivuk"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import queue
import socket
import struct
import threading
import time
from dataclasses import dataclass
from datetime import timedelta
from pathlib import Path
from typing import BinaryIO, Callable

from cfdppy import CfdpState, PutRequest
from cfdppy.exceptions import (
    InvalidDestinationId,
    InvalidPduDirection,
    InvalidPduForSourceHandler,
    InvalidSourceId,
    InvalidTransactionSeqNum,
    PduIgnoredForSource,
)
from cfdppy.filestore import VirtualFilestore
from cfdppy.handler import (
    LocalEntityConfig,
    PacketDestination,
    RemoteEntityConfig,
    RemoteEntityConfigTable,
    SourceHandler,
    get_packet_destination,
)
from cfdppy.mib import CheckTimerProvider, DefaultFaultHandlerBase, EntityType, IndicationConfig
from cfdppy.user import CfdpUserBase, TransactionFinishedParams
from spacepackets.cfdp import ChecksumType, ConditionCode, TransmissionMode
from spacepackets.cfdp.defs import DeliveryCode
from spacepackets.cfdp.pdu import PduFactory
from spacepackets.cfdp.tlv import FilestoreResponseStatusCode
from spacepackets.countdown import Countdown
from spacepackets.seqcount import SeqCountProvider
from spacepackets.util import UnsignedByteField

from src.tmtc.ccsds_tm_encoder import (
    MAX_APID,
    PRIMARY_HEADER_BYTES,
    SEQUENCE_COUNT_MODULO,
    primary_header,
    secondary_header,
)

# Field lengths of the PDU headers: entityIdLength and sequenceNrLength of the Yamcs CfdpService
ENTITY_ID_BYTES = 2
SEQUENCE_NUMBER_BYTES = 4
TC_TYPE_BIT = 1 << 12
# Raised by the source handler for a PDU it does not accept in its current state
REJECTED_PDU = (
    PduIgnoredForSource,
    InvalidPduForSourceHandler,
    InvalidPduDirection,
    InvalidSourceId,
    InvalidDestinationId,
    InvalidTransactionSeqNum,
)


class MemoryFilestore(VirtualFilestore):
    """The files being sent, in memory: the source handler reads the file it sends through a filestore, and the
    images are encoded in memory. Only what a source handler uses is implemented."""

    def __init__(self) -> None:
        self._files: dict[Path, bytes] = {}

    def put(self, path: Path, data: bytes) -> None:
        self._files[path] = data

    def remove(self, path: Path) -> None:
        self._files.pop(path, None)

    def read_data(self, file: Path, offset: int | None, read_len: int) -> bytes:
        start = offset or 0
        return self._files[file][start : start + read_len]

    def read_from_opened_file(self, bytes_io: BinaryIO, offset: int, read_len: int) -> bytes:
        bytes_io.seek(offset)
        return bytes_io.read(read_len)

    def is_directory(self, path: Path) -> bool:
        return False

    def filename_from_full_path(self, path: Path) -> str | None:
        return path.name

    def file_exists(self, path: Path) -> bool:
        return path in self._files

    def file_size(self, file: Path) -> int:
        return len(self._files[file])

    def calculate_checksum(
        self, checksum_type: ChecksumType, file_path: Path, size_to_verify: int, segment_len: int = 4096
    ) -> bytes:
        if checksum_type == ChecksumType.NULL_CHECKSUM:
            return bytes(4)
        if checksum_type != ChecksumType.MODULAR:
            raise ValueError(f"checksum type {checksum_type!r} not supported")
        data = self._files[file_path][:size_to_verify]
        return modular_checksum(data)

    def verify_checksum(self, checksum, checksum_type, file_path, size_to_verify, segment_len=4096) -> bool:
        return self.calculate_checksum(checksum_type, file_path, size_to_verify, segment_len) == checksum

    # Not used by a source handler
    def truncate_file(self, file: Path) -> None:
        raise NotImplementedError

    def write_data(self, file: Path, data: bytes, offset: int | None) -> None:
        raise NotImplementedError

    def create_file(self, file: Path) -> FilestoreResponseStatusCode:
        return FilestoreResponseStatusCode.NOT_PERFORMED

    def delete_file(self, file: Path) -> FilestoreResponseStatusCode:
        return FilestoreResponseStatusCode.NOT_PERFORMED

    def rename_file(self, _old_file: Path, _new_file: Path) -> FilestoreResponseStatusCode:
        return FilestoreResponseStatusCode.NOT_PERFORMED

    def replace_file(self, _replaced_file: Path, _source_file: Path) -> FilestoreResponseStatusCode:
        return FilestoreResponseStatusCode.NOT_PERFORMED

    def create_directory(self, _dir_name: Path) -> FilestoreResponseStatusCode:
        return FilestoreResponseStatusCode.NOT_PERFORMED

    def remove_directory(self, _dir_name: Path, recursive: bool) -> FilestoreResponseStatusCode:
        return FilestoreResponseStatusCode.NOT_PERFORMED

    def list_directory(self, _dir_name: Path, _file_name: Path, _recursive: bool = False) -> bool:
        return False


def modular_checksum(data: bytes) -> bytes:
    """CFDP modular checksum: sum of the big-endian 4-byte words of the file (the last one padded with zeros), modulo
    2^32 (as cfdppy.crc.calc_modular_checksum, which reads a file on disk)."""
    padded = data + bytes(-len(data) % 4)
    return struct.pack("!I", sum(struct.unpack(f"!{len(padded) // 4}I", padded)) % 2**32)


@dataclass
class _Outcome:
    finished: TransactionFinishedParams | None = None
    fault: ConditionCode | None = None


class _User(CfdpUserBase):
    """Records how the current transaction ends."""

    def __init__(self, filestore: MemoryFilestore) -> None:
        super().__init__(filestore)
        self.outcome = _Outcome()

    def transaction_finished_indication(self, params: TransactionFinishedParams) -> None:
        self.outcome.finished = params

    def fault_indication(self, transaction_id, cond_code: ConditionCode, progress: int) -> None:
        self.outcome.fault = cond_code

    def abandoned_indication(self, transaction_id, cond_code: ConditionCode, progress: int) -> None:
        self.outcome.fault = cond_code

    # Indications a source handler does not need here
    def transaction_indication(self, transaction_indication_params) -> None:
        pass

    def eof_sent_indication(self, transaction_id) -> None:
        pass

    def metadata_recv_indication(self, params) -> None:
        pass

    def file_segment_recv_indication(self, params) -> None:
        pass

    def report_indication(self, transaction_id, status_report) -> None:
        pass

    def suspended_indication(self, transaction_id, cond_code) -> None:
        pass

    def resumed_indication(self, transaction_id, progress: int) -> None:
        pass

    def eof_recv_indication(self, transaction_id) -> None:
        pass


class _Faults(DefaultFaultHandlerBase):
    """Fault handling of cfdp-py's defaults (most faults cancel the transaction); the user records the fault."""

    def notice_of_suspension_cb(self, transaction_id, cond: ConditionCode, progress: int) -> None:
        pass

    def notice_of_cancellation_cb(self, transaction_id, cond: ConditionCode, progress: int) -> None:
        pass

    def abandoned_cb(self, transaction_id, cond: ConditionCode, progress: int) -> None:
        pass

    def ignore_cb(self, transaction_id, cond: ConditionCode, progress: int) -> None:
        pass


class _CheckTimers(CheckTimerProvider):
    def __init__(self, seconds: float) -> None:
        self._seconds = seconds

    def provide_check_timer(self, local_entity_id, remote_entity_id, entity_type: EntityType) -> Countdown:
        return Countdown(timedelta(seconds=self._seconds))


class UdpPduReceiver:
    """Receives the datagrams of the Yamcs cfdp-out link."""

    def __init__(self, address: str, port: int) -> None:
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind((address, int(port)))

    def receive(self, timeout: float) -> bytes | None:
        """The next datagram, or None if there is none within timeout seconds (0: only one already received)."""
        self._socket.settimeout(timeout if timeout > 0 else 0.0)
        try:
            data, _ = self._socket.recvfrom(65535)
        except (socket.timeout, BlockingIOError):
            return None
        return data

    def close(self) -> None:
        self._socket.close()


class CfdpFileTransmitter:
    """Sends files (the images) to Yamcs buckets as CFDP class 2 transactions, one at a time, from a background
    thread.

    sender: has send(bytes) (ccsds_tm_encoder.UdpTmSender to the cfdp-in link); receiver: has receive(timeout) ->
    bytes | None (UdpPduReceiver of the cfdp-out link); local/remote_entity_id: CFDP entity IDs of OmniLRS (the rover)
    and Yamcs; apid: APID of the Space Packets of both directions; max_pdu_size: largest PDU sent, in bytes;
    bitrate: bits/s at which the PDUs are sent (None: as fast as possible); ack_timer_seconds / ack_timer_limit:
    positive acknowledgment procedure (the EOF is sent again after ack_timer_seconds without an ACK, and the
    transaction is cancelled after ack_timer_limit attempts); transaction_timeout: seconds after which a transaction
    that has not finished is given up.
    """

    def __init__(
        self,
        sender,
        receiver,
        local_entity_id: int,
        remote_entity_id: int,
        apid: int,
        max_pdu_size: int,
        bitrate: float | None,
        log: Callable[[str], None] = print,
        max_queued_files: int = 16,
        # TODO(@Louis): the three values below are first guesses, not tuned: EOF sent again after 2 s without an ACK,
        # 5 attempts, and a whole transfer given up after 60 s. What should they be for the lunar link (round-trip
        # time, largest image at the cfdp_bitrate)? Yamcs has the matching nakTimeout / nakLimit / inactivityTimeout
        # in its CfdpService (yamcs.workshop.yaml).
        ack_timer_seconds: float = 2.0,
        ack_timer_limit: int = 5,
        transaction_timeout: float = 60.0,
    ) -> None:
        if not 0 <= apid <= MAX_APID:
            raise ValueError(f"apid must be between 0 and {MAX_APID}, got {apid}")
        if bitrate is not None and bitrate <= 0:
            raise ValueError(f"bitrate must be positive, got {bitrate}")
        self._sender = sender
        self._receiver = receiver
        self._apid = apid
        self._bitrate = bitrate
        self._log = log
        self._transaction_timeout = transaction_timeout
        self._remote_id = UnsignedByteField(remote_entity_id, ENTITY_ID_BYTES)
        self._sequence_count = 0  # of the Space Packets sent
        self._filestore = MemoryFilestore()
        self._user = _User(self._filestore)
        sequence_numbers = SeqCountProvider(8 * SEQUENCE_NUMBER_BYTES)
        sequence_numbers.count = int(time.time() * 1000) % 2 ** (8 * SEQUENCE_NUMBER_BYTES)
        remote = RemoteEntityConfig(
            entity_id=self._remote_id,
            max_file_segment_len=None,
            max_packet_len=max_pdu_size,
            closure_requested=True,
            crc_on_transmission=False,
            default_transmission_mode=TransmissionMode.ACKNOWLEDGED,
            crc_type=ChecksumType.MODULAR,
            positive_ack_timer_interval_seconds=ack_timer_seconds,
            positive_ack_timer_expiration_limit=ack_timer_limit,
        )
        self._handler = SourceHandler(
            LocalEntityConfig(UnsignedByteField(local_entity_id, ENTITY_ID_BYTES), IndicationConfig(), _Faults()),
            self._user,
            RemoteEntityConfigTable([remote]),
            _CheckTimers(ack_timer_seconds),
            sequence_numbers,
        )
        self._queue: queue.Queue = queue.Queue(maxsize=max_queued_files)
        threading.Thread(target=self._transfer_queued_files, name="cfdp file transmitter", daemon=True).start()

    def queue_for_transmit(self, bucket_name: str, object_name: str, data: bytes) -> bool:
        """Queue a file for bucket_name, stored there as object_name. False, and logged, if it is not queued: the file
        is then not on the ground. A transfer that fails later is only logged."""
        try:
            self._queue.put_nowait((bucket_name, object_name, data))
        except queue.Full:
            self._log(
                f"[Yamcs] {object_name}: not sent, {self._queue.maxsize} files already wait for the CFDP link "
                "(bitrate too low?)"
            )
            return False
        return True

    def wait_until_sent(self) -> None:
        """Block until every queued file is transferred (or given up)."""
        self._queue.join()

    def _transfer_queued_files(self) -> None:
        """Body of the background thread: takes the queued files one by one and transfers each."""
        while True:
            bucket_name, object_name, data = self._queue.get()
            try:
                self._transfer(bucket_name, object_name, data)
            except Exception as exc:  # the thread must survive a failed transfer
                self._log(f"[Yamcs] {object_name}: CFDP transfer failed: {exc!r}")
                self._handler.reset()
            finally:
                self._queue.task_done()

    def _transfer(self, bucket_name: str, object_name: str, data: bytes) -> None:
        source = Path("/") / object_name
        self._filestore.put(source, data)
        self._user.outcome = _Outcome()
        try:
            request = PutRequest(
                destination_id=self._remote_id,
                source_file=source,
                dest_file=Path(f"{bucket_name}:{object_name}"),
                trans_mode=TransmissionMode.ACKNOWLEDGED,
                closure_requested=True,
            )
            if not self._handler.put_request(request):
                raise RuntimeError("the CFDP source handler is busy")
            deadline = time.monotonic() + self._transaction_timeout
            packet = None
            while self._handler.state != CfdpState.IDLE:
                if time.monotonic() > deadline:
                    self._handler.reset()
                    self._log(f"[Yamcs] {object_name}: CFDP transfer given up after {self._transaction_timeout:g} s")
                    return
                self._step(packet)
                sent = self._send_ready_pdus()
                packet = self._next_pdu(timeout=0.0 if sent else 0.05)
        finally:
            self._filestore.remove(source)
        self._report(object_name)

    def _step(self, packet) -> None:
        """Run the source handler, with the PDU received from Yamcs if any. A PDU the handler rejects (e.g. a
        duplicate) is logged and skipped."""
        try:
            self._handler.state_machine(packet)
        except REJECTED_PDU as exc:
            self._log(f"[Yamcs] CFDP: {type(packet).__name__} ignored: {exc!r}")
            self._handler.state_machine()

    def _send_ready_pdus(self) -> bool:
        sent = False
        while (holder := self._handler.get_next_packet()) is not None:
            packet = self._tm_packet(holder.pdu.pack())
            self._sender.send(packet)
            sent = True
            if self._bitrate is not None:
                time.sleep(8 * len(packet) / self._bitrate)
        return sent

    def _next_pdu(self, timeout: float):
        """The next PDU from Yamcs for the source handler, or None."""
        datagram = self._receiver.receive(timeout)
        if datagram is None:
            return None
        if len(datagram) <= PRIMARY_HEADER_BYTES:
            self._log(f"[Yamcs] CFDP: datagram of {len(datagram)} bytes ignored")
            return None
        first_word = struct.unpack(">H", datagram[:2])[0]
        if not first_word & TC_TYPE_BIT or first_word & MAX_APID != self._apid:
            self._log(f"[Yamcs] CFDP: packet ignored (not a TC packet on APID {self._apid})")
            return None
        try:
            pdu = PduFactory.from_raw(datagram[PRIMARY_HEADER_BYTES:])
        except ValueError as exc:
            self._log(f"[Yamcs] CFDP: PDU not decoded: {exc}")
            return None
        if pdu is None or get_packet_destination(pdu) != PacketDestination.SOURCE_HANDLER:
            return None
        if pdu.transaction_seq_num != self._handler.transaction_seq_num:
            return None  # late PDU of an earlier transaction
        return pdu

    def _tm_packet(self, pdu: bytes) -> bytes:
        data_field = secondary_header(time.time()) + pdu
        packet = primary_header(self._apid, self._sequence_count, len(data_field)) + data_field
        self._sequence_count = (self._sequence_count + 1) % SEQUENCE_COUNT_MODULO
        return packet

    def _report(self, object_name: str) -> None:
        outcome = self._user.outcome
        finished = outcome.finished.finished_params if outcome.finished is not None else None
        if (
            finished is not None
            and finished.condition_code == ConditionCode.NO_ERROR
            and finished.delivery_code == DeliveryCode.DATA_COMPLETE
        ):
            return
        reason = outcome.fault.name if outcome.fault is not None else None
        if reason is None and finished is not None:
            reason = f"{finished.condition_code.name}, {finished.delivery_code.name}"
        self._log(f"[Yamcs] {object_name}: CFDP transfer failed ({reason or 'no Finished PDU'})")
