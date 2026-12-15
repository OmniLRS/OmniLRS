"""Streaming images as CCSDS Space Packets (CCSDS 133.0-B), on their own Yamcs link (imagery-in), not the TM link.

The image file (PNG) is cut into fragments of at most max_payload_size bytes, each sent as one TM packet (one UDP
datagram) on the APID of its stream, read from the server MDB (ServerMdb.imagery_apids). Big-endian:

    primary header    6 bytes   version 0, type TM, secondary header flag 1, APID (11 bits);
                                sequence flags: 0b01 first, 0b00 continuation, 0b10 last fragment of an image,
                                0b11 an image in a single packet; source sequence count per APID (14 bits);
                                packet data length = total length - 7
    secondary header  6 bytes   generation time: uint32 seconds + uint16 1/65536 s since 1970-01-01 UTC
    imagery header    8 bytes   image number (uint32), fragment index (uint16), fragment count (uint16)
    fragment                    up to max_payload_size bytes of the image file

The packets are sent by a background thread at `bitrate` (bits/s), as a link of that rate would: sending a whole image
at once overflows the receive buffer of the Yamcs UDP link (about 200 kB on Linux) and loses most of its fragments.
Images wait in a queue of at most `max_queued_images`; an image that does not fit is dropped (and logged) whole.

The image number is the one of the bucket object name (<bucket>_<number:04d>.png). Yamcs (StreamingImageryService,
yamcs-mission-control-pragyaan) reassembles the fragments of an image, stores it in the camera's streaming bucket and
sets its metadata parameters (number, name, url_*); an image with missing fragments is stored there
with what arrived.

Standard library only, so it runs without Isaac Sim.
"""

__author__ = "Aleksa Stanivuk"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import queue
import struct
import threading
import time
from typing import Callable, Mapping

from src.tmtc.ccsds_tm_encoder import (
    CONTINUATION,
    FIRST_SEGMENT,
    LAST_SEGMENT,
    MAX_PACKET_BYTES,
    PRIMARY_HEADER_BYTES,
    SECONDARY_HEADER_BYTES,
    SEQUENCE_COUNT_MODULO,
    STANDALONE,
    primary_header,
    secondary_header,
)

IMAGERY_HEADER = struct.Struct(">IHH")  # image number, fragment index, fragment count
MAX_FRAGMENTS = (1 << 16) - 1
MAX_UDP_PAYLOAD_BYTES = 65507  # IPv4: 65535 - 20 (IP header) - 8 (UDP header)
# A packet must fit a CCSDS packet and a UDP datagram (the smaller of the two)
MAX_PAYLOAD_SIZE = (
    min(MAX_PACKET_BYTES, MAX_UDP_PAYLOAD_BYTES) - PRIMARY_HEADER_BYTES - SECONDARY_HEADER_BYTES - IMAGERY_HEADER.size
)


def fragment_flags(index: int, count: int) -> int:
    """CCSDS sequence flags of fragment `index` of `count`."""
    if count == 1:
        return STANDALONE
    if index == 0:
        return FIRST_SEGMENT
    return LAST_SEGMENT if index == count - 1 else CONTINUATION


class StreamingImageryTransmitter:
    """Sends the streaming images of the rgba cameras, cut into CCSDS packets, with a sequence count per APID.

    apids: streaming bucket name -> APID (ServerMdb.imagery_apids of the server MDB); sender: has send(bytes)
    (ccsds_tm_encoder.UdpTmSender to the imagery-in link); bitrate: bits/s at which the packets are sent, by a
    background thread (None: sent at once, by the caller of transmit, e.g. in tests).
    """

    def __init__(
        self,
        apids: Mapping[str, int],
        sender,
        max_payload_size: int,
        log: Callable[[str], None] = print,
        bitrate: float | None = None,
        max_queued_images: int = 4,
    ) -> None:
        if not 1 <= max_payload_size <= MAX_PAYLOAD_SIZE:
            raise ValueError(f"max_payload_size must be between 1 and {MAX_PAYLOAD_SIZE}, got {max_payload_size}")
        if bitrate is not None and bitrate <= 0:
            raise ValueError(f"bitrate must be positive, got {bitrate}")
        self._apids = dict(apids)
        self._sender = sender
        self._max_payload_size = max_payload_size
        self._log = log
        self._bitrate = bitrate
        self._sequence_counts = {apid: 0 for apid in self._apids.values()}
        self._lock = threading.Lock()  # sequence counts: transmit can be called from several threads
        self._queue: queue.Queue | None = None
        if bitrate is not None:
            self._queue = queue.Queue(maxsize=max_queued_images)
            threading.Thread(target=self._send_paced, name="streaming imagery", daemon=True).start()

    def handles(self, bucket_name: str) -> bool:
        return bucket_name in self._apids

    def packets(self, bucket_name: str, image_number: int, data: bytes, gentime: float) -> list[bytes]:
        """The packets of one image (`data`: the image file); advances the sequence count of its APID."""
        apid = self._apids[bucket_name]
        size = self._max_payload_size
        fragments = [data[start : start + size] for start in range(0, len(data), size)] or [b""]
        if len(fragments) > MAX_FRAGMENTS:
            raise ValueError(f"image of {len(data)} bytes needs more than {MAX_FRAGMENTS} fragments of {size} bytes")
        time_header = secondary_header(gentime)
        packets = []
        with self._lock:
            for index, fragment in enumerate(fragments):
                data_field = time_header + IMAGERY_HEADER.pack(image_number, index, len(fragments)) + fragment
                count = self._sequence_counts[apid]
                packets.append(primary_header(apid, count, len(data_field), fragment_flags(index, len(fragments))))
                packets[-1] += data_field
                self._sequence_counts[apid] = (count + 1) % SEQUENCE_COUNT_MODULO
        return packets

    def queue_for_transmit(self, bucket_name: str, image_number: int, data: bytes, gentime: float) -> bool:
        """Queue one image for the sending thread (without a bitrate: send it at once). False, and logged, if it is
        not queued: the image is then not on the ground. With a bitrate, a packet that fails later in the sending
        thread is only logged."""
        label = f"[Yamcs] streaming image {image_number} of {bucket_name}"
        if self._queue is not None and self._queue.full():
            # checked before building the packets, so that a dropped image does not use up sequence counts
            self._log(f"{label}: not sent, {self._queue.maxsize} images already wait for the link (bitrate too low?)")
            return False
        try:
            packets = self.packets(bucket_name, image_number, data, gentime)
            if self._queue is not None:
                self._queue.put_nowait((label, packets))  # only this thread adds images: there is room
                return True
            for packet in packets:
                self._sender.send(packet)
        except (OSError, ValueError) as exc:
            self._log(f"{label}: not sent: {exc}")
            return False
        return True

    def wait_until_sent(self) -> None:
        """Block until every queued image is sent (with a bitrate)."""
        if self._queue is not None:
            self._queue.join()

    def _send_paced(self) -> None:
        while True:
            label, packets = self._queue.get()
            try:
                for packet in packets:
                    self._sender.send(packet)
                    time.sleep(8 * len(packet) / self._bitrate)
            except OSError as exc:
                self._log(f"{label}: not sent: {exc}")
            finally:
                self._queue.task_done()
