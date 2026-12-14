__author__ = "Aleksa Stanivuk"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import logging
import time
from abc import ABC, abstractmethod
from typing import Any, Callable, Mapping

from yamcs.client import YamcsClient

from src.tmtc import camera_naming
from src.tmtc.ccsds_tm_encoder import CcsdsTmPacketizer, CcsdsTmTransmitter, UdpTmSender
from src.tmtc.cfdp_file_transmitter import CfdpFileTransmitter, UdpPduReceiver
from src.tmtc.commands_handler import CommandsHandler, check_camera_argument
from src.tmtc.drive_handler import DriveHandler
from src.tmtc.images_handler import ImagesHandler
from src.tmtc.intervals_handler import IntervalsHandler
from src.tmtc.mdb_parsing_service import MdbParsingService, ServerMdb
from src.tmtc.obc_handler import ObcHandler
from src.tmtc.streaming_imagery_transmitter import StreamingImageryTransmitter
from src.tmtc.tm_collector import TMCollector
from src.tmtc.yamcs_contract import check_contract

logging.getLogger("urllib3").setLevel(logging.WARNING)


class YamcsTMTC(ABC):
    """
    YamcsTMTC is implementation of Yamcs-TMTC framework.
    It allows to control a robot instance, by receiving TCs from Yamcs and sending TM to Yamcs.

    It is not intended to be used standalone, but as a class that is inherited by a rover controller.
    Take a look at mission_specific/pragyaan/tmtct/PragyaanController for reference implementation of how YamcsTMTC should be utilized for a specific rover context.

    The class provides handlers that enable working with general concepts of Yamcs-TMTC framework, that would be used by any rover.
    YamcsTMTC is not constrained by specific rover implementation and functionalities, but is implemented on a high level.
    Specific rover controller classes are intended to adhere to the required rover functionalities by building upon the concepts
    provided by YamcsTMTC.

    Description of handlers:
        IntervalsHandler - allows for easy handling of intervals, thus enables scheduling (non-)repeating tasks in intervals.
        ObcHandler - facilitates work with rover's OBC, such as updating the rover's state from a central point.
        DriveHandler - handles commanding of rover's drive mechanichs by transfering high level commands in term of speed and distance
                            into low level wheel movements.
        CommandsHandler - handles addition and execution of commands coming from Yamcs by conducing mapping between the predefined commands and
                            specific functions (functions are implemented inside specific rover controllers that will utilize the CommandsHandler)
        ImagesHandler - facilitates working with Yamcs bucket storages for saving the images created inside the simulator
        TMCollector - holds the latest value of every TM parameter, to be periodically packed into a CCSDS packet and sent to Yamcs
                            (created empty; parameters are defined by the inheriting controllers)

    TM transport (see transmit_TM): the TM packets of the server MDB (ServerMdb.tm_packets), encoded by
        CcsdsTmPacketizer and sent over UDP to the Yamcs TM link (tm_send_address:tm_send_port of the mode yaml
        instance_conf, link udp-in)
    Streaming images: CCSDS packets over UDP to their own Yamcs link (imagery_send_address:imagery_send_port, link
        imagery-in), see StreamingImageryTransmitter
    Other images (on-command, depth, lander, monitoring, payload): files over CFDP class 2, PDUs over UDP to the Yamcs
        cfdp-in link (cfdp_send_address:cfdp_send_port) and back from its cfdp-out link (cfdp_receive_address:
        cfdp_receive_port), see CfdpFileTransmitter
    The Yamcs HTTP API is only used for setup: fetching the MDB, the startup check and preparing the image buckets.

    At construction the MDB (TM/TC definitions) is fetched from the Yamcs server for the space systems listed in
    `mdb_space_systems`. start() then runs the startup in order: check_yamcs_server() checks the MDB and the storage
    buckets against what this robot and controller send and handle (src/tmtc/yamcs_contract.py) and aborts if
    something is missing; old images are cleared if configured; commands are registered; telemetry starts.

    Inheriting controllers implement two abstract methods (check PragyaanController for ref. impl.):
        command_handlers() - commands-yaml key -> (handler, argument names it takes). setup_command_callbacks registers
                             each handler for its command with the CommandsHandler, and check_yamcs_server verifies
                             the command and its arguments exist in the server MDB.
        start_transmitting_TM - utilizes IntervalsHandler to periodically transmit the parameters collected inside TMCollector to Yamcs

    """

    # Streaming telemetry the controller's TM collector collects per rgba camera (STREAMING_FIELDS of
    # src/mission_specific/<robot>/tmtc/enums.py); the startup check expects them in the server MDB.
    CAMERA_STREAMING_FIELDS: tuple[str, ...] = ()

    def __init__(
        self,
        yamcs_instance_conf,
        yamcs_conf,
        robot_name,
        robot_RG,
        robot,
    ) -> None:
        yamcs_client = YamcsClient(yamcs_instance_conf["address"])
        self._yamcs_processor = yamcs_client.get_processor(
            instance=yamcs_instance_conf["instance"], processor=yamcs_instance_conf["processor"]
        )
        self._robot_name = robot_name
        self._robot_RG = robot_RG
        self._yamcs_conf = yamcs_conf
        self._robot = robot
        self._storage = yamcs_client.get_storage_client()
        self._mdb: ServerMdb = MdbParsingService.load_from_server(
            yamcs_client.get_mdb(yamcs_instance_conf["instance"]), yamcs_conf["mdb_space_systems"]
        )
        # creating the five generic handlers for the main functions of the robot
        self._intervals_handler: IntervalsHandler = IntervalsHandler()
        self._obc_handler: ObcHandler = ObcHandler(self._robot, self._intervals_handler)
        self._drive_handler: DriveHandler = DriveHandler(self._robot, self._intervals_handler, self._obc_handler)
        self._commands_handler: CommandsHandler = CommandsHandler(
            self._yamcs_processor, yamcs_instance_conf, self._mdb.registry
        )
        self._images_handler: ImagesHandler = ImagesHandler(self._storage, yamcs_conf["images"], robot.cameras)
        self._tm_collector: TMCollector = TMCollector()  # TM parameters are defined by the inheriting controllers

        self._tm_send_target = (yamcs_instance_conf.get("tm_send_address"), yamcs_instance_conf.get("tm_send_port"))
        self._imagery_send_target = (
            yamcs_instance_conf.get("imagery_send_address"),
            yamcs_instance_conf.get("imagery_send_port"),
        )
        self._imagery_max_payload_size = yamcs_instance_conf.get("imagery_max_payload_size")
        self._imagery_bitrate = yamcs_instance_conf.get("imagery_bitrate")
        self._yamcs_instance_conf = yamcs_instance_conf  # CFDP settings (cfdp_*), see _setup_file_transfer
        self._tm_transmitter: CcsdsTmTransmitter | None = None  # created by start(), once the MDB is checked

    def start(self, commands_conf) -> None:
        """Startup in Yamcs mode, once the controller is built."""
        self.check_yamcs_server()
        self._images_handler.prepare_buckets()
        self.setup_command_callbacks(commands_conf)
        self._setup_tm_transport()
        self._setup_streaming_imagery()
        self._setup_file_transfer()
        self.start_transmitting_TM()

    def _setup_tm_transport(self) -> None:
        address, port = self._tm_send_target
        if address is None or port is None:
            raise ValueError("the CCSDS TM needs tm_send_address and tm_send_port in the mode yaml instance_conf")
        packetizer = CcsdsTmPacketizer(self._mdb.tm_packets, self._mdb.tm_types)
        self._tm_transmitter = CcsdsTmTransmitter(
            packetizer, UdpTmSender(address, port), log=lambda message: print(message, flush=True)
        )
        print(
            f"[Yamcs] TM as CCSDS packets to {address}:{port}: "
            + ", ".join(f"{p['name']} (APID {p['apid']})" for p in packetizer.packets.values()),
            flush=True,
        )

    def _setup_streaming_imagery(self) -> None:
        address, port = self._imagery_send_target
        settings = {
            "imagery_send_address": address,
            "imagery_send_port": port,
            "imagery_max_payload_size": self._imagery_max_payload_size,
            "imagery_bitrate": self._imagery_bitrate,
        }
        missing = [key for key, value in settings.items() if value is None]
        if missing:
            raise ValueError(f"the streaming images need {', '.join(missing)} in the mode yaml instance_conf")
        streams = camera_naming.streaming_imagery_apids(self._robot.cameras, self._yamcs_conf)
        transmitter = StreamingImageryTransmitter(
            {bucket: apid for _, apid, bucket, _ in streams},
            UdpTmSender(address, port),
            self._imagery_max_payload_size,
            log=lambda message: print(message, flush=True),
            bitrate=self._imagery_bitrate,
        )
        self._images_handler.set_streaming_imagery_transmitter(transmitter)
        print(
            f"[Yamcs] streaming images as CCSDS packets to {address}:{port} "
            f"(fragments of {self._imagery_max_payload_size} bytes at {self._imagery_bitrate / 1e6:g} Mbit/s): "
            + ", ".join(f"{source} (APID {apid})" for source, apid, _, _ in streams),
            flush=True,
        )

    def _setup_file_transfer(self) -> None:
        conf = self._yamcs_instance_conf
        keys = ("cfdp_send_address", "cfdp_send_port", "cfdp_receive_address", "cfdp_receive_port", "cfdp_apid")
        keys += ("cfdp_local_entity_id", "cfdp_remote_entity_id", "cfdp_max_pdu_size", "cfdp_bitrate")
        missing = [key for key in keys if conf.get(key) is None]
        if missing:
            raise ValueError(f"the images sent over CFDP need {', '.join(missing)} in the mode yaml instance_conf")
        bitrate = conf["cfdp_bitrate"]
        max_pdu_size = conf["cfdp_max_pdu_size"]
        transmitter = CfdpFileTransmitter(
            UdpTmSender(conf["cfdp_send_address"], conf["cfdp_send_port"]),
            UdpPduReceiver(conf["cfdp_receive_address"], conf["cfdp_receive_port"]),
            local_entity_id=conf["cfdp_local_entity_id"],
            remote_entity_id=conf["cfdp_remote_entity_id"],
            apid=conf["cfdp_apid"],
            max_pdu_size=max_pdu_size,
            bitrate=bitrate,
            log=lambda message: print(message, flush=True),
        )
        self._images_handler.set_file_transmitter(transmitter)
        print(
            f"[Yamcs] other images as CFDP class 2 files to {conf['cfdp_send_address']}:{conf['cfdp_send_port']}, "
            f"replies on {conf['cfdp_receive_address']}:{conf['cfdp_receive_port']} (APID {conf['cfdp_apid']}, "
            f"PDUs of up to {max_pdu_size} bytes at {bitrate / 1e6:g} Mbit/s)",
            flush=True,
        )

    def check_yamcs_server(self) -> None:
        """Check the Yamcs server MDB and buckets against this robot and controller; raise if anything OmniLRS needs
        is missing."""
        report = check_contract(
            mdb=self._mdb,
            buckets={bucket.name for bucket in self._storage.list_buckets()},
            cameras=self._robot.cameras,
            streaming_fields=self.CAMERA_STREAMING_FIELDS,
            yamcs_conf=self._yamcs_conf,
            command_args={key: args for key, (_, args) in self.command_handlers().items()},
        )
        print(report.summary(self._yamcs_conf["mdb_space_systems"]), flush=True)
        if not report.ok:
            raise RuntimeError(
                f"The Yamcs server is missing {len(report.missing)} items OmniLRS needs (see the summary above). "
                "Regenerate the MDB and buckets from this OmniLRS checkout and restart Yamcs."
            )

    @abstractmethod
    def command_handlers(self) -> dict[str, tuple[Callable, list[str]]]:
        """Commands the robot handles: commands-yaml key -> (handler, argument names it takes, in call order)."""
        pass

    def setup_command_callbacks(self, commands_conf):
        """Register each handler of command_handlers() for its command path in the controller yaml `commands`.
        Camera commands reach their handler only with a camera of the command's camera type (check_camera_argument)."""
        for key, (handler, args) in self.command_handlers().items():
            path = commands_conf[key]
            self._commands_handler.add_command(
                path, check_camera_argument(handler, path, args, self._robot.cameras), args=args
            )

    @abstractmethod
    def start_transmitting_TM(self):
        """Start transmitting TM from the robot to Yamcs."""
        pass

    def transmit_TM(self, snapshot: Mapping[str, Any]) -> None:
        """Send a snapshot of the TM collector (TMCollector.take_snapshot) to Yamcs: every TM packet of the MDB whose
        parameters all have a value, changed or not, generation time now (wall-clock UTC), see CcsdsTmTransmitter."""
        self._tm_transmitter.transmit(snapshot, gentime=time.time())

    # TODO: remove once Husky sends its TM through the TM collector (HuskyTransmitter is its only user)
    def transmit_to_yamcs(self, param_name, param_value):
        self._yamcs_processor.set_parameter_value(param_name, param_value)
