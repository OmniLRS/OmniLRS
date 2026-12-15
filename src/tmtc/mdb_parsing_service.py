import binascii
import posixpath
import struct
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

# Space system of the rover MDB (/Rover/datalink) declaring the APIDs of the packets of the other links: one container
# per image stream under imagery/ (named after its bucket), and the CFDP container cfdp. They carry only the APID
# condition (yamcs-mission-control-pragyaan mdb/generate_mdb_rover.py, "TM data link").
DATALINK_SYSTEM = "datalink"


@dataclass
class ServerMdb:
    """What OmniLRS uses from the Yamcs server MDB (XTCE exported by the server)"""

    space_systems: set[str] = field(default_factory=set) # qualified names of every space system, e.g. "/Rover/camera/NavCam_left/streaming
    parameters: set[str] = field(default_factory=set) # qualified names of every parameter, e.g. "/Rover/battery_charge"
    commands: dict[str, dict] = field(default_factory=dict) # qualified command name -> {"name", "full_name", "root_system", "args": [{"name", "type", "spec"}]}
    registry: dict[bytes, dict] = field(default_factory=dict) # wire command name (bytes) -> command, for decoding the TC payloads Yamcs sends over UDP
    tm_types: dict[str, dict] = field(default_factory=dict) # qualified parameter name -> encoding spec, for every parameter whose type has a data encoding OmniLRS 
                                                            #   can write (see MdbParsingService._parse_tm_type); used to encode the TM packets
    tm_packets: dict[str, dict] = field(default_factory=dict) # qualified name of every TM packet container -> {"name", "apid", "header_bits", "entries"}: the
                                                                # containers restricted to a CCSDS APID, with the qualified names of their parameters in order (the entries of
                                                                # the container itself; header_bits is the size of the entries of its base containers, i.e. the packet header)
    imagery_apids: dict[str, int] = field(default_factory=dict) # streaming image bucket name -> APID of its packets on the imagery link (containers
                                                                # <system>/datalink/imagery/<bucket>, restricted to that APID)
    cfdp_apid: int | None = None # APID of the CFDP PDU packets, both directions (container <system>/datalink/cfdp)

    def apids(self) -> dict[int, str]:
        """APID -> what uses it, for every packet of the MDB: TM packets, image streams, CFDP. Raises ValueError if two
        packets have the same APID."""
        users = [(packet["apid"], name) for name, packet in self.tm_packets.items()]
        users += [(apid, f"image stream {bucket}") for bucket, apid in self.imagery_apids.items()]
        if self.cfdp_apid is not None:
            users.append((self.cfdp_apid, "CFDP"))
        apids = {}
        for apid, user in users:
            if apids.setdefault(apid, user) != user:
                raise ValueError(f"{apids[apid]!r} and {user!r} have the same APID {apid}")
        return apids

    def merge(self, other: "ServerMdb") -> None:
        if None not in (self.cfdp_apid, other.cfdp_apid) and self.cfdp_apid != other.cfdp_apid:
            raise ValueError(f"Two CFDP APIDs in the MDB: {self.cfdp_apid} and {other.cfdp_apid}")
        merged = ServerMdb(
            tm_packets={**self.tm_packets, **other.tm_packets},
            imagery_apids={**self.imagery_apids, **other.imagery_apids},
            cfdp_apid=self.cfdp_apid if self.cfdp_apid is not None else other.cfdp_apid,
        )
        merged.apids()  # raises if two packets have the same APID
        for wire_name, spec in other.registry.items():
            existing = self.registry.get(wire_name)
            if existing is not None and existing["full_name"] != spec["full_name"]:
                raise ValueError(
                    f"Ambiguous command wire name across MDB space systems: {wire_name!r}\n"
                    f"Existing: {existing['full_name']}\n"
                    f"New:      {spec['full_name']}\n"
                    "UDP payload alone cannot disambiguate these commands."
                )
            self.registry[wire_name] = spec
        self.space_systems |= other.space_systems
        self.parameters |= other.parameters
        self.commands.update(other.commands)
        self.tm_types.update(other.tm_types)
        self.tm_packets.update(other.tm_packets)
        self.imagery_apids.update(other.imagery_apids)
        self.cfdp_apid = merged.cfdp_apid


class MdbParsingService:
    """Parses the XTCE that the Yamcs server exports into a ServerMdb."""

    @classmethod
    def load_from_server(cls, mdb_client, space_systems: list[str]) -> ServerMdb:
        """Export and parse each space system, e.g. ["/Rover", "/Lander"], from a yamcs-client MDBClient."""
        mdb = ServerMdb()
        for name in space_systems:
            mdb.merge(cls.parse_xtce(mdb_client.export_space_system(name), name))
        return mdb

    @classmethod
    def parse_xtce(cls, xml_text: str, qualified_name: str) -> ServerMdb:
        """Parse an exported space system. qualified_name is its MDB path (the root element only carries its name)."""
        root = ET.fromstring(xml_text)
        if _tag(root) != "SpaceSystem":
            raise ValueError(f"Expected a SpaceSystem root element for {qualified_name!r}, got {_tag(root)!r}")

        systems = []  # (qualified name, element)
        cls._collect_space_systems(root, "/" + qualified_name.strip("/"), systems)

        mdb = ServerMdb()
        type_table = {}
        param_types = {}  # qualified parameter type name -> (element, path of its space system)
        param_type_refs = {}  # qualified parameter name -> (parameterTypeRef, path of its space system)
        containers = {}  # qualified container name -> (element, path of its space system)
        for path, system in systems:
            mdb.space_systems.add(path)
            for meta in _children(system, "TelemetryMetaData"):
                for param_set in _children(meta, "ParameterSet"):
                    for param in _children(param_set, "Parameter"):
                        mdb.parameters.add(f"{path}/{param.attrib['name']}")
                        param_type_refs[f"{path}/{param.attrib['name']}"] = (param.attrib["parameterTypeRef"], path)
                for type_set in _children(meta, "ParameterTypeSet"):
                    for param_type in type_set:
                        param_types[f"{path}/{param_type.attrib['name']}"] = (param_type, path)
                for container_set in _children(meta, "ContainerSet"):
                    for container in _children(container_set, "SequenceContainer"):
                        containers[f"{path}/{container.attrib['name']}"] = (container, path)
            for meta in _children(system, "CommandMetaData"):
                for type_set in _children(meta, "ArgumentTypeSet"):
                    for arg_type in type_set:
                        spec = cls._parse_argument_type(arg_type)
                        if spec is not None:
                            type_table[f"{path}/{arg_type.attrib['name']}"] = spec

        for path, system in systems:
            for meta in _children(system, "CommandMetaData"):
                for cmd_set in _children(meta, "MetaCommandSet"):
                    for cmd in _children(cmd_set, "MetaCommand"):
                        cls._add_command(mdb, cmd, path, type_table)

        for name, (ref, path) in param_type_refs.items():
            type_name = _resolve_ref(ref, path, param_types)
            spec = cls._parse_tm_type(type_name, param_types) if type_name is not None else None
            if spec is not None:
                mdb.tm_types[name] = spec
        cls._add_tm_packets(mdb, containers)
        mdb.apids()  # raises if two packets have the same APID
        return mdb

    @classmethod
    def _parse_tm_type(cls, type_name: str, param_types: dict) -> dict | None:
        element, path = param_types[type_name]
        kind = _tag(element)
        if kind == "AggregateParameterType":
            members = []
            for member_list in _children(element, "MemberList"):
                for member in _children(member_list, "Member"):
                    member_type = _resolve_ref(member.attrib["typeRef"], path, param_types)
                    spec = cls._parse_tm_type(member_type, param_types) if member_type is not None else None
                    if spec is None:
                        return None
                    members.append((member.attrib["name"], spec))
            return {"kind": "aggregate", "members": members}
        if kind == "ArrayParameterType":
            element_type = _resolve_ref(element.attrib["arrayTypeRef"], path, param_types)
            spec = cls._parse_tm_type(element_type, param_types) if element_type is not None else None
            dimensions = [dim for dim_list in _children(element, "DimensionList") for dim in _children(dim_list, "Dimension")]
            if spec is None or len(dimensions) != 1:
                return None
            start = _fixed_value(_child(dimensions[0], "StartingIndex"))
            end = _fixed_value(_child(dimensions[0], "EndingIndex"))
            if start is None or end is None:
                return None  # dynamic size
            return {"kind": "array", "element": spec, "length": end - start + 1}
        spec = cls._parse_argument_type(element)
        if spec is None or spec["kind"] == "string":
            return None
        return spec

    @classmethod
    def _add_tm_packets(cls, mdb: ServerMdb, containers: dict) -> None:

        def entries(name: str) -> list[str]:
            element, path = containers[name]
            refs = [
                entry.attrib["parameterRef"]
                for entry_list in _children(element, "EntryList")
                for entry in entry_list
                if _tag(entry) == "ParameterRefEntry"
            ]
            others = [
                _tag(entry)
                for entry_list in _children(element, "EntryList")
                for entry in entry_list
                if _tag(entry) != "ParameterRefEntry"
            ]
            if others:
                raise ValueError(f"TM container {name!r}: unsupported entries {others} (only ParameterRefEntry)")
            resolved = []
            for ref in refs:
                param = _resolve_ref(ref, path, mdb.parameters)
                if param is None:
                    raise ValueError(f"TM container {name!r}: unknown parameter {ref!r}")
                resolved.append(param)
            return resolved

        def base_of(name: str) -> tuple[str | None, int | None]:
            """(qualified base container name, APID of the restriction criteria) of a container."""
            element, path = containers[name]
            base = _child(element, "BaseContainer")
            if base is None:
                return None, None
            base_name = _resolve_ref(base.attrib["containerRef"], path, containers)
            if base_name is None:
                raise ValueError(f"TM container {name!r}: unknown base container {base.attrib['containerRef']!r}")
            apid = None
            for condition in base.iter():
                if _tag(condition) != "Condition":
                    continue
                ref = _child(condition, "ParameterInstanceRef")
                operator = _child(condition, "ComparisonOperator")
                value = _child(condition, "Value")
                if ref is None or value is None or not ref.attrib.get("parameterRef", "").endswith("apid"):
                    continue
                if operator is not None and operator.text.strip() != "==":
                    continue
                apid = int(value.text.strip())
            return base_name, apid

        for name, (_, path) in containers.items():
            base_name, apid = base_of(name)
            if apid is None:
                continue
            # Packets of the other links: only their APID (the processor never decodes them, OmniLRS builds them)
            if path.endswith(f"/{DATALINK_SYSTEM}/imagery"):
                mdb.imagery_apids[name.rsplit("/", 1)[-1]] = apid
                continue
            if path.endswith(f"/{DATALINK_SYSTEM}"):
                if name.rsplit("/", 1)[-1] == "cfdp":
                    mdb.cfdp_apid = apid
                continue
            header = []
            seen = {name}
            while base_name is not None:
                if base_name in seen:
                    raise ValueError(f"TM container {name!r}: cyclic base containers")
                seen.add(base_name)
                header = entries(base_name) + header
                base_name, _ = base_of(base_name)
            header_bits = 0
            for param in header:
                spec = mdb.tm_types.get(param)
                if spec is None:
                    raise ValueError(f"TM container {name!r}: header parameter {param!r} has no data encoding")
                header_bits += _size_bits(spec)
            mdb.tm_packets[name] = {
                "name": name.rsplit("/", 1)[-1],
                "apid": apid,
                "header_bits": header_bits,
                "entries": entries(name),
            }

    @classmethod
    def _collect_space_systems(cls, system, path, out):
        out.append((path, system))
        for child in _children(system, "SpaceSystem"):
            cls._collect_space_systems(child, f"{path}/{child.attrib['name']}", out)

    @staticmethod
    def _parse_argument_type(arg_type) -> dict | None:
        """Spec of a scalar argument type, or of the same scalar parameter type (e.g. IntegerParameterType)."""
        kind = _tag(arg_type).replace("ParameterType", "ArgumentType")

        if kind in ("EnumeratedArgumentType", "BooleanArgumentType", "IntegerArgumentType"):
            enc = _child(arg_type, "IntegerDataEncoding")
            if enc is None:
                return None
            size_bits = int(enc.attrib.get("sizeInBits", "8"))
            byte_order = _byte_order(enc)
            if kind == "EnumeratedArgumentType":
                mapping = {
                    int(enum.attrib["value"]): enum.attrib["label"]
                    for enum_list in _children(arg_type, "EnumerationList")
                    for enum in _children(enum_list, "Enumeration")
                }
                return {"kind": "enum", "size_bits": size_bits, "byte_order": byte_order, "mapping": mapping}
            if kind == "BooleanArgumentType":
                return {
                    "kind": "bool",
                    "size_bits": size_bits,
                    "byte_order": byte_order,
                    "mapping": {
                        0: arg_type.attrib.get("zeroStringValue", "False"),
                        1: arg_type.attrib.get("oneStringValue", "True"),
                    },
                }
            return {
                "kind": "int",
                "size_bits": size_bits,
                "byte_order": byte_order,
                "signed": enc.attrib.get("encoding", "unsigned") != "unsigned",
            }

        if kind == "FloatArgumentType":
            enc = _child(arg_type, "FloatDataEncoding")
            if enc is None:
                return None
            return {
                "kind": "float",
                "size_bits": int(enc.attrib.get("sizeInBits", "32")),
                "byte_order": _byte_order(enc),
            }

        if kind == "StringArgumentType":
            term = next((el for el in arg_type.iter() if _tag(el) == "TerminationChar"), None)
            termination_char = int(term.text.strip(), 16) if term is not None and term.text else None
            return {"kind": "string", "termination_char": termination_char}

        return None  # types OmniLRS cannot decode; an error only if a command uses them

    @classmethod
    def _add_command(cls, mdb: ServerMdb, cmd, path: str, type_table: dict) -> None:
        full_name = f"{path}/{cmd.attrib['name']}"

        args = []
        for arg_list in _children(cmd, "ArgumentList"):
            for arg in _children(arg_list, "Argument"):
                type_name = _resolve_ref(arg.attrib["argumentTypeRef"], path, type_table)
                if type_name is None:
                    raise ValueError(
                        f"Unsupported or unknown argument type: {arg.attrib['argumentTypeRef']} in command '{full_name}'"
                    )
                args.append({"name": arg.attrib["name"], "type": type_name, "spec": type_table[type_name]})

        command = {
            "name": cmd.attrib["name"],
            "full_name": full_name,
            "root_system": full_name.strip("/").split("/")[0],
            "args": args,
        }
        mdb.commands[full_name] = command

        # The wire command name is the FixedValueEntry Yamcs puts first in the UDP payload
        fixed = next((el for el in cmd.iter() if _tag(el) == "FixedValueEntry"), None)
        if fixed is None:
            return
        wire_name = binascii.unhexlify(fixed.attrib["binaryValue"])
        if wire_name in mdb.registry:
            raise ValueError(
                f"Duplicate wire command name {wire_name!r}. "
                f"Commands: '{mdb.registry[wire_name]['full_name']}' and '{full_name}'"
            )
        mdb.registry[wire_name] = command

    @staticmethod
    def decode_tc_payload(payload, registry):
        for wire_name, cmd in registry.items():
            if not payload.startswith(wire_name):
                continue

            pos = len(wire_name)
            args_out = {}
            raw_args = {}

            for arg in cmd["args"]:
                arg_name = arg["name"]
                spec = arg["spec"]
                arg_type = spec["kind"]

                remaining = payload[pos:]

                if arg_type == "enum":
                    raw, consumed = MdbParsingService._decode_int(
                        remaining, spec["size_bits"], False, spec["byte_order"]
                    )
                    pos += consumed
                    raw_args[arg_name] = raw
                    args_out[arg_name] = spec["mapping"].get(raw, f"UNKNOWN({raw})")

                elif arg_type == "bool":
                    raw, consumed = MdbParsingService._decode_int(
                        remaining, spec["size_bits"], False, spec["byte_order"]
                    )
                    pos += consumed
                    raw_args[arg_name] = raw
                    args_out[arg_name] = bool(raw)

                elif arg_type == "int":
                    raw, consumed = MdbParsingService._decode_int(
                        remaining, spec["size_bits"], spec["signed"], spec["byte_order"]
                    )
                    pos += consumed
                    raw_args[arg_name] = raw
                    args_out[arg_name] = raw

                elif arg_type == "float":
                    raw, consumed = MdbParsingService._decode_float(remaining, spec["size_bits"], spec["byte_order"])
                    pos += consumed
                    raw_args[arg_name] = raw
                    args_out[arg_name] = raw

                elif arg_type == "string":
                    raw, consumed = MdbParsingService._decode_string(remaining, spec["termination_char"])
                    pos += consumed
                    raw_args[arg_name] = raw
                    args_out[arg_name] = raw

                else:
                    raise ValueError(f"Unsupported decoded argument kind: {arg_type}")

            return {
                "name": cmd["name"],
                "full_name": cmd["full_name"],
                "root_system": cmd["root_system"],
                "arguments": args_out,
                "raw_arguments": raw_args,
            }

        return None

    @staticmethod
    def _decode_int(data: bytes, size_bits: int, signed: bool = False, byte_order: str = "big") -> tuple[int, int]:
        size_bytes = size_bits // 8
        if len(data) < size_bytes:
            raise ValueError("Not enough bytes to decode integer")
        value = int.from_bytes(data[:size_bytes], byteorder=byte_order, signed=signed)
        return value, size_bytes

    @staticmethod
    def _decode_float(data: bytes, size_bits: int, byte_order: str = "big") -> tuple[float, int]:
        if size_bits == 32:
            fmt = ">f" if byte_order == "big" else "<f"
            size_bytes = 4
        elif size_bits == 64:
            fmt = ">d" if byte_order == "big" else "<d"
            size_bytes = 8
        else:
            raise ValueError(f"Unsupported float size: {size_bits} bits")

        if len(data) < size_bytes:
            raise ValueError("Not enough bytes to decode float")

        value = struct.unpack(fmt, data[:size_bytes])[0]
        return value, size_bytes

    @staticmethod
    def _decode_string(data: bytes, termination_char: int | None) -> tuple[str, int]:
        if termination_char is None:
            raise ValueError("String argument missing termination char")

        try:
            end_idx = data.index(bytes([termination_char]))
        except ValueError as exc:
            raise ValueError("String terminator not found in payload") from exc

        value = data[:end_idx].decode("ascii")
        return value, end_idx + 1


def _tag(element) -> str:
    """Element name without its XML namespace."""
    return element.tag.rsplit("}", 1)[-1]


def _children(element, name: str) -> list:
    return [child for child in element if _tag(child) == name]


def _child(element, name: str):
    return next(iter(_children(element, name)), None)


def _fixed_value(element) -> int | None:
    fixed = _child(element, "FixedValue") if element is not None else None
    return int(fixed.text.strip()) if fixed is not None and fixed.text else None


def _size_bits(spec: dict) -> int:
    """Encoded size of a TM encoding spec (ServerMdb.tm_types)."""
    if spec["kind"] == "aggregate":
        return sum(_size_bits(member) for _, member in spec["members"])
    if spec["kind"] == "array":
        return spec["length"] * _size_bits(spec["element"])
    return spec["size_bits"]


def _byte_order(encoding) -> str:
    return "little" if encoding.attrib.get("byteOrder") == "leastSignificantByteFirst" else "big"


def _resolve_ref(ref: str, path: str, type_table: dict) -> str | None:
    """Qualified name of an XTCE type reference made from space system `path`.

    Absolute ("/Rover/x") and relative ("../x", "sub/x") references resolve directly; a bare name is looked up
    in `path`, then in each parent space system (as Yamcs does).
    """
    if ref.startswith("/"):
        candidates = [posixpath.normpath(ref)]
    elif "/" in ref:
        candidates = [posixpath.normpath(f"{path}/{ref}")]
    else:
        parts = path.strip("/").split("/")
        candidates = ["/" + "/".join(parts[:i] + [ref]) for i in range(len(parts), 0, -1)]
    return next((name for name in candidates if name in type_table), None)
