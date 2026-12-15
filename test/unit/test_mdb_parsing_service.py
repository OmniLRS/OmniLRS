"""Unit tests for the XTCE parsing of the Yamcs server MDB in src/tmtc/mdb_parsing_service.py (no Isaac Sim required).

python -m pytest -v test/unit/test_mdb_parsing_service.py
"""

import struct

import pytest

from src.tmtc.mdb_parsing_service import MdbParsingService, ServerMdb

# Layout of a space system as Yamcs (5.13) exports it with exportXTCE: default namespace, wire sizes only in the
# data encodings, upper-case hex, nested space systems, and an argument type defined in a parent space system.
ROVER_XTCE = """<?xml version="1.0" encoding="UTF-8"?>
<SpaceSystem xmlns="http://www.omg.org/spec/XTCE/20180204" name="Rover">
  <TelemetryMetaData>
    <ParameterTypeSet>
      <IntegerParameterType sizeInBits="8" signed="false" name="battery_charge"/>
    </ParameterTypeSet>
    <ParameterSet>
      <Parameter parameterTypeRef="battery_charge" name="battery_charge"/>
    </ParameterSet>
  </TelemetryMetaData>
  <CommandMetaData>
    <ArgumentTypeSet>
      <EnumeratedArgumentType name="camera_name">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="8"/>
        <EnumerationList>
          <Enumeration label="NavCam_left" value="0"/>
          <Enumeration label="NavCam_right" value="1"/>
        </EnumerationList>
      </EnumeratedArgumentType>
    </ArgumentTypeSet>
  </CommandMetaData>
  <SpaceSystem name="camera">
    <CommandMetaData>
      <ArgumentTypeSet>
        <IntegerArgumentType sizeInBits="32" signed="false" name="bitrate">
          <IntegerDataEncoding encoding="unsigned" sizeInBits="32"/>
        </IntegerArgumentType>
        <IntegerArgumentType signed="true" name="crf">
          <IntegerDataEncoding encoding="twosComplement" sizeInBits="8"/>
        </IntegerArgumentType>
        <FloatArgumentType sizeInBits="32" name="window">
          <FloatDataEncoding encoding="IEEE754_1985" sizeInBits="32"/>
        </FloatArgumentType>
        <StringArgumentType name="path">
          <StringDataEncoding encoding="US-ASCII">
            <Variable maxSizeInBits="8388608">
              <DynamicValue><ParameterInstanceRef parameterRef="_yamcs_ignore"/></DynamicValue>
              <TerminationChar>00</TerminationChar>
            </Variable>
          </StringDataEncoding>
        </StringArgumentType>
        <BooleanArgumentType name="flag">
          <IntegerDataEncoding sizeInBits="8"/>
        </BooleanArgumentType>
      </ArgumentTypeSet>
      <MetaCommandSet>
        <MetaCommand name="set_camera_streaming_params">
          <ArgumentList>
            <Argument argumentTypeRef="camera_name" name="camera_name"/>
            <Argument argumentTypeRef="bitrate" name="bitrate"/>
            <Argument argumentTypeRef="crf" name="crf"/>
            <Argument argumentTypeRef="window" name="window"/>
            <Argument argumentTypeRef="path" name="path"/>
            <Argument argumentTypeRef="flag" name="flag"/>
          </ArgumentList>
          <CommandContainer name="set_camera_streaming_params">
            <EntryList>
              <FixedValueEntry name="command_name" binaryValue="7365745F706172616D73" sizeInBits="80"/>
              <ArgumentRefEntry argumentRef="camera_name"/>
            </EntryList>
          </CommandContainer>
        </MetaCommand>
        <MetaCommand name="camera_capture_high">
          <ArgumentList>
            <Argument argumentTypeRef="/Rover/camera_name" name="camera_name"/>
          </ArgumentList>
          <CommandContainer name="camera_capture_high">
            <EntryList>
              <FixedValueEntry name="command_name" binaryValue="63617074757265" sizeInBits="56"/>
            </EntryList>
          </CommandContainer>
        </MetaCommand>
        <MetaCommand name="abstract_base" abstract="true"/>
      </MetaCommandSet>
    </CommandMetaData>
    <SpaceSystem name="NavCam_left">
      <SpaceSystem name="streaming">
        <TelemetryMetaData>
          <ParameterSet>
            <Parameter parameterTypeRef="/Rover/battery_charge" name="number"/>
            <Parameter parameterTypeRef="/Rover/battery_charge" name="state"/>
          </ParameterSet>
        </TelemetryMetaData>
      </SpaceSystem>
    </SpaceSystem>
  </SpaceSystem>
</SpaceSystem>
"""

LANDER_XTCE = """<SpaceSystem xmlns="http://www.omg.org/spec/XTCE/20180204" name="Lander">
  <CommandMetaData>
    <MetaCommandSet>
      <MetaCommand name="lander_camera_capture">
        <CommandContainer name="lander_camera_capture">
          <EntryList><FixedValueEntry binaryValue="6C616E646572" sizeInBits="48"/></EntryList>
        </CommandContainer>
      </MetaCommand>
    </MetaCommandSet>
  </CommandMetaData>
</SpaceSystem>
"""


@pytest.fixture
def rover():
    return MdbParsingService.parse_xtce(ROVER_XTCE, "/Rover")


def test_space_systems_and_parameters(rover):
    assert rover.space_systems == {
        "/Rover",
        "/Rover/camera",
        "/Rover/camera/NavCam_left",
        "/Rover/camera/NavCam_left/streaming",
    }
    assert rover.parameters == {
        "/Rover/battery_charge",
        "/Rover/camera/NavCam_left/streaming/number",
        "/Rover/camera/NavCam_left/streaming/state",
    }


def test_commands_and_argument_specs(rover):
    assert set(rover.commands) == {
        "/Rover/camera/set_camera_streaming_params",
        "/Rover/camera/camera_capture_high",
        "/Rover/camera/abstract_base",
    }
    args = {arg["name"]: arg for arg in rover.commands["/Rover/camera/set_camera_streaming_params"]["args"]}
    assert list(args) == ["camera_name", "bitrate", "crf", "window", "path", "flag"]
    # Unqualified reference resolved in the parent space system
    assert args["camera_name"]["type"] == "/Rover/camera_name"
    assert args["camera_name"]["spec"]["mapping"] == {0: "NavCam_left", 1: "NavCam_right"}
    assert args["bitrate"]["spec"] == {"kind": "int", "size_bits": 32, "byte_order": "big", "signed": False}
    assert args["crf"]["spec"] == {"kind": "int", "size_bits": 8, "byte_order": "big", "signed": True}
    assert args["window"]["spec"] == {"kind": "float", "size_bits": 32, "byte_order": "big"}
    assert args["path"]["spec"] == {"kind": "string", "termination_char": 0}
    assert args["flag"]["spec"]["kind"] == "bool"
    capture_args = rover.commands["/Rover/camera/camera_capture_high"]["args"]
    assert capture_args[0]["type"] == "/Rover/camera_name"


def test_registry_holds_commands_with_a_wire_name(rover):
    assert set(rover.registry) == {b"set_params", b"capture"}
    assert rover.registry[b"capture"]["full_name"] == "/Rover/camera/camera_capture_high"
    assert rover.registry[b"capture"]["root_system"] == "Rover"


def test_decode_tc_payload(rover):
    payload = (
        b"set_params"
        + bytes([1])
        + (150_000).to_bytes(4, "big")
        + (-1).to_bytes(1, "big", signed=True)
        + struct.pack(">f", 2.5)
        + b"cfg.yaml\x00"
        + bytes([1])
    )
    decoded = MdbParsingService.decode_tc_payload(payload, rover.registry)
    assert decoded["full_name"] == "/Rover/camera/set_camera_streaming_params"
    assert decoded["arguments"] == {
        "camera_name": "NavCam_right",
        "bitrate": 150_000,
        "crf": -1,
        "window": 2.5,
        "path": "cfg.yaml",
        "flag": True,
    }
    assert MdbParsingService.decode_tc_payload(b"unknown", rover.registry) is None


def test_parse_nested_space_system_uses_its_qualified_name():
    # Exporting /Rover/camera: the root element only carries its own name; types may be referenced relatively.
    xml = """<SpaceSystem xmlns="http://www.omg.org/spec/XTCE/20180204" name="camera">
      <CommandMetaData>
        <MetaCommandSet>
          <MetaCommand name="camera_capture_depth">
            <ArgumentList><Argument argumentTypeRef="types/camera_name" name="camera_name"/></ArgumentList>
          </MetaCommand>
        </MetaCommandSet>
      </CommandMetaData>
      <SpaceSystem name="types">
        <CommandMetaData>
          <ArgumentTypeSet>
            <EnumeratedArgumentType name="camera_name">
              <IntegerDataEncoding sizeInBits="8"/>
              <EnumerationList><Enumeration label="cam_depth" value="0"/></EnumerationList>
            </EnumeratedArgumentType>
          </ArgumentTypeSet>
        </CommandMetaData>
      </SpaceSystem>
    </SpaceSystem>"""
    mdb = MdbParsingService.parse_xtce(xml, "/Rover/camera")
    assert mdb.space_systems == {"/Rover/camera", "/Rover/camera/types"}
    arg = mdb.commands["/Rover/camera/camera_capture_depth"]["args"][0]
    assert arg["type"] == "/Rover/camera/types/camera_name"
    assert arg["spec"]["mapping"] == {0: "cam_depth"}
    assert mdb.registry == {}  # no FixedValueEntry: not decodable from UDP


def test_unknown_argument_type_is_an_error():
    xml = ROVER_XTCE.replace('argumentTypeRef="bitrate"', 'argumentTypeRef="no_such_type"')
    with pytest.raises(ValueError, match="no_such_type"):
        MdbParsingService.parse_xtce(xml, "/Rover")


class FakeMdbClient:
    def __init__(self, exports):
        self.exports = exports

    def export_space_system(self, name):
        return self.exports[name]


def test_load_from_server_merges_space_systems():
    client = FakeMdbClient({"/Rover": ROVER_XTCE, "/Lander": LANDER_XTCE})
    mdb = MdbParsingService.load_from_server(client, ["/Rover", "/Lander"])
    assert {"/Rover", "/Lander"} <= mdb.space_systems
    assert "/Lander/lander_camera_capture" in mdb.commands
    assert set(mdb.registry) == {b"set_params", b"capture", b"lander"}


def test_load_from_server_rejects_ambiguous_wire_names():
    lander = LANDER_XTCE.replace("6C616E646572", "63617074757265")  # same wire name as /Rover camera_capture_high
    with pytest.raises(ValueError, match="Ambiguous command wire name"):
        MdbParsingService.load_from_server(
            FakeMdbClient({"/Rover": ROVER_XTCE, "/Lander": lander}), ["/Rover", "/Lander"]
        )


def test_merge_keeps_one_command_exported_twice():
    mdb = ServerMdb()
    mdb.merge(MdbParsingService.parse_xtce(ROVER_XTCE, "/Rover"))
    mdb.merge(MdbParsingService.parse_xtce(ROVER_XTCE, "/Rover"))
    assert len(mdb.registry) == 2


# TM packets as Yamcs (5.14) exports them: the CCSDS header containers of yamcs.pymdb.ccsds.add_ccsds_header and the
# generation time (no abstract flag, no rate), packets restricted on the apid member, a parameter of a child space
# system referenced by a relative path, aggregate and array types with per-member types, and parameters without a
# data encoding (derived, string).
TM_XTCE = """<?xml version="1.0" encoding="UTF-8"?>
<SpaceSystem xmlns="http://www.omg.org/spec/XTCE/20180204" name="Rover">
  <TelemetryMetaData>
    <ParameterTypeSet>
      <IntegerParameterType signed="false" name="ccsds_packet_id__version">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="3"/>
      </IntegerParameterType>
      <EnumeratedParameterType name="ccsds_packet_id__type">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="1"/>
        <EnumerationList><Enumeration label="TM" value="0"/><Enumeration label="TC" value="1"/></EnumerationList>
      </EnumeratedParameterType>
      <BooleanParameterType oneStringValue="Present" zeroStringValue="Not Present" name="ccsds_packet_id__secondary_header">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="1"/>
      </BooleanParameterType>
      <IntegerParameterType signed="false" name="ccsds_packet_id__apid">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="11"/>
      </IntegerParameterType>
      <AggregateParameterType name="ccsds_packet_id">
        <MemberList>
          <Member name="version" typeRef="ccsds_packet_id__version"/>
          <Member name="type" typeRef="ccsds_packet_id__type"/>
          <Member name="secondary_header" typeRef="ccsds_packet_id__secondary_header"/>
          <Member name="apid" typeRef="ccsds_packet_id__apid"/>
        </MemberList>
      </AggregateParameterType>
      <IntegerParameterType signed="false" name="uint16">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="16"/>
      </IntegerParameterType>
      <IntegerParameterType signed="false" name="uint32">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="32"/>
      </IntegerParameterType>
      <EnumeratedParameterType name="obc_state">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="8"/>
        <EnumerationList><Enumeration label="OFF" value="0"/><Enumeration label="IDLE" value="2"/></EnumerationList>
      </EnumeratedParameterType>
      <IntegerParameterType name="radio_rssi">
        <IntegerDataEncoding encoding="twosComplement" sizeInBits="32"/>
      </IntegerParameterType>
      <FloatParameterType sizeInBits="32" name="imu__roll">
        <FloatDataEncoding encoding="IEEE754_1985" sizeInBits="32"/>
      </FloatParameterType>
      <FloatParameterType sizeInBits="32" name="imu__yaw">
        <FloatDataEncoding encoding="IEEE754_1985" sizeInBits="32"/>
      </FloatParameterType>
      <AggregateParameterType name="imu">
        <MemberList><Member name="roll" typeRef="imu__roll"/><Member name="yaw" typeRef="imu__yaw"/></MemberList>
      </AggregateParameterType>
      <IntegerParameterType sizeInBits="16" signed="false" name="encoder__el">
        <IntegerDataEncoding encoding="unsigned" sizeInBits="16"/>
      </IntegerParameterType>
      <ArrayParameterType arrayTypeRef="encoder__el" name="encoder">
        <DimensionList>
          <Dimension>
            <StartingIndex><FixedValue>0</FixedValue></StartingIndex>
            <EndingIndex><FixedValue>5</FixedValue></EndingIndex>
          </Dimension>
        </DimensionList>
      </ArrayParameterType>
      <FloatParameterType sizeInBits="32" name="imu_deg__roll"/>
      <FloatParameterType sizeInBits="32" name="imu_deg__yaw"/>
      <AggregateParameterType name="imu_deg">
        <MemberList><Member name="roll" typeRef="imu_deg__roll"/><Member name="yaw" typeRef="imu_deg__yaw"/></MemberList>
      </AggregateParameterType>
    </ParameterTypeSet>
    <ParameterSet>
      <Parameter parameterTypeRef="ccsds_packet_id" name="ccsds_packet_id"/>
      <Parameter parameterTypeRef="uint16" name="ccsds_packet_sequence"/>
      <Parameter parameterTypeRef="uint16" name="ccsds_packet_length"/>
      <Parameter parameterTypeRef="uint32" name="ccsds_time_seconds"/>
      <Parameter parameterTypeRef="uint16" name="ccsds_time_subseconds"/>
      <Parameter parameterTypeRef="obc_state" name="obc_state"/>
      <Parameter parameterTypeRef="radio_rssi" name="radio_rssi"/>
      <Parameter parameterTypeRef="imu" name="imu"/>
      <Parameter parameterTypeRef="encoder" name="encoder"/>
      <Parameter parameterTypeRef="imu_deg" name="imu_deg"/>
    </ParameterSet>
    <ContainerSet>
      <SequenceContainer name="ccsds_space_packet">
        <EntryList>
          <ParameterRefEntry parameterRef="ccsds_packet_id"/>
          <ParameterRefEntry parameterRef="ccsds_packet_sequence"/>
          <ParameterRefEntry parameterRef="ccsds_packet_length"/>
        </EntryList>
      </SequenceContainer>
      <SequenceContainer name="tm_hk">
        <EntryList>
          <ParameterRefEntry parameterRef="obc_state"/>
          <ParameterRefEntry parameterRef="radio_rssi"/>
          <ParameterRefEntry parameterRef="imu"/>
          <ParameterRefEntry parameterRef="encoder"/>
        </EntryList>
        <BaseContainer containerRef="tm_packet">
          <RestrictionCriteria>
            <BooleanExpression>
              <Condition>
                <ParameterInstanceRef parameterRef="ccsds_packet_id.apid"/>
                <ComparisonOperator>==</ComparisonOperator>
                <Value>100</Value>
              </Condition>
            </BooleanExpression>
          </RestrictionCriteria>
        </BaseContainer>
      </SequenceContainer>
      <SequenceContainer name="tm_packet">
        <EntryList>
          <ParameterRefEntry parameterRef="ccsds_time_seconds"/>
          <ParameterRefEntry parameterRef="ccsds_time_subseconds"/>
        </EntryList>
        <BaseContainer containerRef="ccsds_space_packet"/>
      </SequenceContainer>
      <SequenceContainer name="tm_streaming_NavCam_left">
        <EntryList>
          <ParameterRefEntry parameterRef="camera/NavCam_left/streaming/state"/>
        </EntryList>
        <BaseContainer containerRef="tm_packet">
          <RestrictionCriteria>
            <BooleanExpression>
              <Condition>
                <ParameterInstanceRef parameterRef="ccsds_packet_id.apid"/>
                <ComparisonOperator>==</ComparisonOperator>
                <Value>110</Value>
              </Condition>
            </BooleanExpression>
          </RestrictionCriteria>
        </BaseContainer>
      </SequenceContainer>
    </ContainerSet>
  </TelemetryMetaData>
  <SpaceSystem name="camera">
    <SpaceSystem name="NavCam_left">
      <SpaceSystem name="streaming">
        <TelemetryMetaData>
          <ParameterTypeSet>
            <EnumeratedParameterType name="state">
              <IntegerDataEncoding encoding="unsigned" sizeInBits="8"/>
              <EnumerationList><Enumeration label="OFF" value="0"/><Enumeration label="ON" value="1"/></EnumerationList>
            </EnumeratedParameterType>
            <StringParameterType name="url_full"/>
          </ParameterTypeSet>
          <ParameterSet>
            <Parameter parameterTypeRef="state" name="state"/>
            <Parameter parameterTypeRef="url_full" name="url_full"/>
          </ParameterSet>
        </TelemetryMetaData>
      </SpaceSystem>
    </SpaceSystem>
  </SpaceSystem>
<SpaceSystem name="datalink">
    <TelemetryMetaData>
      <ContainerSet>
        <SequenceContainer name="cfdp">
          <EntryList/>
          <BaseContainer containerRef="../tm_packet">
            <RestrictionCriteria>
              <BooleanExpression>
                <Condition>
                  <ParameterInstanceRef parameterRef="../ccsds_packet_id.apid"/>
                  <ComparisonOperator>==</ComparisonOperator>
                  <Value>130</Value>
                </Condition>
              </BooleanExpression>
            </RestrictionCriteria>
          </BaseContainer>
        </SequenceContainer>
      </ContainerSet>
    </TelemetryMetaData>
    <SpaceSystem name="imagery">
      <TelemetryMetaData>
        <ContainerSet>
          <SequenceContainer name="images_NavCam_left_streaming">
            <EntryList/>
            <BaseContainer containerRef="/Rover/tm_packet">
              <RestrictionCriteria>
              <BooleanExpression>
                <Condition>
                  <ParameterInstanceRef parameterRef="/Rover/ccsds_packet_id.apid"/>
                  <ComparisonOperator>==</ComparisonOperator>
                  <Value>120</Value>
                </Condition>
              </BooleanExpression>
            </RestrictionCriteria>
            </BaseContainer>
          </SequenceContainer>
          <SequenceContainer name="images_monitoring">
            <EntryList/>
            <BaseContainer containerRef="../../tm_packet">
              <RestrictionCriteria>
              <BooleanExpression>
                <Condition>
                  <ParameterInstanceRef parameterRef="../../ccsds_packet_id.apid"/>
                  <ComparisonOperator>==</ComparisonOperator>
                  <Value>122</Value>
                </Condition>
              </BooleanExpression>
            </RestrictionCriteria>
            </BaseContainer>
          </SequenceContainer>
        </ContainerSet>
      </TelemetryMetaData>
    </SpaceSystem>
  </SpaceSystem>
</SpaceSystem>
"""


@pytest.fixture
def tm_rover():
    return MdbParsingService.parse_xtce(TM_XTCE, "/Rover")


def test_tm_packets_are_the_containers_restricted_to_an_apid(tm_rover):
    assert tm_rover.tm_packets == {
        "/Rover/tm_hk": {
            "name": "tm_hk",
            "apid": 100,
            "header_bits": 96,  # CCSDS primary header (16 + 16 + 16) and generation time (32 + 16)
            "entries": ["/Rover/obc_state", "/Rover/radio_rssi", "/Rover/imu", "/Rover/encoder"],
        },
        "/Rover/tm_streaming_NavCam_left": {
            "name": "tm_streaming_NavCam_left",
            "apid": 110,
            "header_bits": 96,
            "entries": ["/Rover/camera/NavCam_left/streaming/state"],
        },
    }


def test_datalink_containers_give_the_imagery_and_cfdp_apids(tm_rover):
    # not TM packets: OmniLRS sends no packet of their own and checks no parameter of theirs
    assert tm_rover.imagery_apids == {"images_NavCam_left_streaming": 120, "images_monitoring": 122}
    assert tm_rover.cfdp_apid == 130
    assert tm_rover.apids() == {
        100: "/Rover/tm_hk",
        110: "/Rover/tm_streaming_NavCam_left",
        120: "image stream images_NavCam_left_streaming",
        122: "image stream images_monitoring",
        130: "CFDP",
    }


def test_datalink_apid_used_by_a_tm_packet_is_an_error():
    xtce = TM_XTCE.replace("<Value>122</Value>", "<Value>100</Value>")
    with pytest.raises(ValueError, match="same APID 100"):
        MdbParsingService.parse_xtce(xtce, "/Rover")


def test_merge_rejects_an_image_stream_on_the_apid_of_a_tm_packet(tm_rover):
    with pytest.raises(ValueError, match="same APID 110"):
        tm_rover.merge(ServerMdb(imagery_apids={"images_other": 110}))
    assert "images_other" not in tm_rover.imagery_apids  # nothing merged


def test_merge_rejects_two_cfdp_apids(tm_rover):
    with pytest.raises(ValueError, match="Two CFDP APIDs"):
        tm_rover.merge(ServerMdb(cfdp_apid=131))


def test_tm_types_of_scalar_aggregate_and_array_parameters(tm_rover):
    float32 = {"kind": "float", "size_bits": 32, "byte_order": "big"}
    assert tm_rover.tm_types["/Rover/obc_state"] == {
        "kind": "enum",
        "size_bits": 8,
        "byte_order": "big",
        "mapping": {0: "OFF", 2: "IDLE"},
    }
    assert tm_rover.tm_types["/Rover/radio_rssi"] == {"kind": "int", "size_bits": 32, "byte_order": "big", "signed": True}
    assert tm_rover.tm_types["/Rover/imu"] == {"kind": "aggregate", "members": [("roll", float32), ("yaw", float32)]}
    assert tm_rover.tm_types["/Rover/encoder"] == {
        "kind": "array",
        "element": {"kind": "int", "size_bits": 16, "byte_order": "big", "signed": False},
        "length": 6,
    }
    assert tm_rover.tm_types["/Rover/camera/NavCam_left/streaming/state"]["mapping"] == {0: "OFF", 1: "ON"}


def test_parameters_without_an_encoding_have_no_tm_type(tm_rover):
    assert "/Rover/imu_deg" in tm_rover.parameters  # derived: members without a data encoding
    assert "/Rover/imu_deg" not in tm_rover.tm_types
    assert "/Rover/camera/NavCam_left/streaming/url_full" not in tm_rover.tm_types  # string


def test_merge_rejects_two_tm_packets_with_the_same_apid(tm_rover):
    other = ServerMdb(tm_packets={"/Lander/tm_x": {"name": "tm_x", "apid": 100, "header_bits": 96, "entries": []}})
    with pytest.raises(ValueError, match="same APID 100"):
        tm_rover.merge(other)


def test_tm_container_with_an_unknown_parameter_is_an_error():
    xtce = TM_XTCE.replace('parameterRef="radio_rssi"', 'parameterRef="no_such_parameter"')
    with pytest.raises(ValueError, match="unknown parameter 'no_such_parameter'"):
        MdbParsingService.parse_xtce(xtce, "/Rover")
