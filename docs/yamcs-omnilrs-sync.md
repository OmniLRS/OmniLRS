# Yamcs ↔ OmniLRS sync

The Yamcs server MDB is the single source of truth for telemetry and commands (TM/TC) and for every APID. OmniLRS defines the robot, including its cameras. The Pragyaan ground segment (yamcs-mission-control-pragyaan) defines its side on its own, in `mdb/mission.yaml`: cameras, image buckets, APIDs, TM rate and image URLs, with nothing read from OmniLRS. The Husky ground segment still generates its MDB from the OmniLRS robot definition, using the naming module that lives in OmniLRS. Either way, at startup OmniLRS fetches the MDB from the server, checks itself against it, then continues, so a mismatch between the two sides stops OmniLRS with a list of what is missing.

## 1. Preparation (before launch)

### OmniLRS defines the robot

`cfg/robot/<robot>.yaml` lists each camera with `name`, `prim_path`, `type` and `resolutions`. `type` is a list of `rgba` and/or `depth`: `rgba` gives the camera streaming and on-command images, `depth` gives it depth images.

| Robot | rgba cameras | depth cameras |
|---|---|---|
| Pragyaan | NavCam_left, NavCam_right | cam_depth |
| Husky | cam_color, cam_left, cam_right | cam_left |

### The OmniLRS naming rule

The robot camera list itself is plain robot config, the same in every mode: `src/configurations/robot_camera_confs.py` (standard library only) parses and validates it into `RobotCameraConf(name, prim_path, type, resolutions)` objects when the robot config is loaded (`RobotParameters.camera`), and provides `cameras_of_type(cameras, type)`. Only Yamcs mode imports Yamcs code: `test/unit/test_import_layering.py` fails if the robot, the configurations, the environments or the ROS2/Zenoh/SDG modes import `src/tmtc` or `src/mission_specific/<robot>/tmtc`.

`src/tmtc/camera_naming.py` is a new module that uses only the Python standard library and imports nothing from OmniLRS (it works on the `RobotCameraConf` objects it is given):

```python
CAMERA_ROOT = "/Rover/camera"
KINDS_BY_TYPE = {"rgba": ("streaming", "oncommand"), "depth": ("depth",)}
IMAGE_META_FIELDS = ("number", "name", "url_storage", "url_full", "url_full_nginx")
CAMERA_COMMAND_TYPE = {"camera_capture_high": "rgba", "camera_streaming": "rgba",
                       "set_camera_streaming_params": "rgba", "camera_capture_depth": "depth"}
CAMERA_NAME_ARG = "camera_name"

def camera_kinds(camera) -> tuple[str, ...]
def camera_system(camera) -> str              # /Rover/camera/<camera>
def meta_path(camera, kind) -> str            # /Rover/camera/<camera>/<kind>
def streaming_param(camera, field) -> str     # /Rover/camera/<camera>/streaming/<field>
def bucket_name(camera, kind) -> str          # images_<camera>_<kind>
def camera_buckets(cameras) -> list[tuple]    # (camera, kind, bucket_name, meta_path) for every bucket
def image_buckets(cameras, yamcs_tmtc)        # (bucket_name, meta_path): cameras + controller yaml role/payload buckets
def cameras_for_command(cameras, command) -> list[str]
def check_kind_resolutions(cameras, kind_resolution)  # every camera has the resolution of each of its kinds
```

Camera telemetry is scoped by camera through nested space systems: one space system per camera, with one child per kind. Example for Pragyaan:

```
/Rover/camera
├── camera_capture_high, camera_streaming, …     commands (take a camera_name argument)
├── NavCam_left
│   ├── streaming     number, name, url_storage, url_full, url_full_nginx,
│   │                 state, bandwidth, packets_sent, packets_lost, decode_errors
│   └── oncommand     number, name, url_storage, url_full, url_full_nginx
├── NavCam_right
│   ├── streaming     (same as NavCam_left)
│   └── oncommand
└── cam_depth
    └── depth         number, name, url_storage, url_full, url_full_nginx
```

Yamcs bucket names can't contain `/`, so buckets stay flat. The camera name comes first so buckets group by camera when listed: `images_NavCam_left_streaming`, `images_NavCam_left_oncommand`, `images_cam_depth_depth`. Nothing ever parses a bucket name back into a camera and kind; `bucket_name()` is only ever called in the forward direction.

The streaming telemetry fields are what each robot's transmitter sends, so they are defined next to it, in `STREAMING_FIELDS` of `src/mission_specific/<robot>/tmtc/enums.py` (standard library only), and not keyed by robot name:

| `enums.py` | `STREAMING_FIELDS` |
|---|---|
| `mission_specific/husky/tmtc/` | `state` |
| `mission_specific/pragyaan/tmtc/` | `state`, `bandwidth`, `packets_sent`, `packets_lost`, `decode_errors` |

The controller passes them to the startup check (`YamcsTMTC.CAMERA_STREAMING_FIELDS`). The Husky generator loads the same `enums.py`, `robot_camera_confs.py` and `camera_naming.py` by file path; the Pragyaan ground segment lists its cameras and fields in `mdb/mission.yaml` and has its own copy of the rule in `mdb/mdb_utils.py`.

### The Yamcs side generates its MDB

**Pragyaan** (yamcs-mission-control-pragyaan): `mdb/mission.yaml` (data only; loaded and checked by `load_mission()` in `mdb/mdb_utils.py`, which also holds the naming rule) is the single definition of what this ground segment expects from the rover: the cameras (name and type, which gives their image kinds), the other image buckets (lander, monitoring, APXS), every APID (TM packets 100-105, streaming telemetry 110-111, image streams 120-122 with the monitoring camera as a stream, CFDP 130, checked to be distinct), the expected TM rate and the image URL bases. `generate_mdb_rover.py` builds the MDB, the image buckets of `etc/yamcs.yaml`, and the image services and the `cfdp-out` APID of `etc/yamcs.workshop.yaml` from it. The image stream and CFDP APIDs are also in the MDB, as containers under `/Rover/datalink` that carry only the APID condition. A camera or bucket change is made on both sides: `mdb/mission.yaml`, and the robot and controller yaml here.

**Husky** (yamcs-mission-control-husky), in `generate_mdb_rover.py`:

- It reads `$OMNILRS_ROOT/cfg/robot/<robot>.yaml`, `cfg/controller/<controller>.yaml` and the streaming telemetry fields of `src/mission_specific/<robot>/tmtc/enums.py` directly. There's no copy of them in the Yamcs repo. Which files is set by `ROBOT` and `CONTROLLER` in the Yamcs repo's `mdb/_omnilrs.py` (`--robot` / `--controller` to read others); the robot name itself is only in the robot yaml.
- It loads `robot_camera_confs.py` (to parse the cameras) and `camera_naming.py` by file path from `$OMNILRS_ROOT`.
- It creates one space system per camera (`camera_system`) with a child per kind (`meta_path`) holding the image metadata, plus the streaming telemetry in the `streaming` child of each rgba camera.
- For each camera command, the allowed `camera_name` values are only the cameras whose type matches that command.
- It writes the image buckets (`camera_naming.image_buckets`) into `etc/yamcs.yaml`: filesystem buckets (one directory of PNG files each) with limits sized to keep every image of a mission (100 GiB and 1,000,000 objects per bucket; Yamcs' default, also for buckets created through the API, is 100 MB and 1000 objects). The rest of `yamcs.yaml` is kept as is (round-trip yaml).
- It writes only to its own repo. There is no deploy into OmniLRS and no controller-yaml patching.

Yamcs loads the MDB when an instance starts, so Yamcs has to be restarted after regenerating.

## 2. Startup sequence in OmniLRS

1. **Wait for Yamcs** (`Yamcs_SimulationManager._wait_for_yamcs`). Wait until the server answers **and** the instance state is `RUNNING`, so the MDB is loaded.
2. **Fetch the MDB** (`MdbParsingService.load_from_server` in `src/tmtc/mdb_parsing_service.py`). Call `export_space_system(s)` for each entry in `mdb_space_systems` and parse the XTCE the server returns into a `ServerMdb`:
   - `registry`: the command decoding table used by `CommandsHandler` (wire name → command),
   - `parameters` and `space_systems`: every qualified parameter and space system name,
   - `commands`: each command's arguments, including the allowed values (enum labels) of `camera_name`,
   - `tm_packets` and `tm_types`: the TM packet containers (APID, parameters in order) and the data encoding of every parameter that has one ([TM over CCSDS packets](#tm-over-ccsds-packets)),
   - `imagery_apids` and `cfdp_apid`: the APIDs of the image streams and of the CFDP packets, from the containers under `/Rover/datalink` (not TM packets). `ServerMdb.apids()` rejects two packets with the same APID.
3. **Compute what's expected** from the robot yaml (`Robot.cameras`, parsed with the robot config by `robot_camera_confs.parse_cameras`), the controller yaml, `camera_naming` and the controller's `command_handlers()`.
Steps 4–6 run in order in `YamcsTMTC.start()`, which the simulation manager calls once the controller is built:

4. **Check ([§3](#3-how-camera-telemetry-and-buckets-get-checked)), then report** (`check_yamcs_server()`), against the MDB and the server's storage buckets, before any command is registered or any telemetry or image is sent. Print one summary of everything found. Stop if anything is missing; only warn about extras.
5. **Prepare the buckets** (`ImagesHandler.prepare_buckets()`): images are named `<bucket>_<number>.png`. With `images.clear_buckets_on_startup: true` (the default when the key is left out), delete the objects of every bucket OmniLRS uses; numbering restarts at 0000. With `false`, keep them and continue each bucket's numbering after its highest `<bucket>_<number>.png`. OmniLRS never creates or deletes buckets, and never deletes images otherwise.
6. **Continue as today:** register command handlers (`setup_command_callbacks`), set up the TM transport (`_setup_tm_transport`: build the packetizer from the MDB packets and open the UDP socket), send the "no data" placeholder images and start the telemetry intervals (`start_transmitting_TM`).

### TM over CCSDS packets

The TM collector values reach Yamcs as CCSDS Space Packets over UDP (sent to `tm_send_address:tm_send_port` of `cfg/mode/Yamcs.yaml`, the Yamcs link `udp-in`). The packet layout is defined once, in the Yamcs MDB generator (yamcs-mission-control-pragyaan, `mdb/generate_mdb_rover.py`, "TM data link"; header layout and APIDs in its README), and read from the server MDB at startup:

- `MdbParsingService` turns every container restricted to an APID (`ccsds_packet_id.apid == N`) into a TM packet: its parameters in order, and the size of the header given by its base containers (CCSDS primary header + 6-byte generation time).
- `src/tmtc/ccsds_tm_encoder.py` (standard library only): `CcsdsTmPacketizer` builds the packets from the parameters' data encodings, with a sequence count per APID. Enumerations take their label (e.g. the `PowerState` StrEnum) or their raw value. `CcsdsTmTransmitter` sends every packet every `tm_transmission` seconds of simulation time (like the other intervals) once all of its parameters have a value, whether or not they changed, so that the ground can tell steady values from a broken link (a packet that stops arriving means a problem, not unchanged data). A packet that is not sent because a value is missing or does not fit its encoding is reported once. The generation time is the wall clock (UTC).
- The startup check also requires every TM parameter OmniLRS collects to be in a TM packet with an encoding, and every parameter of a TM packet to be collected (otherwise that packet would never be sent).

Image metadata (`number`, `name`, `url_*`) is still set over the HTTP API (`ImagesHandler`) together with the image upload, so it stays a local parameter.

The TM collector values are not sent over the HTTP API: a rover MDB generated with `--tm-local` (local parameters, no packets) fails the startup check. Only the Husky TM still is (`HuskyTransmitter`, which does not use the TM collector yet).

### Streaming images over their own CCSDS link

`ImagesHandler._save` hands the PNG of every streaming bucket (the streaming bucket of each rgba camera, the frame after `CameraCompressionModel`, with its simulated loss, and the controller yaml `images.buckets` marked `streaming: true`: the monitoring camera, sent every `intervals.robot_stats`) to `StreamingImageryTransmitter` (`src/tmtc/streaming_imagery_transmitter.py`, set up by `YamcsTMTC._setup_streaming_imagery`). It cuts the PNG into CCSDS packets (segmentation sequence flags, then image number, fragment index and fragment count) of at most `imagery_max_payload_size` bytes and sends them, paced at `imagery_bitrate` by a background thread, to `imagery_send_address:imagery_send_port` of `cfg/mode/Yamcs.yaml`: the Yamcs `imagery-in` link, separate from the TM link. One APID per image stream, read from the server MDB (`ServerMdb.imagery_apids`, container `/Rover/datalink/imagery/<bucket>`); `camera_naming.streaming_buckets` only says which buckets OmniLRS streams. On the Yamcs side, `StreamingImageryService` (Java) reassembles the images into the stream's bucket under the same name and sets the same metadata parameters as an HTTP upload, so the dashboards are unchanged. An image with a lost fragment is dropped there and reported as an event.

### Other images over CFDP

Every other image (on-command, depth, lander, payload) is a file sent with CFDP (CCSDS File Delivery Protocol, CCSDS 727.0-B), class 2: `ImagesHandler._save` hands its PNG to `CfdpFileTransmitter` (`src/tmtc/cfdp_file_transmitter.py`, set up by `YamcsTMTC._setup_file_transfer`), a cfdp-py source entity that sends one transaction per image, from a background thread paced at `cfdp_bitrate`. The destination file name is `<bucket>:<bucket>_<number:04d>.png`. Yamcs acknowledges the EOF, requests lost file data with NAKs and ends the transaction with a Finished PDU; a transaction that fails (no answer, cancelled) is logged. The PDUs travel in CCSDS Space Packets on the CFDP APID of the server MDB (`ServerMdb.cfdp_apid`, container `/Rover/datalink/cfdp`; 130): TM packets with the 12-byte TM header to `cfdp_send_address:cfdp_send_port` (the Yamcs `cfdp-in` link), and TC packets back from the Yamcs `cfdp-out` link on `cfdp_receive_address:cfdp_receive_port`. The CFDP entity IDs (`cfdp_local_entity_id`, `cfdp_remote_entity_id`) must match the CfdpService of the Yamcs `etc/yamcs.workshop.yaml`. The transaction sequence numbers start from the clock at every start, because Yamcs ignores a transaction it has already completed.

On the Yamcs side, the `CfdpService` stores the file in the bucket named before the `:` (`allowRemoteProvidedBucket`), and `CfdpImageryService` (Java) sets the metadata parameters of that bucket when the transfer completes. With the streaming images, no image goes through the Yamcs HTTP API any more: OmniLRS uses it only to fetch the MDB, for the startup check and to clear the buckets at startup.

## 3. How camera telemetry and buckets get checked

OmniLRS builds an expected set and compares it with the MDB and the storage buckets of the server. Example for Pragyaan:

| Expected item | Source | Checked against | If missing / extra |
|---|---|---|---|
| `/Rover/camera/cam_depth/depth/{number,name,url_*}` | cam_depth type `depth` | MDB parameters | fail / – |
| `/Rover/camera/NavCam_{left,right}/{streaming,oncommand}/{number,name,url_*}` | NavCams type `rgba` | MDB parameters | fail / – |
| `/Rover/camera/NavCam_{left,right}/streaming/{state,bandwidth,…}` | rgba cams × Pragyaan field list | MDB parameters | fail / – |
| Camera space systems under `/Rover/camera/` for cameras not in the robot yaml, or kinds a camera's `type` doesn't produce | not produced by the robot yaml | MDB space systems | – / warn ("server generated from a different robot config?") |
| `camera_capture_depth.camera_name` ∈ {cam_depth} | depth cameras | command argument values | fail if a camera is missing / warn if extra |
| `camera_capture_high`, `camera_streaming`, `set_camera_streaming_params` ∈ {NavCam_left, NavCam_right} | rgba cameras | command argument values | fail / warn |
| Every `parameters:` and `commands:` path in the controller yaml | hand-written | MDB | fail / – |
| Argument names each handler expects (`action`, `camera_name`, `bitrate`, …) | the controller's `command_handlers()` (sim startup only) | command arguments (and `commands:` keys) | fail / – |
| `images.buckets.*.path`, `payload.apxs.bucket.path` (+ their `number`, `name`, `url_*`) | hand-written | MDB space systems and parameters | fail / – |
| Every image bucket (`camera_naming.image_buckets`: camera buckets, `images.buckets.*.name`, `payload.apxs.bucket.name`) | robot yaml + controller yaml | storage buckets | fail / – |
| Other `images_*` buckets on the server (e.g. a renamed camera, or a kind its type no longer produces) | not used by this config | storage buckets | – / warn (kept, never deleted) |
| APID of every image stream OmniLRS sends (`camera_naming.streaming_buckets`), and the CFDP APID | robot yaml + controller yaml `streaming: true` | `/Rover/datalink` containers | fail / warn for a stream OmniLRS does not send |

The checker (`src/tmtc/yamcs_contract.py`) uses only the standard library, the parsed MDB and the server's bucket names, so it has no Isaac Sim imports. Each controller's `command_handlers()` (commands-yaml key → handler and its argument names) is the single place for command handlers: `YamcsTMTC.setup_command_callbacks` registers them, and `check_yamcs_server()` verifies their commands and arguments. The standalone `scripts/check_yamcs_contract.py` cannot import the controllers (they need Isaac Sim), so it checks everything except the handler argument names.

## 4. Running

- `ImagesHandler.save_camera_image(image, camera, kind)`, or `save_image(image, role)` for lander, monitoring and APXS (the payload handler registers its bucket as role `apxs` with `add_bucket(role, bucket_conf)`):
  - encodes the PNG in memory and sends it to `bucket_name(camera, kind)` (or the role's bucket): streaming images over the `imagery-in` link, the others over CFDP. Yamcs sets the `number`, `name` and `url_*` values under `meta_path(camera, kind)` (or the role's `path`).
  - The URLs are the same as before (`/storage/buckets/<name>/objects/<file>`), so Grafana keeps working.
  - Every image of the run is kept: the buckets' limits (set by the generator) are sized for a mission. An image a transmitter cannot queue keeps its number for the next one, and a failed transfer is logged; a failing command never stops the TC listener.
- Commanders, the camera handler and transmitters call `camera_naming` (or `ImagesHandler`) and never assemble a name themselves.
- Camera commands reach the robot's handler only with a `camera_name` of the command's camera type (`CAMERA_COMMAND_TYPE`): `YamcsTMTC.setup_command_callbacks` wraps their handlers with `commands_handler.check_camera_argument`, which logs and drops any other camera (the server MDB may list cameras this robot does not have). The commanders do not check it again.
- Generic vs robot-specific: what follows from the robot yaml or the naming rule is generic (`cameras_of_type`, the camera argument check, `check_kind_resolutions`); how each robot snaps, processes and transmits images, its `KIND_RESOLUTION` and `STREAMING_FIELDS`, and its command policy (e.g. the Pragyaan camera power gate) stay in `src/mission_specific/<robot>/tmtc`, even where two robots match today.
- Streaming is per camera: one streaming job and one compression model per rgba camera. The streaming-state telemetry checks that camera's own job.
- Turning the camera on or off only starts or stops cameras whose type includes `rgba`.
- `robot.py` only creates the render products listed in each camera's `type`.

## 5. CI

A standalone script runs steps 2–4 against a running Yamcs server for a robot and controller pair, without Isaac Sim (exit code 1 if anything is missing). It checks everything except the handler argument names, which only the sim knows:

```
pixi run -e yamcs check-yamcs-contract         # Pragyaan, Yamcs instance workshop
pixi run -e yamcs check-yamcs-contract-husky   # Husky, Yamcs instance husky
python scripts/check_yamcs_contract.py --robot pragyaan --controller pragyaan-controller [--address localhost:8090 --instance workshop --tm-transport ccsds]
```

The unit tests (`test/unit/test_robot_camera_confs.py`, `test/unit/test_camera_naming.py`) also check, without a server, that every `cfg/robot` camera list parses, that the husky and pragyaan cameras have the resolution of each of their image kinds (`KIND_RESOLUTION` in `src/mission_specific/<robot>/tmtc/enums.py`, also checked by the camera handler at startup), that their `STREAMING_FIELDS` are valid MDB names, and that every `cfg/controller` yaml has `mdb_space_systems`, a boolean `images.clear_buckets_on_startup` if set, and unique image bucket names.

CI generates the MDBs before starting Yamcs: `artefacts.Dockerfile` runs `mdb/generate_mdb_{rover,lander,admin}.py` of yamcs-mission-control-pragyaan (from its own `mdb/mission.yaml`) and `mdb/generate_mdb_rover.py` of yamcs-mission-control-husky with `OMNILRS_ROOT=/workspace/omnilrs` (from the OmniLRS commit under test). The sim then runs the same check at startup, and `test/ci_artefacts/test_yamcs_sanity*.py` (Pragyaan) and `test/ci_artefacts/test_yamcs_husky_sanity.py` (Husky) check that the startup "no data" image metadata arrived for every (camera, kind) of the robot yaml. The Husky test also captures an image with every camera command and checks that its image metadata arrives.

## 6. Deleted

- **OmniLRS:**
  - `cfg/mdb/`
  - `scripts/fix_yamcs_tmp.sh` and the pixi `fix-tmp` task
  - the `/tmp` writes in `ImagesHandler`
  - the `mdb:` file lists
- **Yamcs repos:**
  - `mdb/cfg/<robot>.yaml` (the robot yaml copy)
  - the deploy paths and `deploy_buckets` logic in `_mdb_cli.py`
  - the `/tmp` image bucket list in `yamcs.yaml`, replaced by the generated image buckets

## 7. Yaml layout

- **Both robot yamls:** a `type` on each camera and a comment pointing to `robot_camera_confs.py` and `camera_naming.py`.
- **Both controller yamls:**
  - fully hand-written; no generated sections remain
  - `mdb:` file list → `mdb_space_systems: ["/Rover", "/Lander", "/Admin"]` for Pragyaan, `["/Rover"]` for Husky
  - camera buckets and per-camera telemetry removed
  - `images.buckets` changed from a list to entries named by role (`lander`, `monitoring`; empty for Husky)
  - `clear_buckets_on_startup: true` added (optional, default true)
  - the `crf` and `seed` nulls restored

## 8. Smaller choices

- Lander and monitoring buckets are named by role, so the code uses `save_image(img, "lander")` and no bucket name is written in Python.
- APXS stays under `payload.apxs.bucket`, to avoid moving unrelated config.
- `CAMERA_ROOT = "/Rover/camera"` is a constant in the module, not yaml. Both robots use it; the Pragyaan ground segment has the same constant in `mdb/mdb_utils.py`, the Husky generator takes it from this module.
- Every image of a run is kept (bucket limits sized for a mission). By default each OmniLRS start is a new run: `clear_buckets_on_startup` (default true) empties the buckets and numbering restarts at 0000. With `false`, the images of earlier runs are kept and numbering continues after the last one.

- **CI generator source:** use yamcs-mission-control main for CI to generate the MDB, so it always runs against the OmniLRS commit under test.
- **Grafana dashboards:** they refer to camera parameter paths. Disregard for now.
- **Stale-bucket cleanup:** leftover image buckets on the server (e.g. `images_cam_depth_streaming` after `cam_depth` became depth-only) are only warned about by the startup check, never deleted.
