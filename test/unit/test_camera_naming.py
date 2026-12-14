"""Unit tests for the Yamcs camera naming rule in src/tmtc/camera_naming.py (no Isaac Sim required).
The robot camera config itself (parse_cameras) is tested in test_robot_camera_confs.py.

python -m pytest -v test/unit/test_camera_naming.py
"""

import re
from pathlib import Path

import pytest
import yaml

from src.configurations.robot_camera_confs import CAMERA_TYPES, parse_cameras
from src.mission_specific.husky.tmtc.enums import KIND_RESOLUTION as HUSKY_KIND_RESOLUTION
from src.mission_specific.husky.tmtc.enums import STREAMING_FIELDS as HUSKY_STREAMING_FIELDS
from src.mission_specific.pragyaan.tmtc.enums import KIND_RESOLUTION as PRAGYAAN_KIND_RESOLUTION
from src.mission_specific.pragyaan.tmtc.enums import STREAMING_FIELDS as PRAGYAAN_STREAMING_FIELDS
from src.tmtc import camera_naming

REPO_ROOT = Path(__file__).resolve().parents[2]
CONTROLLER_YAMLS = sorted((REPO_ROOT / "cfg" / "controller").glob("*.yaml"))

CAMERA_CONF = [
    {"name": "cam_depth", "prim_path": "/Robot/depth", "type": ["depth"], "resolutions": {"high": [1440, 1080]}},
    {"name": "NavCam_left", "prim_path": "/Robot/left", "type": ["rgba"], "resolutions": {"low": [320, 240]}},
    {"name": "both", "prim_path": "/Robot/both", "type": ["rgba", "depth"], "resolutions": {"low": [64, 48]}},
]


def test_every_camera_type_has_kinds():
    # camera_naming does not import robot_camera_confs (the Yamcs generators load it by path)
    assert set(camera_naming.KINDS_BY_TYPE) == set(CAMERA_TYPES)


def test_kinds_follow_camera_type():
    cameras = parse_cameras(CAMERA_CONF)
    assert [camera_naming.camera_kinds(cam) for cam in cameras] == [
        ("depth",),
        ("streaming", "oncommand"),
        ("streaming", "oncommand", "depth"),
    ]


KIND_RESOLUTION = {"streaming": "low", "oncommand": "high", "depth": "high"}


def test_check_kind_resolutions():
    ok = {"name": "ok", "prim_path": "/p", "type": ["rgba", "depth"], "resolutions": {"low": [4, 3], "high": [8, 6]}}
    depth = {"name": "d", "prim_path": "/p", "type": ["depth"], "resolutions": {"high": [8, 6]}}
    camera_naming.check_kind_resolutions(parse_cameras([ok, depth]), KIND_RESOLUTION)
    # NavCam_left (rgba) has no high resolution for its oncommand images
    with pytest.raises(ValueError, match="'NavCam_left': oncommand images use resolution 'high'"):
        camera_naming.check_kind_resolutions(parse_cameras(CAMERA_CONF), KIND_RESOLUTION)


def test_paths_and_bucket_names():
    assert camera_naming.camera_system("NavCam_left") == "/Rover/camera/NavCam_left"
    assert camera_naming.meta_path("NavCam_left", "oncommand") == "/Rover/camera/NavCam_left/oncommand"
    assert camera_naming.streaming_param("NavCam_left", "state") == "/Rover/camera/NavCam_left/streaming/state"
    assert camera_naming.bucket_name("NavCam_left", "streaming") == "images_NavCam_left_streaming"


def test_camera_buckets():
    cameras = parse_cameras(CAMERA_CONF[:2])
    assert camera_naming.camera_buckets(cameras) == [
        ("cam_depth", "depth", "images_cam_depth_depth", "/Rover/camera/cam_depth/depth"),
        ("NavCam_left", "streaming", "images_NavCam_left_streaming", "/Rover/camera/NavCam_left/streaming"),
        ("NavCam_left", "oncommand", "images_NavCam_left_oncommand", "/Rover/camera/NavCam_left/oncommand"),
    ]


def test_cameras_for_command_by_type_in_yaml_order():
    cameras = parse_cameras(CAMERA_CONF)
    assert camera_naming.cameras_for_command(cameras, "camera_capture_depth") == ["cam_depth", "both"]
    for command in ("camera_capture_high", "camera_streaming", "set_camera_streaming_params"):
        assert camera_naming.cameras_for_command(cameras, command) == ["NavCam_left", "both"]


@pytest.mark.parametrize(
    "streaming_fields", [HUSKY_STREAMING_FIELDS, PRAGYAAN_STREAMING_FIELDS], ids=["husky", "pragyaan"]
)
def test_streaming_fields_are_valid_mdb_names(streaming_fields):
    # STREAMING_FIELDS of each robot's tmtc/enums.py: parameter names under /Rover/camera/<camera>/streaming/
    assert "state" in streaming_fields and len(set(streaming_fields)) == len(streaming_fields)
    for field in streaming_fields:
        assert re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", field), field


def test_image_buckets_cover_cameras_roles_and_payloads():
    cameras = parse_cameras(
        [{"name": "NavCam_left", "prim_path": "/l", "type": ["rgba"], "resolutions": {"low": [4, 3]}}]
    )
    yamcs_tmtc = {
        "images": {"buckets": {"lander": {"name": "images_lander", "path": "/Lander/camera/images_oncommand"}}},
        "payload": {"apxs": {"resolution": [4, 3], "bucket": {"name": "images_apxs", "path": "/Rover/payload/apxs"}}},
    }
    assert camera_naming.image_buckets(cameras, yamcs_tmtc) == [
        ("images_NavCam_left_streaming", "/Rover/camera/NavCam_left/streaming"),
        ("images_NavCam_left_oncommand", "/Rover/camera/NavCam_left/oncommand"),
        ("images_lander", "/Lander/camera/images_oncommand"),
        ("images_apxs", "/Rover/payload/apxs"),
    ]


def _robots_settings(path: Path) -> dict:
    return yaml.safe_load(path.read_text())["robots_settings"]


@pytest.mark.parametrize(
    "robot, kind_resolution",
    [("husky", HUSKY_KIND_RESOLUTION), ("pragyaan", PRAGYAAN_KIND_RESOLUTION)],
    ids=["husky", "pragyaan"],
)
def test_robot_yaml_cameras_have_the_resolutions_of_their_kinds(robot, kind_resolution):
    # The Yamcs camera handler of each robot snaps every image kind at the resolution of its enums.py
    parameters = _robots_settings(REPO_ROOT / "cfg" / "robot" / f"{robot}.yaml")["parameters"]
    camera_naming.check_kind_resolutions(parse_cameras(parameters.get("camera")), kind_resolution)


@pytest.mark.parametrize("controller_yaml", CONTROLLER_YAMLS, ids=lambda path: path.stem)
def test_controller_yaml_has_the_yamcs_startup_keys(controller_yaml):
    # <robot>-controller.yaml pairs with cfg/robot/<robot>.yaml
    robot = controller_yaml.stem.removesuffix("-controller")
    cameras = parse_cameras(_robots_settings(REPO_ROOT / "cfg" / "robot" / f"{robot}.yaml")["parameters"].get("camera"))
    yamcs_tmtc = _robots_settings(controller_yaml)["yamcs_tmtc"]
    assert yamcs_tmtc["mdb_space_systems"]
    assert isinstance(yamcs_tmtc["images"].get("clear_buckets_on_startup", True), bool)  # optional, default true
    buckets = camera_naming.image_buckets(cameras, yamcs_tmtc)  # images.buckets is keyed by role
    assert len({name for name, _ in buckets}) == len(buckets), f"duplicate image bucket names: {buckets}"
