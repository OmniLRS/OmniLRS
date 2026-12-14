"""Unit tests for src/tmtc/images_handler.py with fake transmitters and a fake Yamcs storage client (no Isaac Sim, no
Yamcs server).

python -m pytest -v test/unit/test_images_handler.py
"""

import io
from types import SimpleNamespace

import pytest

Image = pytest.importorskip("PIL.Image")

from src.configurations.robot_camera_confs import parse_cameras  # noqa: E402
from src.tmtc import camera_naming  # noqa: E402
from src.tmtc.images_handler import ImagesHandler  # noqa: E402

CAMERAS = parse_cameras(
    [{"name": "NavCam_left", "prim_path": "/l", "type": ["rgba"], "resolutions": {"low": [4, 3], "high": [8, 6]}}]
)
STREAMING = camera_naming.bucket_name("NavCam_left", "streaming")
ONCOMMAND = camera_naming.bucket_name("NavCam_left", "oncommand")


class FakeStorage:
    """Mimics the yamcs-client StorageClient calls ImagesHandler makes at startup (prepare_buckets), on buckets that
    already exist (they are defined on the Yamcs side)."""

    def __init__(self, existing=None, page_size=None):
        self.buckets = {name: [] for name in (STREAMING, ONCOMMAND, "images_lander")}
        self.buckets.update({name: list(objects) for name, objects in (existing or {}).items()})
        self.page_size = page_size  # objects returned per listing, None = all

    def list_objects(self, bucket_name):
        objects = self.buckets[bucket_name][: self.page_size]
        return SimpleNamespace(objects=[SimpleNamespace(name=name) for name in objects])

    def remove_object(self, bucket_name, object_name):
        self.buckets[bucket_name].remove(object_name)


class FakeFileTransmitter:
    """Stands for the CfdpFileTransmitter: records (bucket, object name, image size) of every file it takes."""

    def __init__(self, ok=True):
        self.ok, self.sent = ok, []

    def queue_for_transmit(self, bucket_name, object_name, data):
        assert data[:8] == b"\x89PNG\r\n\x1a\n"
        self.sent.append((bucket_name, object_name, Image.open(io.BytesIO(data)).size))
        return self.ok

    def names(self, bucket_name):
        return [name for bucket, name, _ in self.sent if bucket == bucket_name]


class FakeImageryTransmitter:
    def __init__(self, buckets, ok=True):
        self.buckets, self.ok, self.sent = buckets, ok, []

    def handles(self, bucket_name):
        return bucket_name in self.buckets

    def queue_for_transmit(self, bucket_name, image_number, data, gentime):
        assert data[:8] == b"\x89PNG\r\n\x1a\n"
        self.sent.append((bucket_name, image_number))
        return self.ok


def _handler(storage=None, clear=True, no_data_image_path="unused.png", files_ok=True):
    images_conf = {
        "no_data_image_path": str(no_data_image_path),
        "buckets": {"lander": {"name": "images_lander", "path": "/Lander/camera/images_oncommand"}},
    }
    if clear is not None:  # None: key left out (default true)
        images_conf["clear_buckets_on_startup"] = clear
    handler = ImagesHandler(storage or FakeStorage(), images_conf, CAMERAS)
    files = FakeFileTransmitter(ok=files_ok)
    handler.set_file_transmitter(files)
    return handler, files


def _image():
    return Image.new("RGB", (8, 8))


def test_images_go_to_the_file_transmitter_with_their_bucket_and_name():
    handler, files = _handler()
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="oncommand")
    handler.save_image(_image(), role="lander")
    assert files.sent == [
        (ONCOMMAND, f"{ONCOMMAND}_0000.png", (8, 8)),
        ("images_lander", "images_lander_0000.png", (8, 8)),
    ]


def test_numbering_per_bucket():
    handler, files = _handler()
    for _ in range(50):
        handler.save_camera_image(_image(), camera_name="NavCam_left", kind="oncommand")
    handler.save_image(_image(), role="lander")
    assert files.names(ONCOMMAND) == [f"{ONCOMMAND}_{i:04d}.png" for i in range(50)]
    assert files.names("images_lander") == ["images_lander_0000.png"]
    assert handler.image_count("lander") == 1


def test_image_not_taken_keeps_its_number():
    handler, files = _handler(files_ok=False)
    handler.save_image(_image(), role="lander")
    handler.save_image(_image(), role="lander")
    assert files.names("images_lander") == ["images_lander_0000.png", "images_lander_0000.png"]
    assert handler.image_count("lander") == 0


def test_without_a_file_transmitter_saving_fails():
    handler = ImagesHandler(FakeStorage(), {"no_data_image_path": "unused.png", "buckets": {}}, CAMERAS)
    with pytest.raises(RuntimeError, match="set_file_transmitter"):
        handler.save_camera_image(_image(), camera_name="NavCam_left", kind="oncommand")


@pytest.mark.parametrize("clear", [True, None], ids=["clear", "default"])
def test_prepare_buckets_empties_every_bucket(clear):
    storage = FakeStorage(existing={ONCOMMAND: ["a.png", "b.png", "c.png"], "images_lander": ["d.png"]}, page_size=2)
    handler, files = _handler(storage, clear=clear)
    handler.prepare_buckets()
    assert storage.buckets == {STREAMING: [], ONCOMMAND: [], "images_lander": []}
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="oncommand")
    assert files.names(ONCOMMAND) == [f"{ONCOMMAND}_0000.png"]


def test_prepare_buckets_without_clear_keeps_images_and_continues_numbering():
    existing = [f"{ONCOMMAND}_0000.png", f"{ONCOMMAND}_0011.png", f"{ONCOMMAND}_0002.png", "image_stream_0099.png"]
    storage = FakeStorage(existing={ONCOMMAND: existing, "images_lander": ["images_lander_0004.png"]})
    handler, files = _handler(storage, clear=False)
    handler.prepare_buckets()
    handler.set_streaming_imagery_transmitter(streaming := FakeImageryTransmitter({STREAMING}))
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="oncommand")
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    handler.save_image(_image(), role="lander")
    # after the highest OmniLRS image (other names ignored); empty buckets start at 0000
    assert storage.buckets[ONCOMMAND] == existing
    assert files.names(ONCOMMAND) == [f"{ONCOMMAND}_0012.png"]
    assert streaming.sent == [(STREAMING, 0)]
    assert files.names("images_lander") == ["images_lander_0005.png"]
    assert handler.image_count("lander") == 6


def test_no_data_images_use_the_resolution_of_each_bucket(tmp_path):
    no_data = tmp_path / "no_data.png"
    Image.new("RGB", (10, 7)).save(no_data)
    handler, files = _handler(no_data_image_path=no_data)
    handler.snap_no_data_camera_images({"streaming": "low", "oncommand": "high", "depth": "high"})
    handler.snap_no_data_image("lander", (5, 2))
    assert sorted(files.sent) == sorted(
        [
            (STREAMING, f"{STREAMING}_0000.png", (4, 3)),
            (ONCOMMAND, f"{ONCOMMAND}_0000.png", (8, 6)),
            ("images_lander", "images_lander_0000.png", (5, 2)),
        ]
    )


def test_streaming_images_go_to_the_imagery_transmitter_and_the_others_to_the_file_transmitter():
    handler, files = _handler()
    transmitter = FakeImageryTransmitter({STREAMING})
    handler.set_streaming_imagery_transmitter(transmitter)

    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="oncommand")

    assert transmitter.sent == [(STREAMING, 0), (STREAMING, 1)]
    assert files.sent == [(ONCOMMAND, f"{ONCOMMAND}_0000.png", (8, 8))]


def test_streaming_image_not_sent_keeps_its_number():
    handler, _ = _handler()
    transmitter = FakeImageryTransmitter({STREAMING}, ok=False)
    handler.set_streaming_imagery_transmitter(transmitter)
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    assert transmitter.sent == [(STREAMING, 0), (STREAMING, 0)]
