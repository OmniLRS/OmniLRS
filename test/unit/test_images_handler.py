"""Unit tests for src/tmtc/images_handler.py with a fake Yamcs storage client (no Isaac Sim, no Yamcs server).

python -m pytest -v test/unit/test_images_handler.py
"""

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
    """Mimics the yamcs-client StorageClient calls ImagesHandler makes, on buckets that already exist (they are
    defined on the Yamcs side)."""

    def __init__(self, existing=None, fail=False, page_size=None):
        self.buckets = {name: [] for name in (STREAMING, ONCOMMAND, "images_lander")}
        self.buckets.update({name: list(objects) for name, objects in (existing or {}).items()})
        self.fail = fail
        self.page_size = page_size  # objects returned per listing, None = all
        self.sizes = {}  # object name -> uploaded image (width, height)

    def list_objects(self, bucket_name):
        objects = self.buckets[bucket_name][: self.page_size]
        return SimpleNamespace(objects=[SimpleNamespace(name=name) for name in objects])

    def remove_object(self, bucket_name, object_name):
        self.buckets[bucket_name].remove(object_name)

    def upload_object(self, bucket_name, object_name, file_obj, content_type=None):
        if self.fail:
            raise RuntimeError("Maximum bucket size exceeded")
        assert content_type == "image/png"
        assert file_obj.read(8) == b"\x89PNG\r\n\x1a\n"
        file_obj.seek(0)
        self.sizes[object_name] = Image.open(file_obj).size
        self.buckets[bucket_name].append(object_name)


class FakeProcessor:
    def __init__(self):
        self.values = {}

    def set_parameter_values(self, values):
        self.values.update(values)


def _handler(storage, clear=True, no_data_image_path="unused.png"):
    images_conf = {
        "no_data_image_path": str(no_data_image_path),
        "buckets": {"lander": {"name": "images_lander", "path": "/Lander/camera/images_oncommand"}},
    }
    if clear is not None:  # None: key left out (default true)
        images_conf["clear_buckets_on_startup"] = clear
    processor = FakeProcessor()
    handler = ImagesHandler(storage, processor, "localhost:8090", images_conf, "http://nginx", CAMERAS)
    return handler, processor


def _image():
    return Image.new("RGB", (8, 8))


def test_uploads_and_publishes_metadata():
    storage = FakeStorage()
    handler, processor = _handler(storage)

    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    path = camera_naming.meta_path("NavCam_left", "streaming")
    assert processor.values[path + "/number"] == 0
    assert processor.values[path + "/name"] == f"{STREAMING}_0000.png"
    assert processor.values[path + "/url_storage"] == f"/storage/buckets/{STREAMING}/objects/{STREAMING}_0000.png"
    assert (
        processor.values[path + "/url_full"]
        == f"http://localhost:8090/api/storage/buckets/{STREAMING}/objects/{STREAMING}_0000.png"
    )
    assert storage.buckets[STREAMING] == [f"{STREAMING}_0000.png"]


def test_keeps_every_image():
    storage = FakeStorage()
    handler, _ = _handler(storage)
    for _ in range(50):
        handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    assert storage.buckets[STREAMING] == [f"{STREAMING}_{i:04d}.png" for i in range(50)]


@pytest.mark.parametrize("clear", [True, None], ids=["clear", "default"])
def test_prepare_buckets_empties_every_bucket(clear):
    storage = FakeStorage(existing={STREAMING: ["a.png", "b.png", "c.png"], "images_lander": ["d.png"]}, page_size=2)
    handler, _ = _handler(storage, clear=clear)
    handler.prepare_buckets()
    assert storage.buckets == {STREAMING: [], ONCOMMAND: [], "images_lander": []}
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    assert storage.buckets[STREAMING] == [f"{STREAMING}_0000.png"]


def test_prepare_buckets_without_clear_keeps_images_and_continues_numbering():
    existing = [f"{STREAMING}_0000.png", f"{STREAMING}_0011.png", f"{STREAMING}_0002.png", "image_stream_0099.png"]
    storage = FakeStorage(existing={STREAMING: existing, "images_lander": ["images_lander_0004.png"]})
    handler, processor = _handler(storage, clear=False)
    handler.prepare_buckets()
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="oncommand")
    handler.save_image(_image(), role="lander")
    # after the highest OmniLRS image (other names ignored); empty buckets start at 0000
    assert storage.buckets[STREAMING] == existing + [f"{STREAMING}_0012.png"]
    assert processor.values[camera_naming.meta_path("NavCam_left", "streaming") + "/number"] == 12
    assert storage.buckets[ONCOMMAND] == [f"{ONCOMMAND}_0000.png"]
    assert storage.buckets["images_lander"] == ["images_lander_0004.png", "images_lander_0005.png"]
    assert handler.image_count("lander") == 6


def test_role_image_goes_to_its_bucket():
    storage = FakeStorage()
    handler, processor = _handler(storage)
    handler.save_image(_image(), role="lander")
    assert storage.buckets["images_lander"] == ["images_lander_0000.png"]
    assert processor.values["/Lander/camera/images_oncommand/number"] == 0
    assert handler.image_count("lander") == 1


def test_upload_failure_is_logged_and_skipped(capsys):
    storage = FakeStorage(fail=True)
    handler, processor = _handler(storage)
    handler.save_image(_image(), role="lander")
    assert "images_lander failed" in capsys.readouterr().out
    assert processor.values == {}
    assert handler.image_count("lander") == 0


def test_no_data_images_use_the_resolution_of_each_bucket(tmp_path):
    no_data = tmp_path / "no_data.png"
    Image.new("RGB", (10, 7)).save(no_data)
    storage = FakeStorage()
    handler, _ = _handler(storage, no_data_image_path=no_data)
    handler.snap_no_data_camera_images({"streaming": "low", "oncommand": "high", "depth": "high"})
    handler.snap_no_data_image("lander", (5, 2))
    assert storage.sizes == {
        f"{STREAMING}_0000.png": (4, 3),
        f"{ONCOMMAND}_0000.png": (8, 6),
        "images_lander_0000.png": (5, 2),
    }


class FakeImageryTransmitter:
    def __init__(self, buckets, ok=True):
        self.buckets, self.ok, self.sent = buckets, ok, []

    def handles(self, bucket_name):
        return bucket_name in self.buckets

    def transmit(self, bucket_name, image_number, data, gentime):
        assert data[:8] == b"\x89PNG\r\n\x1a\n"
        self.sent.append((bucket_name, image_number))
        return self.ok


def test_streaming_images_go_to_the_imagery_transmitter_and_the_others_to_their_bucket():
    storage = FakeStorage()
    handler, processor = _handler(storage)
    transmitter = FakeImageryTransmitter({STREAMING})
    handler.set_streaming_imagery_transmitter(transmitter)

    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="oncommand")

    # Yamcs stores the streaming images and sets their metadata: nothing over HTTP for them
    assert transmitter.sent == [(STREAMING, 0), (STREAMING, 1)]
    assert storage.buckets[STREAMING] == []
    assert storage.buckets[ONCOMMAND] == [f"{ONCOMMAND}_0000.png"]
    assert all(not name.startswith(camera_naming.meta_path("NavCam_left", "streaming")) for name in processor.values)


def test_streaming_image_not_sent_keeps_its_number():
    handler, _ = _handler(FakeStorage())
    transmitter = FakeImageryTransmitter({STREAMING}, ok=False)
    handler.set_streaming_imagery_transmitter(transmitter)
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    handler.save_camera_image(_image(), camera_name="NavCam_left", kind="streaming")
    assert transmitter.sent == [(STREAMING, 0), (STREAMING, 0)]
