__author__ = "Aleksa Stanivuk"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import io
import re
import time

from PIL import Image

from src.tmtc import camera_naming


class ImagesHandler:
    """Sends the images of the robot to their Yamcs storage bucket, over the datalinks.

    Buckets: one per robot camera and kind (named by camera_naming), one per role of images.buckets in the controller
    yaml (e.g. lander, monitoring), plus roles added later with add_bucket (e.g. a payload).
    The buckets are defined on the Yamcs side (etc/yamcs.yaml, generated together with the MDB) with limits sized to
    keep every image of a mission; the startup check (src/tmtc/yamcs_contract.py) verifies they exist.
    Images are named <bucket>_<number>.png. At startup, prepare_buckets() either deletes the images of every bucket
    (images.clear_buckets_on_startup: true, the default), so numbering restarts at 0000, or keeps them and continues
    each bucket's numbering after its last image (false), through the Yamcs storage API. Images are never deleted
    otherwise.
    Each image is encoded as PNG in memory and handed to a transmitter (set by YamcsTMTC at startup):
      - streaming images: StreamingImageryTransmitter, CCSDS packets on the Yamcs imagery-in link
        (src/tmtc/streaming_imagery_transmitter.py);
      - every other image: CfdpFileTransmitter, a CFDP class 2 file transfer on the Yamcs cfdp-in/cfdp-out links
        (src/tmtc/cfdp_file_transmitter.py).
    Yamcs stores the image in its bucket and sets the metadata parameters of the bucket (number, name, url_*). An image
    the transmitter does not take (its queue is full) keeps its number for the next one, and never stops the interval
    or TC thread that saved it.
    At startup, the camera handlers send the no-data image to their buckets (snap_no_data_camera_images,
    snap_no_data_image), resized to the resolution of the bucket's images.
    """

    # NOTE
    # image_0 is no no_data image
    # image_1 is the first image with real camera view
    INIT_COUNT = 0

    def __init__(self, storage_client, images_conf, cameras):
        self._storage = storage_client  # Yamcs storage API, only to prepare the buckets at startup
        self._streaming_imagery = None  # StreamingImageryTransmitter, see set_streaming_imagery_transmitter
        self._file_transmitter = None  # CfdpFileTransmitter, see set_file_transmitter
        self._NO_DATA_IMAGE_PATH = images_conf["no_data_image_path"]
        self._clear_on_startup = images_conf.get("clear_buckets_on_startup", True)
        self._counter = {}  # bucket name -> number of its next image
        self._roles = {}  # role -> bucket name
        self._cameras = cameras
        for _, _, bucket_name, _ in camera_naming.camera_buckets(cameras):
            self._add_bucket(bucket_name)
        for role, bucket_conf in images_conf["buckets"].items():
            self.add_bucket(role=role, bucket_conf=bucket_conf)

    def add_bucket(self, role: str, bucket_conf) -> None:
        """Register a bucket by role; bucket_conf has the bucket `name` (and the metadata space system `path`, which
        the Yamcs side uses)."""
        if role in self._roles:
            raise Exception(f"Bucket role {role} already exists.")
        self._add_bucket(bucket_conf["name"])
        self._roles[role] = bucket_conf["name"]

    def _add_bucket(self, bucket_name):
        if bucket_name in self._counter:
            raise Exception(f"Bucket with name {bucket_name} already exists.")
        self._counter[bucket_name] = self.INIT_COUNT

    def image_count(self, role: str) -> int:
        """Number of images sent so far to the bucket of that role."""
        return self._counter[self._roles[role]]

    def prepare_buckets(self):
        """At startup, before any upload. With images.clear_buckets_on_startup (default true), delete the objects of
        every bucket; otherwise keep them and continue each bucket's numbering after its last image."""
        for bucket_name in self._counter:
            if self._clear_on_startup:
                self._clear_bucket(bucket_name)
            else:
                self._counter[bucket_name] = self._next_number(bucket_name)

    def _clear_bucket(self, bucket_name):
        # Repeat the listing until the bucket is empty, in case a listing does not return every object
        while objects := self._storage.list_objects(bucket_name).objects:
            for obj in objects:
                self._storage.remove_object(bucket_name, obj.name)

    def _next_number(self, bucket_name) -> int:
        """Number after the highest <bucket>_<number>.png in the bucket (INIT_COUNT if there is none); other objects,
        e.g. uploaded by a mock, are ignored."""
        image_re = re.compile(re.escape(bucket_name) + r"_(\d+)\.png")
        numbers = [
            int(match.group(1))
            for obj in self._storage.list_objects(bucket_name).objects
            if (match := image_re.fullmatch(obj.name))
        ]
        return max(numbers) + 1 if numbers else self.INIT_COUNT

    def snap_no_data_camera_images(self, kind_resolution):
        """Upload the no-data image to every robot camera bucket, at the camera resolution of the bucket's kind
        (kind_resolution: image kind -> robot yaml resolutions key, e.g. streaming -> low)."""
        for cam in self._cameras:
            for kind in camera_naming.camera_kinds(cam):
                image = self._no_data_image(cam.resolutions[kind_resolution[kind]])
                self.save_camera_image(image, camera_name=cam.name, kind=kind)

    def snap_no_data_image(self, role: str, resolution):
        """Upload the no-data image to the bucket of that role, at resolution (width, height)."""
        self.save_image(self._no_data_image(resolution), role=role)

    def _no_data_image(self, resolution) -> Image.Image:
        return Image.open(self._NO_DATA_IMAGE_PATH).convert("RGB").resize(tuple(resolution))

    def set_streaming_imagery_transmitter(self, transmitter) -> None:
        """StreamingImageryTransmitter of the streaming buckets (those it handles)."""
        self._streaming_imagery = transmitter

    def set_file_transmitter(self, transmitter) -> None:
        """CfdpFileTransmitter of every other bucket."""
        self._file_transmitter = transmitter

    def save_camera_image(self, image: Image.Image, camera_name: str, kind: str):
        """Image of a robot camera; kind is one of camera_naming.camera_kinds(camera)."""
        self._save(image, camera_naming.bucket_name(camera_name, kind))

    def save_image(self, image: Image.Image, role: str):
        """Image for a bucket role (images.buckets in the controller yaml, or added with add_bucket)."""
        self._save(image, self._roles[role])

    def _save(self, image: Image.Image, bucket_name: str):
        number = self._counter[bucket_name]
        png = io.BytesIO()
        image.save(png, format="PNG")
        if self._streaming_imagery is not None and self._streaming_imagery.handles(bucket_name):
            sent = self._streaming_imagery.queue_for_transmit(bucket_name, number, png.getvalue(), time.time())
        elif self._file_transmitter is not None:
            sent = self._file_transmitter.queue_for_transmit(
                bucket_name, f"{bucket_name}_{number:04d}.png", png.getvalue()
            )
        else:
            raise RuntimeError(f"no transmitter for the images of bucket {bucket_name} (set_file_transmitter)")
        # The number is taken once the image is handed to a transmitter (sent for the streaming link, queued for
        # CFDP), not once it is on the ground: if the transfer fails later, that number stays missing in the bucket.
        if sent:
            self._counter[bucket_name] += 1
