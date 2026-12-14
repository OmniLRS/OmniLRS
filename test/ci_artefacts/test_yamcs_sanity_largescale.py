import os
import signal
import socket
import subprocess
import time
from pathlib import Path

import pytest
import yaml

from src.configurations.robot_camera_confs import parse_cameras
from src.tmtc import camera_naming

REPO_ROOT = Path(__file__).resolve().parents[2]
# LargeScale cold start on CI (fresh container: crater/DEM generation, uncached mesh backbone,
# robot loading) takes well over 10 minutes. Keep within the Artefacts job timeout (defined in artefacts.yaml).
STARTUP_TIMEOUT = int(os.environ.get("OMNILRS_TEST_TIMEOUT", "1200"))
TELEMETRY_TIMEOUT = int(os.environ.get("OMNILRS_TELEMETRY_TIMEOUT", "120"))

YAMCS_ADDRESS = os.environ.get("YAMCS_ADDRESS", "localhost:8090")
YAMCS_INSTANCE = os.environ.get("YAMCS_INSTANCE", "workshop")
YAMCS_PROCESSOR = os.environ.get("YAMCS_PROCESSOR", "realtime")

MC_DIR_CANDIDATES = [
    os.environ.get("YAMCS_MC_DIR"),
    "/workspace/yamcs-mission-control-pragyaan",
    str(REPO_ROOT.parent / "yamcs-mission-control-pragyaan"),
]

SIM_COMMAND = [
    "pixi",
    "run",
    "--environment",
    "ci",
    "yamcs-largescale",
    "rendering.renderer.headless=true",
    # For some reason AWS EKS AMI's duplicate NVIDIA Vulkan ICDs, making one GPU enumerate
    # causing Isaac to think there are two gpus available and then die.
    # Disable and pin.
    "rendering.renderer.multi_gpu=false",
    "rendering.renderer.active_gpu=0",
]

# Robot of the sim task (robot=pragyaan); its yaml camera list defines the camera image buckets.
ROBOT = "pragyaan"

# The last startup message to appear; once seen, startup is complete.
FINAL_MARKER = "ArticulationTelemetry initialized"

# Fast fail on the following.
FATAL_MARKERS = [
    "Error executing job",
    "ModuleNotFoundError",
    "is not available in environment",
    "carb.crashreporter-breakpad",
    "Simulation exited before being fully initialized",
]


def _log_dir():
    # Artefacts upload dir if available, otherwise a local test dir.
    upload_dir = os.environ.get("ARTEFACTS_SCENARIO_UPLOAD_DIR")
    log_dir = Path(upload_dir) if upload_dir else Path(__file__).resolve().parent
    log_dir.mkdir(parents=True, exist_ok=True)
    return log_dir


# Top and side video of the robot, next to the logs (conftest.py writes the test steps it shows).
VIDEO_PATH = _log_dir() / "rover_yamcs_sanity_largescale.mp4"


def _port_open(address):
    host, port = address.rsplit(":", 1)
    try:
        with socket.create_connection((host, int(port)), timeout=2):
            return True
    except OSError:
        return False


class YamcsServer:
    def __init__(self, mc_dir):
        self.log_path = _log_dir() / "yamcs_server_largescale.log"
        self._log_file = open(self.log_path, "w")
        self.proc = subprocess.Popen(
            ["./mvnw", "-B", "yamcs:run"],
            cwd=Path(mc_dir) / "yamcs-server",
            stdout=self._log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def wait_until_reachable(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if _port_open(YAMCS_ADDRESS):
                return True
            if self.proc.poll() is not None:
                return False
            time.sleep(2)
        return False

    def stop(self):
        if self.proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGINT)
                self.proc.wait(timeout=30)
            except (subprocess.TimeoutExpired, ProcessLookupError):
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self._log_file.close()


class SimProcess:
    def __init__(self):
        self.log_path = _log_dir() / "sim_startup_yamcs_largescale.log"
        self._log_file = open(self.log_path, "w")
        self.proc = subprocess.Popen(
            SIM_COMMAND,
            cwd=REPO_ROOT,
            env={**os.environ, "OMNILRS_ROBOT_VIDEO": str(VIDEO_PATH)},
            stdout=self._log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    @property
    def log(self):
        return self.log_path.read_text(errors="replace")

    def wait_for_startup(self, timeout):
        """Returns False only if the timeout expired while the sim was still starting up."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            log = self.log
            if FINAL_MARKER in log:
                return True
            if any(fatal in log for fatal in FATAL_MARKERS):
                return True
            if self.proc.poll() is not None:
                return True
            time.sleep(2)
        return FINAL_MARKER in self.log

    def log_tail(self, num_lines=20):
        return "\n".join(line[:200] for line in self.log.splitlines()[-num_lines:])

    def assert_marker(self, marker):
        assert marker in self.log, (
            f"Expected startup marker {marker!r} not found in sim output (see {self.log_path.name})"
        )

    def stop(self):
        if self.proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGINT)
                self.proc.wait(timeout=60)
            except (subprocess.TimeoutExpired, ProcessLookupError):
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self._log_file.close()


class FreshTelemetry:
    """Parameter values received from this sim run only, waited for up to a shared deadline."""

    def __init__(self, names, subscription, timeout):
        self.names = names
        self._subscription = subscription
        self._deadline = time.monotonic() + timeout

    def _wait(self, match):
        while True:
            hits = {
                name: pval.eng_value
                for name, pval in list(self._subscription.value_cache.items())
                if match(name) and pval.eng_value is not None
            }
            if hits or time.monotonic() >= self._deadline:
                return hits
            time.sleep(1)

    def get(self, name):
        assert name in self.names, f"{name!r} is not defined in the MDB of instance {YAMCS_INSTANCE!r}"
        return self._wait(lambda n: n == name).get(name)

    def with_prefix(self, prefix):
        return self._wait(lambda n: n.startswith(prefix))


@pytest.fixture(scope="session")
def yamcs_server():
    # In case you're using an already-running server
    if _port_open(YAMCS_ADDRESS):
        yield None
        return

    mc_dir = next((d for d in MC_DIR_CANDIDATES if d and Path(d).is_dir()), None)
    if mc_dir is None:
        pytest.skip(
            "yamcs-mission-control-pragyaan checkout not found "
            "(set YAMCS_MC_DIR) and no server running at " + YAMCS_ADDRESS
        )

    server = YamcsServer(mc_dir)
    try:
        assert server.wait_until_reachable(STARTUP_TIMEOUT), (
            f"Yamcs server did not come up at {YAMCS_ADDRESS} (see {server.log_path.name})"
        )
        yield server
    finally:
        server.stop()


@pytest.fixture(scope="session")
def subscription(yamcs_server):
    from yamcs.client import YamcsClient

    client = YamcsClient(YAMCS_ADDRESS)
    mdb = client.get_mdb(instance=YAMCS_INSTANCE)
    names = [p.qualified_name for p in mdb.list_parameters() if not p.qualified_name.startswith("/yamcs")]
    assert names, f"No parameters defined in the MDB of instance {YAMCS_INSTANCE!r}"

    processor = client.get_processor(instance=YAMCS_INSTANCE, processor=YAMCS_PROCESSOR)
    # Enforce no cached values because a reused Yamcs server may hold values from an earlier sim run.
    sub = processor.create_parameter_subscription(names, send_from_cache=False)
    try:
        yield names, sub
    finally:
        print("\nTelemetry received from this sim run:")
        for name, pval in sorted(sub.value_cache.items()):
            print(f"  {name} = {pval.eng_value}")
        sub.cancel()


# Depends on subscription so values the sim publishes once at startup are captured.
@pytest.fixture(scope="session")
def sim(yamcs_server, subscription):
    process = SimProcess()
    try:
        if not process.wait_for_startup(STARTUP_TIMEOUT):
            # Fail every dependent test with the real cause instead of misleading marker/telemetry failures.
            pytest.fail(
                f"Sim startup timed out: final marker {FINAL_MARKER!r} not reached within "
                f"{STARTUP_TIMEOUT}s (see {process.log_path.name}). Last sim output:\n{process.log_tail()}",
                pytrace=False,
            )
        yield process
    finally:
        process.stop()


@pytest.fixture(scope="session")
def telemetry(sim, subscription):
    names, sub = subscription
    return FreshTelemetry(names, sub, TELEMETRY_TIMEOUT)


@pytest.fixture(scope="session")
def camera_image_meta_paths():
    """Image metadata space system of every (camera, kind) of the robot yaml, named by src/tmtc/camera_naming.py."""
    with open(REPO_ROOT / "cfg" / "robot" / f"{ROBOT}.yaml") as f:
        cameras = yaml.safe_load(f)["robots_settings"]["parameters"]["camera"]
    return [path for *_, path in camera_naming.camera_buckets(parse_cameras(cameras))]


"""
Start up test markers.
"""


def test_sim_connected_to_yamcs(sim):
    sim.assert_marker("is reachable. Continuing startup.")


def test_app_ready(sim):
    sim.assert_marker("app ready")


# Printed by LargeScaleTerrainManager.update_visual_mesh() during the initial build.
def test_terrain_clipmaps_built(sim):
    sim.assert_marker("clipmaps updated")


def test_terrain_rocks_sampled(sim):
    sim.assert_marker("rock manager sampled")


def test_terrain_colliders_built(sim):
    sim.assert_marker("collider manager updated")


def test_articulation_control_initialized(sim):
    sim.assert_marker("ArticulationControl initialized")


def test_articulation_telemetry_initialized(sim):
    sim.assert_marker("ArticulationTelemetry initialized")


def test_no_fatal_errors(sim):
    for fatal in FATAL_MARKERS:
        assert fatal not in sim.log, f"Fatal marker {fatal!r} found in sim output"


def test_lander_static_asset_found(sim):
    assert "Defaulting to global position reporting" not in sim.log, (
        "Lander static asset missing at /StaticAssets/lander"
    )


def test_sim_process_alive(sim):
    assert sim.proc.poll() is None, f"Sim process exited (rc={sim.proc.returncode})"


"""
Telemetry tests.
"""


def test_telemetry_battery_charge_exists(telemetry):
    assert telemetry.get("/Rover/battery_charge") is not None


def test_telemetry_battery_voltage_exists(telemetry):
    assert telemetry.get("/Rover/battery_voltage") is not None


def test_telemetry_camera_exists(telemetry):
    assert telemetry.with_prefix("/Rover/camera/")


def test_telemetry_image_metadata_for_every_camera_and_kind(telemetry, camera_image_meta_paths):
    # OmniLRS uploads a "no data" image to every bucket at startup, which sets <meta path>/number etc.
    assert camera_image_meta_paths, f"No camera image buckets computed for robot {ROBOT!r}"
    missing = [path for path in camera_image_meta_paths if telemetry.get(f"{path}/number") is None]
    assert not missing, f"No image metadata from this sim run for {missing}"


def test_telemetry_go_nogo_is_nogo(telemetry):
    assert telemetry.get("/Rover/go_nogo") == "NOGO"


def test_telemetry_motor_current_not_empty(telemetry):
    assert telemetry.get("/Rover/motor_current"), "motor_current missing or empty list"


def test_telemetry_payload_exists(telemetry):
    assert telemetry.with_prefix("/Rover/payload/")


def test_telemetry_pose_ground_truth_has_position_and_orientation(telemetry):
    pose = telemetry.get("/Rover/pose_ground_truth")
    assert pose is not None
    assert "position" in pose
    assert "orientation" in pose


def test_telemetry_has_7_temperatures(telemetry):
    temperatures = [name for name in telemetry.names if name.startswith("/Rover/temperature_")]
    assert len(temperatures) == 7, f"Expected 7 temperature parameters in the MDB, got {temperatures}"
    missing = [name for name in temperatures if telemetry.get(name) is None]
    assert not missing, f"No value from this sim run for {missing}"


def test_telemetry_total_current_in_exists(telemetry):
    assert telemetry.get("/Rover/total_current_in") is not None


def test_telemetry_total_current_out_exists(telemetry):
    assert telemetry.get("/Rover/total_current_out") is not None


def test_telemetry_obc_state_exists(telemetry):
    assert telemetry.get("/Rover/obc_state") is not None


def test_durations_within_baseline(check_durations, sim):
    # Keep this test last: it compares the durations of this run with durations_baseline.yaml (Artefacts infra only).
    check_durations(sim.log)
