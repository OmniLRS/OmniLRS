__author__ = "Aleksa Stanivuk, Shamistan Karimov, Bach Nguyen"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import logging
import time

import omni.timeline
from isaacsim import SimulationApp
from yamcs.client import YamcsClient

from src.configurations.procedural_terrain_confs import TerrainManagerConf
from src.configurations.simulator_mode_enum import SimulatorMode
from src.environments.large_scale_lunar import LargeScaleController
from src.environments.lunalab import LunalabController
from src.environments.lunaryard import LunaryardController
from src.environments.stellar_engine_env_mixin import StellarEngineEnvMixin
from src.environments.utils import set_moon_env_name
from src.environments_wrappers.rate import Rate
from src.environments_wrappers.robot_video_recorder import RobotVideo
from src.environments_wrappers.yamcs.commands_overlay import YamcsCommandsOverlay
from src.robots.robot import RobotManager
from src.simulation import Simulation

logger = logging.getLogger(__name__)
logging.basicConfig(format="%(asctime)s %(message)s", datefmt="%m/%d/%Y %I:%M:%S %p")


class Yamcs_SimulationManager:
    """
    Manages the simulation. This class is responsible for:
    - Initializing the simulation
    - Running the environment manager
    - Running the robot manager
    - Running the simulation
    - Cleaning the simulation

    Yamcs_SimulationManager is implemented in a simpler manner than the ROS2 manager:
    - there is no environment wrapper for each of the implemented environments (Lunalabn, Lunaryard, LargeScale)
    - there is no factory, but instead if/else was used
    for the reason that as for now, there is no implementation of environment alteration through Yamcs commands,
    nor is there a need for a wrapper that inherits from ROS's Node (as is the case with ROS_SimulationManager)
    The implementation may change in the future.
    """

    def __init__(
        self,
        cfg: dict,
        simulation_app: SimulationApp,
    ) -> None:
        """
        Initializes the simulation.

        Args:
            cfg (dict): Configuration dictionary.
            simulation_app (SimulationApp): SimulationApp instance.
        """

        self.cfg = cfg
        self.simulation_app = simulation_app
        self.timeline = omni.timeline.get_timeline_interface()

        # Block here until the Yamcs server is reachable and its instance is RUNNING (MDB loaded). This avoids the
        # ConnectionFailure crash users hit when launching the sim before the
        # Yamcs server is up. We do this before creating the simulation/scene so no
        # simulation state can drift while we wait.
        self._wait_for_yamcs(cfg["mode"]["instance_conf"]["address"], cfg["mode"]["instance_conf"]["instance"])

        # cfg/physics (lunar gravity, solver, time step), as in ROS2 mode. Without it, the simulation ran with the
        # Isaac Sim defaults, including Earth gravity.
        self.sim = Simulation(
            physics_dt=cfg["environment"]["physics_dt"],
            rendering_dt=cfg["environment"]["rendering_dt"],
            physics_scene=cfg["physics"]["physics_scene"],
        )

        set_moon_env_name(cfg["environment"]["name"])
        self._step_and_reset()
        self._setup_rate()

        self.EC = self._get_environment_controller(self.cfg["environment"]["name"])
        self.EC.load()
        self.simulation_app.add_wait(self.EC.get_wait_for_threads())

        self.RM = RobotManager(cfg["environment"]["robots_settings"], mode=SimulatorMode.YAMCS)

        self._setup_terrain_manager()
        self._preload_robot()
        if isinstance(self.EC, StellarEngineEnvMixin) and self.RM.robot.subsystems is not None:
            # True for Lunaryard and LargeScale, False for Lunalab
            # subsystems uses sun directions to calculate views no matter if stellar engine is enabled (sun moves) or not
            # subsystems is only initialized for mission-specific robots (e.g. pragyaan); skip otherwise.
            self.RM.robot.subsystems.set_sun_prim_path(self.EC.get_sun_prim_path())
        self._start_TMTC()
        self.EC.add_robot_manager(self.RM)
        self._step_and_reset()

    def _wait_for_yamcs(self, address: str, instance: str, poll_interval: float = 1.0) -> None:
        """
        Block until the Yamcs server at ``address`` responds and its ``instance`` is RUNNING
        (the MDB is loaded when the instance starts), polling every ``poll_interval`` seconds.
        Pumps ``simulation_app.update()`` between polls so the Isaac Sim window stays responsive while waiting.
        """
        # Silence urllib3's per-connection DEBUG spam during polling. The
        # main YamcsTMTC module also sets this, but it hasn't been imported yet.
        logging.getLogger("urllib3").setLevel(logging.WARNING)

        probe_client = YamcsClient(address)
        attempt = 0
        announced_waiting = False
        while True:
            try:
                state = next((i.state for i in probe_client.list_instances() if i.name == instance), "not defined")
                if state == "RUNNING":
                    print(
                        f"[Yamcs] Instance {instance!r} is RUNNING. Server at {address} is reachable. Continuing startup.",
                        flush=True,
                    )
                    return
                reason = f"instance {instance!r} is {state}"
            except Exception as e:
                reason = f"server is not reachable yet ({e.__class__.__name__})"
            if not announced_waiting:
                print(f"[Yamcs] {address}: {reason}. Waiting... Press Ctrl-C to abort.", flush=True)
                announced_waiting = True
            elif attempt % 10 == 0:
                # Re-announce every ~10 polls so the user knows we're still waiting.
                print(f"[Yamcs] Still waiting for {address}: {reason}...", flush=True)
            attempt += 1
            # Keep the Isaac Sim window responsive while we wait.
            try:
                self.simulation_app.update()
            except Exception:
                pass
            time.sleep(poll_interval)

    def _start_TMTC(self):
        robot_name = self.RM.robot.robot_name.replace("/", "")
        controller_name = self.RM.RM_conf.robot_controller

        if controller_name == "pragyaan-controller":
            from src.mission_specific.pragyaan.tmtc.pragyaan_controller import PragyaanController

            self.TMTC = PragyaanController(
                self.cfg["mode"]["instance_conf"],
                self.RM.RM_conf.yamcs_tmtc,
                robot_name,
                self.RM.robot_RG,
                self.RM.robot,
            )
        elif controller_name == "husky-controller":
            from src.mission_specific.husky.tmtc.husky_controller import HuskyController

            self.TMTC = HuskyController(
                self.cfg["mode"]["instance_conf"],
                self.RM.RM_conf.yamcs_tmtc,
                robot_name,
                self.RM.robot_RG,
                self.RM.robot,
            )
        elif controller_name == "":
            raise Exception("No robot controller was setup in yaml configurations.")
        else:
            raise Exception("Settings for '" + str(controller_name) + "' robot controller are not specified.")

        self.TMTC.start(self.RM.RM_conf.yamcs_tmtc["commands"])

    def _get_environment_controller(self, environment_name: str):
        self.EC = None
        if environment_name == "LargeScale":
            self.EC = LargeScaleController(
                mode=SimulatorMode.YAMCS,
                **self.cfg["environment"],
                is_simulation_alive=self.simulation_app.is_running,
                close_simulation=self.simulation_app.close,
            )
        elif environment_name == "Lunaryard":
            self.EC = LunaryardController(
                mode=SimulatorMode.YAMCS,
                **self.cfg["environment"],
                is_simulation_alive=self.simulation_app.is_running,
                close_simulation=self.simulation_app.close,
            )
        elif environment_name == "Lunalab":
            self.EC = LunalabController(
                mode=SimulatorMode.YAMCS,
                **self.cfg["environment"],
                is_simulation_alive=self.simulation_app.is_running,
                close_simulation=self.simulation_app.close,
            )

        return self.EC

    def _step_and_reset(self, n=100):
        for i in range(n):
            self.sim.step()
        self.sim.reset()

    def _setup_rate(self):
        if self.cfg["environment"]["enforce_realtime"]:
            self.rate = Rate(dt=self.cfg["environment"]["physics_dt"])
        else:
            self.rate = Rate(is_disabled=True)

    def _setup_terrain_manager(self):
        if "terrain_manager" in self.cfg["environment"].keys():
            self.terrain_manager_conf: TerrainManagerConf = self.cfg["environment"]["terrain_manager"]
            self.deform_delay = self.terrain_manager_conf.moon_yard.deformation_engine.delay
            self.enable_deformation = self.terrain_manager_conf.moon_yard.deformation_engine.enable
        else:
            self.enable_deformation = False

    def _preload_robot(self):
        self.RM.preload_robot(self.sim, get_height_func=self.EC.get_terrain_height)

    def run_simulation(self) -> None:
        """
        Runs the simulation.
        """

        self.timeline.play()
        # Opt-in test video (OMNILRS_ROBOT_VIDEO), with the received Yamcs commands as text overlay.
        video = RobotVideo(self.RM, YamcsCommandsOverlay())
        try:
            while self.simulation_app.is_running():
                self.rate.reset()
                # Apply the pause and resume commands. Keep this outside the is_playing() block below: that block is
                # skipped while paused, so a resume would never be read and the simulation would stay paused.
                self.TMTC.apply_simulation_control(self.sim)
                self.sim.step()

                if self.sim.is_playing():
                    did_reset = False

                    if hasattr(self.EC, "enable_stellar_engine") and self.EC.enable_stellar_engine:
                        self.EC.update_stellar_engine(dt=self.sim.get_physics_dt())

                    if self.sim.consume_restart():
                        logger.info("Timeline restarted: resetting the environment and robot")
                        self.sim.reset()

                        did_reset = True

                        if self.RM.robot is not None:
                            self.RM.robot.invalidate_articulation_api()

                    if not did_reset:
                        # Must happen before EC.update(), because LargeScale calls robot.get_pose().
                        if self.RM.robot is not None:
                            self.RM.robot.update_articulation_api()
                            if self.RM.robot.is_articulation_api_ready():
                                self.RM.robot.capture_spawn_joint_positions()
                                self.TMTC.apply_queued_commands(self.EC)
                        self.EC.update()
                        video.update()

                if not self.EC.monitor_thread_is_alive():
                    if self.EC.monitor_caught_ctrl_c():
                        logger.info("Ctrl-C: environment workers shut down. Stopping the simulation.")
                    else:
                        logger.warning("Environment worker thread died. Stopping the simulation.")
                    break

                self.rate.sleep()

        finally:
            video.close()
        if self.RM.robot is not None:
            self.RM.robot.invalidate_articulation_api()

        self.sim.stop()
        self.timeline.stop()
