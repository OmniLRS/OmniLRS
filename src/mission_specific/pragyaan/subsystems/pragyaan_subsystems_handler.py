__author__ = "Aleksa Stanivuk"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import logging
import math

import isaacsim.core.experimental.utils.prim as prim_utils
import isaacsim.core.experimental.utils.xform as xform_utils
import numpy as np
from scipy.spatial.transform import Rotation

from src.mission_specific.pragyaan.subsystems.neutron_spectrometer_model import NeutronSpectrometerModel
from src.mission_specific.pragyaan.subsystems.pragyaan_obc_metrics_model import PragyaanObcMetricsModel
from src.mission_specific.pragyaan.subsystems.pragyaan_power_model import PragyaanPowerModel
from src.mission_specific.pragyaan.subsystems.pragyaan_thermal_model import PragyaanThermalModel
from src.subsystems.device import CommonDevice, Device, HealthState, PowerState
from src.subsystems.robot_enums import GoNogoState, ObcState, SolarPanelState
from src.subsystems.robot_subsystems_handler import RobotSubsystemsHandler

logger = logging.getLogger(__name__)


class PragyaanSubsystemsHandler(RobotSubsystemsHandler):
    # Defaults Sun position (only used in case Sun prim path is not set or invalid)
    SUN_DISTANCE = 1000.0  # m
    SUN_AZYMUTH_DEG = 65.0
    SUN_ELEVATION_DEG = 2.0
    SUN_POSITION = (
        -SUN_DISTANCE * math.sin(math.pi * SUN_AZYMUTH_DEG / 180.0),
        SUN_DISTANCE * math.cos(math.pi * SUN_AZYMUTH_DEG / 180.0),
        SUN_DISTANCE * math.sin(math.pi * SUN_ELEVATION_DEG / 180.0),
    )
    # Default lander position in the world frame (only used in case no valid prim path is provided)
    LANDER_POSITION = (0.0, 0.0, 0.0)

    # for setting up the Pragyaan-specific PowerModel:
    BATTERY_CAPACITY_WH = 60.0  # Watt-hours
    SOLAR_PANEL_MAX_POWER = 30.0  # Watts
    MOTOR_COUNT = 6
    MOTOR_POWER_W = 10.0

    def __init__(self, pos_relative_to_prim):
        thermal_model = PragyaanThermalModel()
        obc_metrics_model = PragyaanObcMetricsModel()
        power_model = PragyaanPowerModel()
        super().__init__(
            thermal_model=thermal_model,
            obc_metrics_model=obc_metrics_model,
            power_model=power_model,
            solar_panel_state=SolarPanelState.STOWED,
        )
        self._setup_devices()
        self._setup_power_model()
        self.LANDER_PATH = pos_relative_to_prim
        self._sun_prim_path = None
        self._sun_direction = np.asarray(self.SUN_POSITION) / np.linalg.norm(self.SUN_POSITION)
        self._sun_default_warned = False
        self._neutron_spectrometer = NeutronSpectrometerModel()

        # handle reporting of the rover position relative to the lander. If no prim path provided or path is invalid, default to reporting global position
        if prim_utils.is_prim_valid(self.LANDER_PATH):
            lander_pos, _ = xform_utils.get_world_pose(self.LANDER_PATH, device="cpu")
            self._lander_pos = lander_pos.numpy()
        else:
            if pos_relative_to_prim == "":
                logger.warning(
                    "[PragyaanSubsystemsHandler] no lander prim path provided. Defaulting to LANDER_POSITION %s.",
                    self.LANDER_POSITION,
                )
            else:
                logger.warning(
                    "[PragyaanSubsystemsHandler] lander prim path '%s' not found in the world. "
                    "Defaulting to LANDER_POSITION %s.",
                    self.LANDER_PATH,
                    self.LANDER_POSITION,
                )
            self._lander_pos = self.LANDER_POSITION

    def reset_state(self) -> None:
        """Restore the onboard models and devices to their startup state."""
        self._thermal_model = PragyaanThermalModel()
        self._obc_metrics_model = PragyaanObcMetricsModel()
        self._power_model = PragyaanPowerModel()
        self._neutron_spectrometer = NeutronSpectrometerModel()
        self._obc_state = ObcState.IDLE
        self._go_nogo_state = GoNogoState.NOGO
        self._solar_panel_state = SolarPanelState.STOWED
        self._setup_devices()
        self._setup_power_model()

    def set_sun_prim_path(self, sun_prim_path: str):
        # should be called from within the instance of SimulationManager after setting the EnvironmentManager and spawning the robot
        self._sun_prim_path = sun_prim_path
        self._sun_default_warned = False

    def _setup_devices(self):
        # Pragyaan and workshop-specific values for the subsystem devices
        self._devices[CommonDevice.OBC] = Device(CommonDevice.OBC, current_draw=(0.0, 7.5), power_state=PowerState.ON)
        self._devices[CommonDevice.MOTOR_CONTROLLER] = Device(
            CommonDevice.MOTOR_CONTROLLER, current_draw=(0.0, 2.0), power_state=PowerState.OFF
        )
        self._devices[CommonDevice.NEUTRON_SPECTROMETER] = Device(
            CommonDevice.NEUTRON_SPECTROMETER, current_draw=(0.0, 9.0), power_state=PowerState.OFF
        )
        self._devices[CommonDevice.APXS] = Device(
            CommonDevice.APXS, current_draw=(0.0, 9.0), power_state=PowerState.OFF
        )
        self._devices[CommonDevice.CAMERA] = Device(
            CommonDevice.CAMERA, current_draw=(0.0, 5.0), power_state=PowerState.OFF
        )
        self._devices[CommonDevice.RADIO] = Device(
            CommonDevice.RADIO, current_draw=(0.0, 5.0), power_state=PowerState.ON
        )
        self._devices[CommonDevice.EPS] = Device(CommonDevice.EPS, current_draw=(0.0, 1.0), power_state=PowerState.ON)

    def _setup_power_model(self):
        self._power_model.initialize(
            battery_capacity_wh=self.BATTERY_CAPACITY_WH,
            battery_charge_wh=self.BATTERY_CAPACITY_WH,
            motor_count=self.MOTOR_COUNT,
            motor_power_w=self.MOTOR_POWER_W,
            devices=self._devices,
            solar_panel_max_power=self.SOLAR_PANEL_MAX_POWER,
            solar_panel_state=self._solar_panel_state,
        )

    def _update_sun_direction(self):
        if self._sun_prim_path is not None and prim_utils.is_prim_valid(self._sun_prim_path):
            _, quat_wxyz = xform_utils.get_world_pose(self._sun_prim_path, device="cpu")
            w, x, y, z = quat_wxyz.numpy()
            self._sun_direction = Rotation.from_quat([x, y, z, w]).apply([-1.0, 0.0, 0.0])  # fixed coordinates
        elif not self._sun_default_warned:
            # sun direction keeps its previous value (SUN_POSITION if no valid sun prim was ever read)
            logger.warning(
                "[PragyaanSubsystemsHandler] sun prim path '%s' is not set or invalid. Using default sun direction %s.",
                self._sun_prim_path,
                np.round(self._sun_direction, 3).tolist(),
            )
            self._sun_default_warned = True

    @staticmethod
    def _update_sun_direction_before(func):
        def wrapper(self, *args, **kwargs):
            self._update_sun_direction()
            return func(self, *args, **kwargs)

        return wrapper

    def get_obc_model_outputs(self):
        self._obc_metrics_model.set_inputs(self._obc_state)
        self._obc_metrics_model.compute(dt=0.0)  # obc model is stateless; dt is unused
        return self._obc_metrics_model.get_outputs()

    def get_radio_model_outputs(self, robot_position):
        self._radio_model.set_inputs(robot_position, self._lander_pos)
        self._radio_model.compute(dt=0.0)  # radio model is stateless; dt is unused
        return self._radio_model.get_outputs()

    @_update_sun_direction_before
    def get_thermal_model_outputs(self, robot_yaw_deg, interval_s):
        self._thermal_model.set_inputs(self._sun_direction, robot_yaw_deg)
        self._thermal_model.compute(interval_s)
        return self._thermal_model.get_outputs()

    @_update_sun_direction_before
    def get_power_model_outputs(self, robot_yaw_deg, interval_s, obc_state):
        # device states are reflected between the handler and power model, as they use the same dict
        self._power_model.set_inputs(
            rover_yaw_deg=robot_yaw_deg,
            is_in_motor_state=(obc_state == ObcState.MOTOR),
            solar_panel_state=self._solar_panel_state,
            sun_direction=self._sun_direction,
        )
        self._power_model.compute(interval_s)
        return self._power_model.get_outputs()

    def get_lander_position(self):
        return self._lander_pos

    def set_battery_perc(self, battery_perc):
        # NOTE specific to workshop use case
        capacity = self._power_model._battery_capacity_wh
        new_charge = battery_perc / 100 * capacity
        self._power_model._battery_charge_wh = new_charge

    def get_neutron_count(self):
        # NOTE specific to workshop use case
        return self._neutron_spectrometer.get_next_count()

    def set_is_near_water(self, is_near):
        # NOTE specific to workshop use case
        self._neutron_spectrometer.is_near_water = is_near

    def set_device_health_state(self, device_name: str, state: HealthState):
        # NOTE specific to workshop use case
        if device_name not in self._devices:
            print("Invalid electronics naming: ", device_name)
            return

        self._devices[device_name].set_health_state(state)
