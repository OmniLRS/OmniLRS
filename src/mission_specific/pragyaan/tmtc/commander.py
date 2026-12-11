__author__ = "Aleksa Stanivuk"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

from functools import partial
from math import hypot, isfinite

from scipy.spatial.transform import Rotation

from src.configurations.robot_camera_confs import cameras_of_type
from src.mission_specific.pragyaan.tmtc.camera_handler import PragyaanCameraHandler
from src.mission_specific.pragyaan.tmtc.enums import PragyaanYamcsArguments
from src.mission_specific.pragyaan.tmtc.payload_handler import PayloadHandler
from src.mission_specific.pragyaan.tmtc.transmitter import PragyaanTransmitter
from src.subsystems.device import CommonDevice, HealthState, PowerState
from src.subsystems.robot_enums import GoNogoState, ObcState, SolarPanelState
from src.tmtc.intervals_handler import IntervalName, camera_streaming_interval


class PragyaanCommander:
    """
    Implementation of commander for the Pragyaan rover.
    Functions as a reference implementation for the implementation of other rover commanders.

    Commander contains methods specific to the Pragyaan rover.
    Functions implemented here are mapped to their commands in PragyaanController.command_handlers().

    This class encodes the logic behind the execution of the received commands specific to the Pragyaan rover.
        For example, in case of receiving command for high res camera capture, the commander checks if the camera is powered on, and only then executes the command by calling the appropriate function in the camera handler.
    """

    # TODO for v4: find the optimal place to store the angle values (potentially will refactor robot)
    SOLAR_PANEL_ANGLE_DEPLOYED = 0
    SOLAR_PANEL_ANGLE_STOWED = -80
    # The solar panel state changes only once the measured angle is this close (deg) to the deployed or stowed angle.
    SOLAR_PANEL_ANGLE_TOLERANCE = 10
    # Teleport destinations closer than this to the lander origin (m) are refused. The Vikram lander alone reaches
    # 3.45 m from its origin; adding about half the rover's diagonal gives 4 m.
    TELEPORT_LANDER_KEEP_OUT = 4.0

    def __init__(
        self,
        robot,
        intervals,
        payload_handler,
        camera_handler,
        transmitter,
        drive_handler,
        obc_handler,
        intervals_handler,
    ):
        self._robot = robot
        self._intervals = intervals
        self._payload_handler: PayloadHandler = payload_handler
        self._camera_handler: PragyaanCameraHandler = camera_handler
        self._transmitter: PragyaanTransmitter = transmitter
        self._drive_handler = drive_handler
        self._obc_handler = obc_handler
        self._intervals_handler = intervals_handler

    def snap_apxs(self):
        power_state = self._robot.subsystems.get_device_power_state(CommonDevice.APXS)
        self._payload_handler.snap_apxs(power_state)

    # Teleport and demo reset edit the articulation, the stage and the onboard models: PragyaanController queues them
    # for the simulation loop, which runs them between physics steps with the environment controller.

    def teleport_rover(self, environment, x: float, y: float) -> None:
        """Move the rover to (x, y) m from the lander, along the world axes, at the spawn height above the terrain,
        upright with its current heading, and stop it: the drive is cancelled and every velocity is zero.
        (0, 0) restores the spawn pose; any other destination within TELEPORT_LANDER_KEEP_OUT of the lander is refused."""
        destination = (x, y)
        if not all(isfinite(value) for value in destination):
            raise ValueError("Teleport coordinates must be finite")
        if destination != (0.0, 0.0) and hypot(x, y) < self.TELEPORT_LANDER_KEEP_OUT:
            raise ValueError(
                f"Teleport destination {destination} is within {self.TELEPORT_LANDER_KEEP_OUT} m of the lander"
            )

        self._drive_handler.stop_robot()
        if destination == (0.0, 0.0):
            self._robot.reset()
        else:
            # Yamcs reports position relative to the lander, with the world axes.
            lander_x, lander_y, _ = self._robot.subsystems.get_lander_position()
            world_xy = (lander_x + x, lander_y + y)
            # Same clearance above the terrain as the spawn (pose.height_above_terrain_override when it is set).
            spawn = self._robot.reset_position
            clearance = spawn[2] - environment.get_terrain_height((spawn[0], spawn[1]))
            world_position = [*world_xy, environment.get_terrain_height(world_xy) + clearance]
            # Keep the heading (yaw about the world z axis) and drop roll and pitch, so the rover lands on its wheels.
            _, orientation = self._robot.get_pose()
            yaw = Rotation.from_quat(orientation).as_euler("ZYX")[0]
            self._robot.teleport(world_position, Rotation.from_euler("z", yaw).as_quat())
        self._robot.control.zero_joint_velocities()
        self._robot.control.apply_pending()

    def reset_demo(self, environment) -> None:
        """Restore the startup state of the rover, its onboard models and camera logic, and return the stellar engine
        (sun and earth) to its start date, keeping the session and its Yamcs history."""
        # Scene: spawn pose and joints with the solar panel stowed, drive stopped.
        self._robot.reset_physics(solar_panel_angle_deg=self.SOLAR_PANEL_ANGLE_STOWED)
        self._drive_handler.stop_robot()
        self._robot.control.apply_pending()
        if hasattr(environment, "reset_stellar_engine"):
            environment.reset_stellar_engine()

        # Onboard models and camera codecs. The whole reset runs on the simulation thread, like the telemetry intervals
        # (IntervalsHandler), so no interval reads them while they are replaced.
        for camera_name in cameras_of_type(self._robot.cameras, "rgba"):
            self.set_activity_of_camera_streaming(camera_name, PragyaanYamcsArguments.STOP.value)
        self.set_activity_of_neutron_streaming(PowerState.OFF)
        self._robot.subsystems.reset_state()
        self._camera_handler.reset_compression()
        self._camera_handler.transmit_no_data_images(include_monitoring=False)
        self._payload_handler.snap_apxs(no_data=True)

    def inject_fault(self):
        self._robot.subsystems.set_device_health_state(CommonDevice.MOTOR_CONTROLLER, HealthState.FAULT)
        self._drive_handler.stop_robot()

    def handle_battery_perc_change(self, battery_percentage: int):
        self._robot.subsystems.set_battery_perc(battery_percentage)

    def handle_lander_camera_capture(self):
        self._camera_handler.transmit_lander_camera_view()

    # Camera commands: YamcsTMTC only calls them with a camera_name of the command's camera type
    # (commands_handler.check_camera_argument)

    def handle_high_res_capture(self, camera_name: str):
        if self._robot.subsystems.get_device_power_state(CommonDevice.CAMERA) == PowerState.ON:
            self._camera_handler.transmit_camera_view(camera_name, kind="oncommand")
            self._obc_handler.set_obc_state(ObcState.CAMERA, 10)

    def handle_depth_capture(self, camera_name: str):
        if self._robot.subsystems.get_device_power_state(CommonDevice.CAMERA) == PowerState.ON:
            self._camera_handler.transmit_camera_view(camera_name, kind="depth")
            self._obc_handler.set_obc_state(ObcState.CAMERA, 10)

    def handle_solar_panel(self, command: str):
        if self._robot.subsystems.get_go_nogo_state() == GoNogoState.NOGO:
            return

        # Only the angle is commanded; update_solar_panel_state() reports the state once the panel gets there.
        if command == PragyaanYamcsArguments.DEPLOY.value:
            self._robot.set_solar_panel_angle(self.SOLAR_PANEL_ANGLE_DEPLOYED)
        elif command == PragyaanYamcsArguments.STOW.value:
            self._robot.set_solar_panel_angle(self.SOLAR_PANEL_ANGLE_STOWED)
        else:
            print("Command for solar panel is unknown:", command)
            return

    def update_solar_panel_state(self):
        """
        Set the solar panel state from the measured joint angle: DEPLOYED or STOWED once the panel is within
        SOLAR_PANEL_ANGLE_TOLERANCE of that angle. In between (panel moving or blocked) the previous state is kept.
        """
        angle = self._robot.get_solar_panel_angle()
        if angle is None:
            return

        if abs(angle - self.SOLAR_PANEL_ANGLE_DEPLOYED) <= self.SOLAR_PANEL_ANGLE_TOLERANCE:
            self._robot.subsystems.set_solar_panel_state(SolarPanelState.DEPLOYED)
        elif abs(angle - self.SOLAR_PANEL_ANGLE_STOWED) <= self.SOLAR_PANEL_ANGLE_TOLERANCE:
            self._robot.subsystems.set_solar_panel_state(SolarPanelState.STOWED)

    def handle_electronics_on_off(self, electronics: str, new_state: PowerState):
        if new_state not in [PowerState.ON.value, PowerState.OFF.value]:
            print("New decision for PowerState of electronics is unknown:", new_state)
            return

        new_state = PowerState[new_state]
        self._robot.subsystems.set_device_power_state(electronics, new_state)

        if electronics == CommonDevice.CAMERA:
            action = PragyaanYamcsArguments.START if new_state == PowerState.ON else PragyaanYamcsArguments.STOP
            for camera_name in cameras_of_type(self._robot.cameras, "rgba"):
                self.set_activity_of_camera_streaming(camera_name, action.value)
        elif electronics == CommonDevice.NEUTRON_SPECTROMETER:
            self.set_activity_of_neutron_streaming(new_state)
            pass
        elif electronics == CommonDevice.MOTOR_CONTROLLER:
            if new_state == PowerState.OFF:
                self._drive_handler.stop_robot()
                # workshop use-case:
                # in case of a fault on Motor controller, the motor controller should be powered off and on
                # after that, the health state will again be nominal
                self._robot.subsystems.set_device_health_state(CommonDevice.MOTOR_CONTROLLER, HealthState.NOMINAL)
        elif electronics == CommonDevice.RADIO:
            # NOTE The rover would lose all communication capabilities if the radio is turned off.
            pass

    def handle_go_nogo(self, decision: str):
        if decision not in [GoNogoState.GO.name, GoNogoState.NOGO.name]:
            print("New decision for GO / NOGO is unknown:", decision)
            return

        decision = GoNogoState[decision]
        self._robot.subsystems.set_go_nogo_state(decision)

        if decision == GoNogoState.NOGO:
            self._drive_handler.stop_robot()

    def set_activity_of_camera_streaming(self, camera_name: str, action: str):
        interval_name = camera_streaming_interval(camera_name)
        if action == PragyaanYamcsArguments.STOP.value:
            self._intervals_handler.remove_interval(interval_name)
        elif action == PragyaanYamcsArguments.START.value:
            if not self._intervals_handler.does_exist(interval_name):
                self._intervals_handler.add_new_interval(
                    name=interval_name,
                    seconds=self._intervals["camera_streaming"],
                    is_repeating=True,
                    execute_immediately=False,
                    function=partial(self._camera_handler.transmit_camera_view, camera_name, kind="streaming"),
                )
        else:
            print("Unknown action:", action)

    def set_camera_streaming_params(
        self,
        camera_name: str,
        bitrate: int,
        crf: int,
        keyframe_interval: int,
        max_payload_size: int,
        bandwidth_window_seconds: float,
    ):
        # MDB arguments can not be null, so crf = -1 stands for None (bitrate mode)
        try:
            self._camera_handler.set_streaming_compression_params(
                camera_name,
                bitrate=bitrate,
                keyframe_interval=keyframe_interval,
                crf=None if crf < 0 else crf,
                max_payload_size=max_payload_size,
                bandwidth_window_seconds=bandwidth_window_seconds,
            )
        except ValueError as error:
            print("New camera streaming parameters are invalid:", error)

    def set_activity_of_neutron_streaming(self, power_state: PowerState):
        if power_state == PowerState.OFF:
            self._intervals_handler.remove_interval(IntervalName.NEUTRON_COUNT.value)
        elif power_state == PowerState.ON:
            if not self._intervals_handler.does_exist(IntervalName.NEUTRON_COUNT.value):
                self._intervals_handler.add_new_interval(
                    name=IntervalName.NEUTRON_COUNT.value,
                    seconds=self._intervals["neutron_count"],
                    is_repeating=True,
                    execute_immediately=False,
                    function=self._transmitter.transmit_neutroun_count,
                )

    def drive_straight(self, linear_velocity, distance):
        self._drive_handler.drive_robot_straight(linear_velocity, distance)

    def drive_turn(self, angular_velocity, angle):
        self._drive_handler.drive_robot_turn(angular_velocity, angle)

    def set_is_near_water(self, trigger_water_detection):
        self._robot.subsystems.set_is_near_water(trigger_water_detection)
