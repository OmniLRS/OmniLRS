__author__ = "Amaan Javed"
__maintainer__ = "Louis Burtz"
__email__ = "ljburtz@jaops.com"

import math

from src.configurations.robot_camera_confs import cameras_of_type
from src.robots.robot import Robot
from src.subsystems.device import CommonDevice, PowerState
from src.tmtc import camera_naming
from src.tmtc.intervals_handler import camera_streaming_interval


class HuskyTransmitter:
    """
    Transmitter for the Husky UGV.

    Collects telemetry data from the simulation and forwards it to Yamcs via
    the transmit_func callback provided by YamcsTMTC.

    Covers: pose, GO/NOGO, IMU, OBC metrics & state, radio RSSI, thermal, power,
    wheel encoder angles, and the streaming state of each rgba camera.
    """

    def __init__(
        self,
        transmit_func,
        intervals_handler,
        robot,
        robot_RG,
        robot_name: str,
        parameters_conf: dict,
        camera_handler,
    ):
        self._transmit = transmit_func
        self._robot: Robot = robot
        self._camera_handler = camera_handler
        self._intervals_handler = intervals_handler
        self._parameters_conf = parameters_conf
        self._robot_RG = robot_RG
        self._robot_name = robot_name

    # ------------------------------------------------------------------
    # Telemetry transmit methods
    # ------------------------------------------------------------------

    def transmit_pose_of_base_link(self):
        position, orientation = self._robot_RG.get_pose_of_base_link()
        base_station_pos = self._robot.subsystems.get_base_station_position()
        position = position - base_station_pos
        position = position.tolist()
        orientation = orientation.tolist()
        pose = {
            "position": {"x": position[0], "y": position[1], "z": position[2]},
            "orientation": {
                "w": orientation[0],
                "x": orientation[1],
                "y": orientation[2],
                "z": orientation[3],
            },
        }
        self._transmit(self._parameters_conf["pose_of_base_link"], pose)

    def transmit_go_nogo(self):
        go_nogo_state = self._robot.subsystems.get_go_nogo_state().value
        self._transmit(self._parameters_conf["go_nogo"], go_nogo_state)

    def transmit_imu_readings(self):
        imu_accelerometer, imu_gyroscope, orientation = self._robot.get_imu_readings()
        self._transmit(self._parameters_conf["imu_accelerometer"], imu_accelerometer)
        self._transmit(self._parameters_conf["imu_gyroscope"], imu_gyroscope)
        self._transmit(self._parameters_conf["imu_orientation"], orientation)

    def transmit_obc_state(self):
        obc_state = self._robot.subsystems.get_obc_state()
        self._transmit(self._parameters_conf["obc_state"], obc_state.value)

    def transmit_obc_metrics(self):
        obc_metrics = self._robot.subsystems.get_obc_model_outputs()
        self._transmit(self._parameters_conf["obc_cpu_usage"], int(obc_metrics["cpu_usage"]))
        self._transmit(self._parameters_conf["obc_ram_usage"], int(obc_metrics["ram_usage"]))
        self._transmit(self._parameters_conf["obc_disk_usage"], int(obc_metrics["disk_usage"]))
        self._transmit(self._parameters_conf["obc_uptime"], obc_metrics["uptime"])

    def transmit_radio_signal_info(self):
        robot_position, _ = self._robot_RG.get_pose_of_base_link()
        radio_status = self._robot.subsystems.get_radio_model_outputs(robot_position)
        self._transmit(
            self._parameters_conf["rssi"],
            int(radio_status["rssi"]),
        )

    def transmit_thermal_info(self, interval_s):
        _, _, imu_orientation = self._robot.get_imu_readings()
        robot_yaw_deg = math.degrees(imu_orientation["yaw"])
        temperatures = self._robot.subsystems.get_thermal_model_outputs(robot_yaw_deg, interval_s)
        self._transmit(self._parameters_conf["temperature_front"], temperatures["+X"])
        self._transmit(self._parameters_conf["temperature_back"], temperatures["-X"])
        self._transmit(self._parameters_conf["temperature_left"], temperatures["+Y"])
        self._transmit(self._parameters_conf["temperature_right"], temperatures["-Y"])
        self._transmit(self._parameters_conf["temperature_top"], temperatures["+Z"])
        self._transmit(self._parameters_conf["temperature_bottom"], temperatures["-Z"])

    def transmit_power_info(self, interval_s):
        _, _, imu_orientation = self._robot.get_imu_readings()
        robot_yaw_deg = math.degrees(imu_orientation["yaw"])
        obc_state = self._robot.subsystems.get_obc_state()
        power_status = self._robot.subsystems.get_power_model_outputs(robot_yaw_deg, interval_s, obc_state)
        self._transmit(self._parameters_conf["battery_charge"], int(power_status["battery_percentage_measured"]))
        self._transmit(self._parameters_conf["battery_voltage"], power_status["battery_voltage_measured"])
        self._transmit(self._parameters_conf["total_current_out"], power_status["total_current_out_measured"])
        self._transmit(
            self._parameters_conf["current_draw_obc"], power_status["device_currents_measured"][CommonDevice.OBC]
        )
        self._transmit(
            self._parameters_conf["current_draw_motor_controller"],
            power_status["device_currents_measured"][CommonDevice.MOTOR_CONTROLLER],
        )
        self._transmit(
            self._parameters_conf["current_draw_camera"], power_status["device_currents_measured"][CommonDevice.CAMERA]
        )
        self._transmit(
            self._parameters_conf["current_draw_radio"], power_status["device_currents_measured"][CommonDevice.RADIO]
        )
        self._transmit(
            self._parameters_conf["current_draw_eps"], power_status["device_currents_measured"][CommonDevice.EPS]
        )
        self._transmit(self._parameters_conf["motor_current"], power_status["motor_currents_measured"])

    def transmit_wheels_joint_angles(self):
        angles = self._robot.get_wheels_joint_angles()
        if not angles:  # articulation telemetry not ready yet (startup, restart): nothing measured to send
            return
        self._transform_joint_angles(angles)
        self._transmit(self._parameters_conf["motor_encoder"], angles)

    def _transform_joint_angles(self, angles):
        for i in range(len(angles)):
            modulo = angles[i] % (2 * math.pi)
            angles[i] = int(modulo * (1024.0 / (2 * math.pi)))

    # Per-camera streaming telemetry, under camera_naming.streaming_param(camera, field) with the fields of
    # enums.STREAMING_FIELDS (state): keep them in step.

    def transmit_camera_streaming_state(self):
        for camera_name in cameras_of_type(self._robot.cameras, "rgba"):
            is_streaming = self._intervals_handler.does_exist(camera_streaming_interval(camera_name))
            state = PowerState.ON if is_streaming else PowerState.OFF
            self._transmit(camera_naming.streaming_param(camera_name, field="state"), state)
