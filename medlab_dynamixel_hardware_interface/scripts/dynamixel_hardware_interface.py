#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor

from sensor_msgs.msg import JointState
from std_msgs.msg import String
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from std_srvs.srv import SetBool

from ament_index_python.packages import get_package_share_directory
from pathlib import Path

from medlab_dynamixel_hardware_interface.utils.dxl_bus import (
    DxlStatusError,
    SerialDxlBus,
    XArmDxlBus,
    decode_hardware_error,
)
from medlab_dynamixel_hardware_interface.utils.motor_models import (
    MotorModelDatabase,
    OPERATING_MODES,
)
from medlab_dynamixel_hardware_interface.srv import SetMotorCurrentLimit
from medlab_dynamixel_hardware_interface.srv import SetMotorOperatingMode
from medlab_dynamixel_hardware_interface.srv import SetMotorTorqueEnable
from medlab_dynamixel_hardware_interface.srv import SetMotorZero
import json
import math
import os
import threading
import time
import yaml
import tempfile

class DynamixelHardwareInterface(Node):

    def __init__(self):
        super().__init__("dynamixels")
        self.commanded_positions = {}
        self.calibration_mode = False
        self._cmd_lock = threading.Lock()
        self._pending_commands = {}
        self._last_written_raw = {}
        self._last_written_pv = {}
        self._staged_pv_updates = {}
        self._stop_event = threading.Event()
        self._wake_event = threading.Event()
        self._last_cmd_rx_time = 0.0
        self._bus_thread = None
        self.loadParameters()
        self.setupHardware()
        self.loadZeroOffsets()
        self.setupIO()

        self.get_logger().info("Dynamixel hardware interface started")
    
    def loadParameters(self):
        self.declare_parameter("transport", "serial")
        self.declare_parameter("xarm_ns", "/arm_0/xarm7")
        self.declare_parameter("use_503_port", True)
        self.declare_parameter("rs485_timeout_ms", 200)
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 1000000)
        self.declare_parameter("feedback_rate", 50.0)
        self.declare_parameter("position_deadband_ticks", 0)
        self.declare_parameter("motor_names", ["motor_1"])
        self.declare_parameter("motor_ids", [1])
        self.declare_parameter("current_scales", [1.0])
        self.declare_parameter("goal_currents_ma", [-1.0])
        self.declare_parameter("operating_modes", ["position"])
        self.declare_parameter("zero_offsets_path", "")
        self.declare_parameter("profile_velocity_scale", 1.05)
        self.declare_parameter("keep_torque_on_exit", False)

        self.transport = str(self.get_parameter("transport").value)
        self.xarm_ns = str(self.get_parameter("xarm_ns").value)
        self.use_503_port = bool(self.get_parameter("use_503_port").value)
        self.rs485_timeout_ms = int(self.get_parameter("rs485_timeout_ms").value)
        self.port_name = self.get_parameter("port").value
        self.baudrate = self.get_parameter("baudrate").value
        self.feedback_rate = float(self.get_parameter("feedback_rate").value)
        self.position_deadband_ticks = int(
            self.get_parameter("position_deadband_ticks").value
        )
        self.motor_names = list(self.get_parameter("motor_names").value)
        self.motor_ids = list(self.get_parameter("motor_ids").value)
        self.current_scales = list(self.get_parameter("current_scales").value)
        self.goal_currents_ma = [float(x) for x in self.get_parameter("goal_currents_ma").value]
        self.operating_modes = list(self.get_parameter("operating_modes").value)
        
        if not self.motor_names or not (
            len(self.motor_names)
            == len(self.motor_ids)
            == len(self.current_scales)
            == len(self.operating_modes)
        ):
            raise ValueError("Motor configuration arrays must have equal nonzero lengths")

        if len(set(self.motor_names)) != len(self.motor_names):
            raise ValueError("Motor names must be unique")

        if len(set(self.motor_ids)) != len(self.motor_ids):
            raise ValueError("Motor IDs must be unique")

        if self.feedback_rate < 0:
            raise ValueError("Feedback rate must be non-negative (0 = unlimited)")

        if self.position_deadband_ticks < 0:
            raise ValueError("position_deadband_ticks must be non-negative")

        if any(scale <= 0 for scale in self.current_scales):
            raise ValueError("Current scales must be positive")

        if len(self.goal_currents_ma) == 1 and self.goal_currents_ma[0] < 0:
            self.goal_currents_ma = [-1.0] * len(self.motor_names)
        elif len(self.goal_currents_ma) != len(self.motor_names):
            raise ValueError("goal_currents_ma must match motor_names length (or be [-1.0])")

        for mode in self.operating_modes:
            if mode not in OPERATING_MODES:
                raise ValueError(f"Unsupported operating mode: {mode}")
        
        if self.transport not in ("serial", "xarm_ros2"):
            raise ValueError(f"Unsupported transport: {self.transport}")

        self.zero_offsets_path = os.path.expanduser(
            self.get_parameter("zero_offsets_path").value
        )
        self.profile_velocity_scale = float(
            self.get_parameter("profile_velocity_scale").value
        )
        if self.profile_velocity_scale <= 0.0:
            raise ValueError("profile_velocity_scale must be positive")
        self.keep_torque_on_exit = bool(
            self.get_parameter("keep_torque_on_exit").value
        )
        
    def setupHardware(self):
        models_dir = Path(
            get_package_share_directory("medlab_dynamixel_hardware_interface")
        ) / "models"

        self.database = MotorModelDatabase(models_dir)
        self.motors = []
        self._latest_feedback = {}
        self._reported_hw_errors = {}

        if self.transport == "xarm_ros2":
            self.bus = XArmDxlBus(
                xarm_ns=self.xarm_ns,
                baudrate=self.baudrate,
                timeout_ms=self.rs485_timeout_ms,
                use_503_port=self.use_503_port,
            )
        else:
            self.bus = SerialDxlBus(
                port_name=self.port_name,
                baudrate=self.baudrate,
            )

        group_read_items = []
        try:
            self.bus.open()

            for name, dxl_id, current_scale, goal_ma, mode_name in zip(
                self.motor_names,
                self.motor_ids,
                self.current_scales,
                self.goal_currents_ma,
                self.operating_modes,
            ):
                try:
                    model_number = self.bus.ping(dxl_id)
                except RuntimeError as exc:
                    if isinstance(exc, DxlStatusError) and (exc.error_byte & 0x80):
                        addr, detail = self._read_hw_error_detail(dxl_id)
                        self.get_logger().warn(
                            f"Motor {dxl_id} ({name}) has latched hardware error "
                            f"({exc}, reg {addr}: {detail}); rebooting..."
                        )
                        self.bus.reboot(dxl_id)
                        time.sleep(0.35)
                        model_number = self.bus.ping(dxl_id)
                    elif "0x80" in str(exc) or "Hardware error" in str(exc):
                        self.get_logger().warn(
                            f"Motor {dxl_id} ({name}) has latched hardware error ({exc}); rebooting..."
                        )
                        self.bus.reboot(dxl_id)
                        time.sleep(0.35)
                        model_number = self.bus.ping(dxl_id)
                    else:
                        raise
                model = self.database.get_model(model_number)

                mode_name = self.configure_operating_mode(dxl_id, model, mode_name)
                self.configure_profile_mode(name, dxl_id, model, mode_name)
                hw_limit_ma, sw_limit_ma = self.configure_current_limits(
                    name, dxl_id, model, mode_name, goal_ma
                )

                try:
                    model.get_register("Present Current")
                    effort_register = "Present Current"
                except KeyError:
                    model.get_register("Present Load")
                    effort_register = "Present Load"

                registers = [
                    model.get_register(key)
                    for key in ("Present Position", "Present Velocity", effort_register)
                ]

                start = min(reg.address for reg in registers)
                end = max(reg.address + reg.size for reg in registers)
                group_read_items.append((dxl_id, start, end - start))

                torque_reg = model.get_register("Torque Enable")
                torque_enabled = bool(int.from_bytes(
                    self.bus.read_bytes(dxl_id, torque_reg.address, torque_reg.size),
                    "little",
                    signed=False,
                ))

                self.motors.append({
                    "name": name,
                    "id": dxl_id,
                    "model": model,
                    "mode": mode_name,
                    "current_scale": float(current_scale),
                    "hw_limit_ma": hw_limit_ma,
                    "sw_limit_ma": sw_limit_ma,
                    "effort_register": effort_register,
                    "read_start": start,
                    "torque_enabled": torque_enabled,
                })

                self.get_logger().info(
                    f"Connected {name}: ID={dxl_id}, model={model.model_file.stem}"
                )

            self.bus.configure_group_read(group_read_items)
            self._sync_priority_reads()

        except Exception:
            self.close_bus()
            raise
        
    def setupIO(self):
        self.command_sub = self.create_subscription(
            JointState,
            "~/joint_commands",
            self.jointCommandCallback,
            10,
        )
        
        self.calib_sub = self.create_subscription(
            JointState,
            "~/joint_calib_commands",
            self.jointCalibCallback,
            10
        )
            
        self.joint_state_pub = self.create_publisher(
            JointState, "~/joint_states", 10
        )
        self.current_state_pub = self.create_publisher(
            String, "~/current_states", 10
        )
        self.current_joint_state_pub = self.create_publisher(
            JointState, "~/currents_ma", 10
        )

        self._bus_thread = threading.Thread(
            target=self._bus_loop,
            name="dxl_bus_loop",
            daemon=True,
        )
        self._bus_thread.start()
        
        self.torque_service = self.create_service(
            SetMotorTorqueEnable,
            "~/set_motor_torque_enable",
            self.setMotorTorqueEnableCallback,
        )
        
        self.zero_service = self.create_service(
            SetMotorZero,
            "~/set_motor_zero",
            self.setMotorZeroCallback
        )
        
        self.calibration_service = self.create_service(
            SetBool,
            "~/set_calibration_mode",
            self.setCalibrationModeCallback
        )

        self.mode_service = self.create_service(
            SetMotorOperatingMode,
            "~/set_motor_operating_mode",
            self.setMotorOperatingModeCallback,
        )

        self.current_limit_service = self.create_service(
            SetMotorCurrentLimit,
            "~/set_motor_current_limit",
            self.setMotorCurrentLimitCallback,
        )

    
    def _queue_motor_positions(self, msg):
        if not msg.name or (not msg.position and not msg.velocity):
            self.get_logger().error("Invalid JointState command dimensions")
            return
        if msg.position and len(msg.position) != len(msg.name):
            self.get_logger().error("Invalid JointState position dimensions")
            return
        if msg.velocity and len(msg.velocity) != len(msg.name):
            self.get_logger().error("Invalid JointState velocity dimensions")
            return

        if len(msg.name) != len(set(msg.name)):
            self.get_logger().error("Duplicate motor names in command")
            return

        with self._cmd_lock:
            for i, name in enumerate(msg.name):
                pos = msg.position[i] if i < len(msg.position) else None
                vel = msg.velocity[i] if i < len(msg.velocity) else None
                self._pending_commands[name] = (pos, vel)
            self._last_cmd_rx_time = time.monotonic()
            self._wake_event.set()

    def _build_dirty_write_commands(self, pending):
        """Convert pending {name: (rad, rad/s)} targets into bus write tuples for changed motors only."""
        motor_map = {motor["name"]: motor for motor in self.motors}
        commands = []
        written_raw_updates = {}
        self._staged_pv_updates = {}

        for name, target in pending.items():
            if name not in motor_map:
                self.get_logger().error(f"Unknown motor: {name}")
                return None, {}

            motor = motor_map[name]
            position, velocity = target
            model = motor["model"]

            if motor["mode"] == "velocity":
                if velocity is None or not math.isfinite(velocity):
                    self.get_logger().error(f"{name}: non-finite velocity command")
                    return None, {}
                reg = model.get_register("Goal Velocity")
                unit = model.get_unit("Goal Velocity")
                raw = round((velocity - unit.offset) / unit.scale)
                deadband = 0
            elif motor["mode"] in (
                "position", "extended_position", "current_based_position"
            ):
                if position is None or not math.isfinite(position):
                    self.get_logger().error(f"{name}: non-finite position command")
                    return None, {}
                reg = model.get_register("Goal Position")
                unit = model.get_unit("Goal Position")
                absolute_position = position + self.zero_offsets[name]
                raw = round((absolute_position - unit.offset) / unit.scale)
                deadband = self.position_deadband_ticks
                if not self._check_register_range(name, reg, unit, raw):
                    return None, {}

                last_raw = self._last_written_raw.get(name)
                if last_raw is not None and abs(raw - last_raw) <= deadband:
                    continue

                pos_bytes = list(
                    int(raw).to_bytes(reg.size, byteorder="little", signed=unit.signed)
                )
                pv_cmd = self._build_profile_position_write(
                    motor, reg, pos_bytes, velocity
                )
                if pv_cmd is not None:
                    commands.append(pv_cmd)
                else:
                    commands.append((motor["id"], reg.address, reg.size, pos_bytes))
                written_raw_updates[name] = raw
                continue
            else:
                self.get_logger().error(
                    f"{name}: operating mode '{motor['mode']}' does not support commands"
                )
                return None, {}

            if not self._check_register_range(name, reg, unit, raw):
                return None, {}

            last_raw = self._last_written_raw.get(name)
            if last_raw is not None and abs(raw - last_raw) <= deadband:
                continue

            data = list(
                int(raw).to_bytes(
                    reg.size,
                    byteorder="little",
                    signed=unit.signed,
                )
            )
            commands.append((motor["id"], reg.address, reg.size, data))
            written_raw_updates[name] = raw

        return commands, written_raw_updates

    @staticmethod
    def _check_register_range(name, reg, unit, raw):
        bits = reg.size * 8
        if unit.signed:
            lower = -(1 << (bits - 1))
            upper = (1 << (bits - 1)) - 1
        else:
            lower = 0
            upper = (1 << bits) - 1
        return lower <= raw <= upper

    def _build_profile_position_write(self, motor, pos_reg, pos_bytes, velocity):
        """Pack Profile Velocity + Goal Position as one contiguous write when velocity is given."""
        if velocity is None or not math.isfinite(velocity):
            return None
        model = motor["model"]
        if "Profile Velocity" not in model.registers:
            return None
        pv_reg = model.get_register("Profile Velocity")
        if pv_reg.address + pv_reg.size != pos_reg.address or pv_reg.size != 4:
            return None

        # 0 in Dynamixel firmware means unlimited/max speed, so clamp non-zero moves >= 1.
        if abs(velocity) <= 1e-6:
            raw_pv = 0
        else:
            try:
                pv_unit = model.get_unit("Profile Velocity")
            except KeyError:
                pv_unit = model.get_unit("Goal Velocity")
            raw_pv = max(
                1,
                min(32767, round((abs(velocity) * self.profile_velocity_scale) / pv_unit.scale)),
            )
        if getattr(self, "_last_written_pv", None) is not None:
            if self._last_written_pv.get(motor["name"]) == raw_pv:
                return None
            if getattr(self, "_staged_pv_updates", None) is not None:
                self._staged_pv_updates[motor["name"]] = raw_pv

        pv_bytes = list(int(raw_pv).to_bytes(pv_reg.size, byteorder="little", signed=False))
        return (motor["id"], pv_reg.address, pv_reg.size + pos_reg.size, pv_bytes + pos_bytes)

    def _sync_priority_reads(self):
        if hasattr(self.bus, "set_priority_read_ids"):
            priority_ids = [m["id"] for m in self.motors if m["mode"] == "velocity"]
            self.bus.set_priority_read_ids(priority_ids)

    def _pop_pending_write_commands(self):
        with self._cmd_lock:
            self._wake_event.clear()
            if not self._pending_commands:
                return [], {}
            pending = dict(self._pending_commands)
            self._pending_commands.clear()
        return self._build_dirty_write_commands(pending)

    def _hw_error_register_address(self, dxl_id: int) -> int:
        for motor in getattr(self, "motors", ()):
            if motor["id"] == dxl_id:
                try:
                    return motor["model"].get_register("Hardware Error Status").address
                except KeyError:
                    break
        return 70

    def _read_hw_error_detail(self, dxl_id: int):
        addr = self._hw_error_register_address(dxl_id)
        try:
            status_byte = self.bus.read_hardware_error(dxl_id, address=addr)
            return addr, decode_hardware_error(status_byte)
        except Exception as read_exc:
            return addr, f"unreadable ({read_exc})"

    def _format_bus_error(self, exc: Exception) -> str:
        """Annotate a 0x80 Dynamixel status error with the decoded Hardware Error Status (reg 70)."""
        if isinstance(exc, DxlStatusError) and (exc.error_byte & 0x80):
            dxl_id = exc.dxl_id
            cache = getattr(self, "_reported_hw_errors", None)
            cached = cache.get(dxl_id) if cache is not None else None
            if cached is None:
                addr, detail = self._read_hw_error_detail(dxl_id)
                if cache is not None and not detail.startswith("unreadable"):
                    cache[dxl_id] = (addr, detail)
            else:
                addr, detail = cached
            motor_name = next(
                (m["name"] for m in getattr(self, "motors", ()) if m["id"] == dxl_id),
                None,
            )
            name_part = f" ({motor_name})" if motor_name else ""
            return f"{exc}{name_part} [Hardware Error Status reg {addr}: {detail}]"
        return str(exc)

    def _flush_pending_writes(self):
        commands, written_raw_updates = self._pop_pending_write_commands()
        if not commands:
            return

        try:
            self.bus.group_write(commands)
            self._last_written_raw.update(written_raw_updates)
            self._last_written_pv.update(self._staged_pv_updates)
            self._staged_pv_updates.clear()
        except Exception as exc:
            self._staged_pv_updates.clear()
            self.get_logger().error(f"Position command failed: {self._format_bus_error(exc)}")

    def _bus_loop(self):
        period = (1.0 / self.feedback_rate) if self.feedback_rate > 0 else 0.0
        can_combine = hasattr(self.bus, "group_write_and_read")
        while not self._stop_event.is_set() and rclpy.ok():
            cycle_start = time.monotonic()
            # Ensure all motors populate _latest_feedback before the first joint_states publish.
            if len(self._latest_feedback) < len(self.motors) and hasattr(self.bus, "single_reads"):
                try:
                    frames = self.bus.group_read(read_all=True)
                    self.read_feedback(frames=frames)
                except Exception as exc:
                    if self._stop_event.is_set() or not rclpy.ok():
                        break
                    self.get_logger().error(f"Initial feedback read failed: {self._format_bus_error(exc)}")
            elif can_combine:
                commands, written_raw_updates = self._pop_pending_write_commands()
                if commands:
                    try:
                        frames = self.bus.group_write_and_read(commands)
                        self._last_written_raw.update(written_raw_updates)
                        self._last_written_pv.update(self._staged_pv_updates)
                        self._staged_pv_updates.clear()
                        self.read_feedback(frames=frames)
                    except Exception as exc:
                        self._staged_pv_updates.clear()
                        if self._stop_event.is_set() or not rclpy.ok():
                            break
                        self.get_logger().error(f"Feedback/command cycle failed: {self._format_bus_error(exc)}")
                else:
                    try:
                        self.read_feedback()
                    except Exception as exc:
                        if self._stop_event.is_set() or not rclpy.ok():
                            break
                        self.get_logger().error(f"Feedback read failed: {self._format_bus_error(exc)}")
            else:
                try:
                    self.read_feedback()
                except Exception as exc:
                    if self._stop_event.is_set() or not rclpy.ok():
                        break
                    self.get_logger().error(f"Feedback read failed: {self._format_bus_error(exc)}")
                if self._stop_event.is_set() or not rclpy.ok():
                    break
                self._flush_pending_writes()
            if self._stop_event.is_set() or not rclpy.ok():
                break
            if period > 0.0:
                now = time.monotonic()
                grace = 0.003 if (now - self._last_cmd_rx_time) < 0.05 else 0.0
                remaining = period + grace - (now - cycle_start)
                if remaining > 0.0:
                    self._wake_event.wait(remaining)

    def jointCommandCallback(self, msg):
        # Always store the latest normal motor targets
        self.commanded_positions.update(zip(msg.name, msg.position))

        if not self.calibration_mode:
            self._queue_motor_positions(msg)

    def jointCalibCallback(self, msg):
        if self.calibration_mode:
            self._queue_motor_positions(msg)
    
    def setMotorTorqueEnableCallback(self, request, response):
        motor_map = {motor["name"]: motor for motor in self.motors}

        # Validate all requested motors before making changes
        if not request.names:
            response.success = False
            response.message = "No motor names provided"
            return response

        if len(request.names) != len(set(request.names)):
            response.success = False
            response.message = "Duplicate motor names provided"
            return response

        invalid_names = [
            name for name in request.names if name not in motor_map
        ]

        if invalid_names:
            response.success = False
            response.message = f"Unknown motors: {invalid_names}"
            return response

        succeeded = []
        failed = []

        for name in request.names:
            motor = motor_map[name]
            reg = motor["model"].get_register("Torque Enable")

            try:
                self.bus.write_bytes(
                    motor["id"],
                    reg.address,
                    [1 if request.enable else 0],
                )
                motor["torque_enabled"] = bool(request.enable)
                with self._cmd_lock:
                    self._last_written_raw.pop(name, None)
                    self._last_written_pv.pop(name, None)
                    if not request.enable:
                        self._pending_commands.pop(name, None)
                succeeded.append(name)

            except Exception as exc:
                failed.append(f"{name}: {self._format_bus_error(exc)}")

        action = "enabled" if request.enable else "disabled"

        response.success = len(failed) == 0
        response.message = (
            f"Torque {action}: {succeeded}. "
            f"Failures: {failed}"
        )

        if rclpy.ok():
            if response.success:
                self.get_logger().info(response.message)
            else:
                self.get_logger().error(response.message)

        return response

    def setMotorOperatingModeCallback(self, request, response):
        motor_map = {motor["name"]: motor for motor in self.motors}

        if not request.names or len(request.names) != len(request.modes):
            response.success = False
            response.message = "names and modes must be non-empty and the same length"
            return response

        if len(request.names) != len(set(request.names)):
            response.success = False
            response.message = "Duplicate motor names provided"
            return response

        invalid_names = [n for n in request.names if n not in motor_map]
        if invalid_names:
            response.success = False
            response.message = f"Unknown motors: {invalid_names}"
            return response

        invalid_modes = [m for m in request.modes if m not in OPERATING_MODES]
        if invalid_modes:
            response.success = False
            response.message = f"Unknown operating modes: {invalid_modes}"
            return response

        succeeded = []
        failed = []
        for name, mode_name in zip(request.names, request.modes):
            motor = motor_map[name]
            try:
                applied = self.configure_operating_mode(motor["id"], motor["model"], mode_name)
                motor["mode"] = applied
                self.configure_profile_mode(name, motor["id"], motor["model"], applied)
                self._sync_priority_reads()
                with self._cmd_lock:
                    self._last_written_raw.pop(name, None)
                    self._last_written_pv.pop(name, None)
                    self._pending_commands.pop(name, None)
                torque_reg = motor["model"].get_register("Torque Enable")
                if request.reenable_torque:
                    self.bus.write_bytes(motor["id"], torque_reg.address, [1])
                    motor["torque_enabled"] = True
                else:
                    motor["torque_enabled"] = bool(int.from_bytes(
                        self.bus.read_bytes(motor["id"], torque_reg.address, torque_reg.size),
                        "little",
                        signed=False,
                    ))
                succeeded.append(f"{name}={applied}")
            except Exception as exc:
                failed.append(f"{name}: {self._format_bus_error(exc)}")

        response.success = len(failed) == 0
        response.message = f"Operating mode set: {succeeded}. Failures: {failed}"
        if rclpy.ok():
            if response.success:
                self.get_logger().info(response.message)
            else:
                self.get_logger().error(response.message)
        return response

    def setMotorCurrentLimitCallback(self, request, response):
        motor_map = {motor["name"]: motor for motor in self.motors}

        if not request.names or len(request.names) != len(request.current_limits_ma):
            response.success = False
            response.message = "names and current_limits_ma must be non-empty and the same length"
            return response

        if len(request.names) != len(set(request.names)):
            response.success = False
            response.message = "Duplicate motor names provided"
            return response

        invalid_names = [n for n in request.names if n not in motor_map]
        if invalid_names:
            response.success = False
            response.message = f"Unknown motors: {invalid_names}"
            return response

        succeeded = []
        failed = []
        for name, requested_ma in zip(request.names, request.current_limits_ma):
            motor = motor_map[name]
            model = motor["model"]
            if not math.isfinite(requested_ma):
                failed.append(f"{name}: non-finite current limit")
                continue
            if "Goal Current" not in model.registers:
                failed.append(f"{name}: motor model has no Goal Current register")
                continue
            if motor["mode"] not in ("current_based_position", "current"):
                failed.append(
                    f"{name}: mode '{motor['mode']}' ignores Goal Current "
                    "(requires current_based_position or current)"
                )
                continue

            hw_limit_ma = float(motor["hw_limit_ma"])
            if requested_ma <= 0.0:
                target_ma = hw_limit_ma
            else:
                target_ma = min(float(requested_ma), hw_limit_ma)
            raw_goal = max(1, int(round(target_ma)))

            try:
                goal_reg = model.get_register("Goal Current")
                data = list(raw_goal.to_bytes(goal_reg.size, byteorder="little", signed=False))
                self.bus.write_bytes(motor["id"], goal_reg.address, data)
                motor["sw_limit_ma"] = float(raw_goal)
                note = " (clamped to HW limit)" if requested_ma > hw_limit_ma else ""
                succeeded.append(f"{name}={raw_goal} mA{note}")
            except Exception as exc:
                failed.append(f"{name}: {self._format_bus_error(exc)}")

        response.success = len(failed) == 0
        response.message = (
            f"Current limit set: {succeeded}."
            + (f" Failures: {failed}" if failed else "")
        )
        if rclpy.ok():
            if response.success:
                self.get_logger().info(response.message)
            else:
                self.get_logger().error(response.message)
        return response

    def setMotorZeroCallback(self, request, response):
        motor = next(
            (m for m in self.motors if m["name"] == request.name),
            None
        )

        if motor is None:
            response.success = False
            response.message = f"Unknown motor: {request.name}"
            return response

        if request.name not in self.commanded_positions:
            response.success = False
            response.message = f"No commanded target for {request.name}"
            return response

        try:
            # Read current absolute motor position
            reg = motor["model"].get_register("Present Position")

            raw_bytes = self.bus.read_bytes(motor["id"], reg.address, reg.size)
            raw = int.from_bytes(raw_bytes, "little", signed=False)

            raw = self.signed(raw, reg.size * 8)
            position = motor["model"].convert("Present Position", raw)

            # Align current position with latest commanded target
            target = self.commanded_positions[request.name]
            new_offset = position - target

            old_offset = self.zero_offsets[request.name]
            self.zero_offsets[request.name] = new_offset

            try:
                self.saveZeroOffsets()
            except Exception:
                self.zero_offsets[request.name] = old_offset
                raise

            with self._cmd_lock:
                self._last_written_raw.pop(request.name, None)

            response.success = True
            response.message = (
                f"{request.name}: reference set to {target:.4f} rad "
                f"(offset: {new_offset:.4f} rad)"
            )

            self.get_logger().info(response.message)

        except Exception as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().error(response.message)

        return response
    
    def setCalibrationModeCallback(self, request, response):
        self.calibration_mode = request.data
        with self._cmd_lock:
            self._pending_commands.clear()
            self._last_written_raw.clear()
            self._last_written_pv.clear()

        response.success = True
        response.message = (
            "Calibration mode enabled"
            if self.calibration_mode
            else "Calibration mode disabled"
        )

        self.get_logger().info(response.message)
        return response
    
    def configure_operating_mode(self, dxl_id, model, mode_name):
        if mode_name == "current_based_position" and "Goal Current" not in model.registers:
            self.get_logger().warn(
                f"Motor {dxl_id} ({model.model_file.stem}): does not support "
                f"'current_based_position'; falling back to 'extended_position'"
            )
            mode_name = "extended_position"

        mode_reg = model.get_register("Operating Mode")
        torque_reg = model.get_register("Torque Enable")

        requested_mode = OPERATING_MODES[mode_name]

        current_mode = int.from_bytes(
            self.bus.read_bytes(dxl_id, mode_reg.address, mode_reg.size),
            "little",
            signed=False,
        )

        if current_mode == requested_mode:
            self.get_logger().info(
                f"Motor {dxl_id}: operating mode already {mode_name}"
            )
            return mode_name

        self.get_logger().info(
            f"Motor {dxl_id}: changing operating mode "
            f"{current_mode} -> {requested_mode} ({mode_name})"
        )

        # Torque must be disabled before changing operating mode.
        self.bus.write_bytes(dxl_id, torque_reg.address, [0])
        self.bus.write_bytes(dxl_id, mode_reg.address, [requested_mode])

        actual_mode = int.from_bytes(
            self.bus.read_bytes(dxl_id, mode_reg.address, mode_reg.size),
            "little",
            signed=False,
        )

        if actual_mode != requested_mode:
            raise RuntimeError(
                f"Motor {dxl_id}: failed to set operating mode "
                f"to {mode_name}"
            )

        self.get_logger().info(
            f"Motor {dxl_id}: operating mode set to {mode_name}; "
            "torque remains disabled"
        )
        return mode_name

    def configure_profile_mode(self, name, dxl_id, model, mode_name):
        """Ensure Drive Mode uses velocity-based profile (bit 2 = 0) for position-family modes."""
        is_pos_mode = mode_name in ("position", "extended_position", "current_based_position")
        if not is_pos_mode or "Drive Mode" not in model.registers:
            return

        dm_reg = model.get_register("Drive Mode")
        cur_dm = int.from_bytes(
            self.bus.read_bytes(dxl_id, dm_reg.address, dm_reg.size),
            "little",
            signed=False,
        )
        if cur_dm & 0x04:
            new_dm = cur_dm & ~0x04
            torque_reg = model.get_register("Torque Enable")
            was_enabled = int.from_bytes(
                self.bus.read_bytes(dxl_id, torque_reg.address, torque_reg.size),
                "little",
                signed=False,
            )
            if was_enabled:
                self.bus.write_bytes(dxl_id, torque_reg.address, [0])
            self.bus.write_bytes(dxl_id, dm_reg.address, [new_dm])
            if was_enabled:
                self.bus.write_bytes(dxl_id, torque_reg.address, [1])
            self.get_logger().info(
                f"{name} (ID={dxl_id}): Drive Mode 0x{cur_dm:02X} -> 0x{new_dm:02X}"
            )

    def configure_current_limits(self, name, dxl_id, model, mode_name, goal_ma):
        """Read hardware Current Limit and optionally write Goal Current (firmware software limit)."""
        try:
            limit_reg = model.get_register("Current Limit")
            hw_limit_ma = float(int.from_bytes(
                self.bus.read_bytes(dxl_id, limit_reg.address, limit_reg.size),
                "little",
                signed=False,
            ))
        except KeyError:
            hw_limit_ma = float(model.type_info.get("stall_current_ma", 1400.0))
            if goal_ma > 0:
                self.get_logger().warn(
                    f"{name} (ID={dxl_id}): model has no Current Limit / Goal Current register; "
                    f"using stall rating {hw_limit_ma:.0f} mA"
                )
            return hw_limit_ma, hw_limit_ma

        sw_limit_ma = hw_limit_ma
        if goal_ma > 0:
            clamped_ma = min(float(goal_ma), hw_limit_ma)
            if clamped_ma < float(goal_ma):
                self.get_logger().warn(
                    f"{name} (ID={dxl_id}): goal_current_ma {goal_ma:.0f} exceeds "
                    f"Current Limit {hw_limit_ma:.0f} mA; clamping to {clamped_ma:.0f} mA"
                )
            if mode_name in ("current_based_position", "current"):
                try:
                    goal_reg = model.get_register("Goal Current")
                    raw_goal = max(1, int(round(clamped_ma)))
                    data = list(raw_goal.to_bytes(goal_reg.size, byteorder="little", signed=False))
                    self.bus.write_bytes(dxl_id, goal_reg.address, data)
                    sw_limit_ma = float(raw_goal)
                    self.get_logger().info(
                        f"{name} (ID={dxl_id}): Goal Current={sw_limit_ma:.0f} mA "
                        f"(HW Current Limit={hw_limit_ma:.0f} mA)"
                    )
                except KeyError:
                    self.get_logger().warn(
                        f"{name} (ID={dxl_id}): no Goal Current register; using HW limit {hw_limit_ma:.0f} mA"
                    )
            else:
                self.get_logger().warn(
                    f"{name} (ID={dxl_id}): mode '{mode_name}' ignores Goal Current in firmware; "
                    f"use 'current_based_position' to enforce {clamped_ma:.0f} mA"
                )
        return hw_limit_ma, sw_limit_ma

    def read_register(self, motor, name):
        reg = motor["model"].get_register(name)
        dxl_id = motor["id"]
        payload = self._latest_feedback.get(dxl_id)
        if payload is None:
            raise RuntimeError(f"{motor['name']}: {name} unavailable")

        offset = reg.address - motor["read_start"]
        if offset < 0 or offset + reg.size > len(payload):
            raise RuntimeError(f"{motor['name']}: {name} out of range")

        return int.from_bytes(payload[offset : offset + reg.size], "little", signed=False)
    
    def loadZeroOffsets(self):
        self.zero_offsets = {name: 0.0 for name in self.motor_names}

        if not self.zero_offsets_path:
            return

        if not os.path.isfile(self.zero_offsets_path):
            self.get_logger().warn("Zero offsets file not found. Using zero offsets.")
            return

        with open(self.zero_offsets_path, "r") as f:
            data = yaml.safe_load(f) or {}

        offsets = data.get("zero_offsets", {})

        for name in self.motor_names:
            if name in offsets:
                value = float(offsets[name])

                if not math.isfinite(value):
                    raise ValueError(f"Invalid zero offset for {name}")

                self.zero_offsets[name] = value

        self.get_logger().info(f"Loaded motor zero offsets from {self.zero_offsets_path}")
    
    def saveZeroOffsets(self):
        if not self.zero_offsets_path:
            raise RuntimeError("zero_offsets_path is not configured")

        directory = os.path.dirname(os.path.abspath(self.zero_offsets_path))
        os.makedirs(directory, exist_ok=True)

        temp_path = None

        try:
            with tempfile.NamedTemporaryFile(
                mode="w",
                dir=directory,
                suffix=".yaml",
                delete=False
            ) as f:
                temp_path = f.name
                yaml.safe_dump({"zero_offsets": self.zero_offsets}, f)
                f.flush()
                os.fsync(f.fileno())

            os.replace(temp_path, self.zero_offsets_path)

        finally:
            if temp_path and os.path.exists(temp_path):
                os.unlink(temp_path)
                
    @staticmethod
    def signed(raw, bits):
        mask = (1 << bits) - 1
        raw &= mask
        sign = 1 << (bits - 1)
        return raw - (1 << bits) if raw & sign else raw

    def read_feedback(self, frames=None):
        try:
            if frames is None:
                frames = self.bus.group_read()
            self._latest_feedback.update(frames)
            cache = getattr(self, "_reported_hw_errors", None)
            if cache:
                for dxl_id in frames:
                    cache.pop(dxl_id, None)
            if len(self._latest_feedback) < len(self.motors):
                return

            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            cur_names = []
            cur_ma_list = []
            sw_limits = []
            hw_limits = []
            torque_enabled_list = []
            goal_current_supported_list = []

            for motor in self.motors:
                if motor["id"] not in self._latest_feedback:
                    continue
                model = motor["model"]

                raw_position = self.read_register(motor, "Present Position")
                raw_velocity = self.read_register(motor, "Present Velocity")
                raw_effort = self.read_register(motor, motor["effort_register"])

                position_reg = model.get_register("Present Position")

                raw_position = self.signed(
                    raw_position, position_reg.size * 8
                )

                absolute_position = model.convert("Present Position", raw_position)
                position = absolute_position - self.zero_offsets[motor["name"]]
                velocity = model.convert("Present Velocity", raw_velocity)

                effort_reg = model.get_register(motor["effort_register"])
                raw_effort_signed = self.signed(
                    raw_effort, effort_reg.size * 8
                )

                if motor["effort_register"] == "Present Current":
                    current_ma = float(raw_effort_signed) * motor["current_scale"]
                    torque_nm = model.convert("Present Current", raw_effort_signed) * motor["current_scale"]
                else:
                    # Present Load is in 0.1% of max load (-1000..+1000)
                    load_frac = float(raw_effort_signed) / 1000.0
                    stall_torque_nm = float(model.type_info.get("stall_torque_nm", 1.6))
                    stall_current_ma = float(model.type_info.get("stall_current_ma", 1400.0))
                    torque_nm = load_frac * stall_torque_nm
                    current_ma = load_frac * stall_current_ma

                msg.name.append(motor["name"])
                msg.position.append(position)
                msg.velocity.append(velocity)
                msg.effort.append(torque_nm)

                cur_names.append(motor["name"])
                cur_ma_list.append(round(current_ma, 1))
                sw_limits.append(round(motor["sw_limit_ma"], 1))
                hw_limits.append(round(motor["hw_limit_ma"], 1))
                torque_enabled_list.append(bool(motor.get("torque_enabled", False)))
                goal_current_supported_list.append(
                    "Goal Current" in model.registers
                    and motor["mode"] in ("current_based_position", "current")
                )

            self.joint_state_pub.publish(msg)
            if cur_names:
                cur_msg = String()
                cur_msg.data = json.dumps(
                    {
                        "names": cur_names,
                        "current_ma": cur_ma_list,
                        "sw_limit_ma": sw_limits,
                        "hw_limit_ma": hw_limits,
                        "torque_enabled": torque_enabled_list,
                        "goal_current_supported": goal_current_supported_list,
                    },
                    separators=(",", ":"),
                )
                self.current_state_pub.publish(cur_msg)

                cur_js_msg = JointState()
                cur_js_msg.header.stamp = msg.header.stamp
                cur_js_msg.name = list(cur_names)
                cur_js_msg.effort = list(cur_ma_list)
                self.current_joint_state_pub.publish(cur_js_msg)

        except RuntimeError as exc:
            self.get_logger().error(f"Feedback read failed: {self._format_bus_error(exc)}")

    def close_bus(self):
        self._stop_event.set()
        self._wake_event.set()
        if getattr(self, "_bus_thread", None) is not None and self._bus_thread.is_alive():
            self._bus_thread.join(timeout=1.0)
            self._bus_thread = None

        # Disable torque on all connected motors (XArmDxlBus uses its own private
        # rclpy context so this still works after SIGINT shuts down the global context).
        if getattr(self, "bus", None) is not None:
            if not getattr(self, "keep_torque_on_exit", False):
                for motor in self.motors:
                    try:
                        reg = motor["model"].get_register("Torque Enable")
                        self.bus.write_bytes(motor["id"], reg.address, [0])
                        motor["torque_enabled"] = False
                        if rclpy.ok():
                            self.get_logger().info(f"Torque disabled: {motor['name']}")
                    except Exception as exc:
                        if rclpy.ok():
                            self.get_logger().error(
                                f"Failed to disable torque on {motor['name']}: {exc}"
                            )
                        if isinstance(exc, TimeoutError) or "not available" in str(exc):
                            break
            elif rclpy.ok():
                self.get_logger().info(
                    "keep_torque_on_exit is true; leaving Dynamixel torque enabled"
                )
            self.bus.close()
            self.bus = None

    def destroy_node(self):
        self.close_bus()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor()

    try:
        node = DynamixelHardwareInterface()
        executor.add_node(node)
        executor.spin()

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        executor.shutdown()

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.try_shutdown()

if __name__ == "__main__":
    main()
