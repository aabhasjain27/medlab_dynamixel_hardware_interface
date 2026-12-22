"""Unit tests for contiguous Profile Velocity + Goal Position BulkWrite packing."""

import importlib.util
from pathlib import Path

from medlab_dynamixel_hardware_interface.utils.motor_models import MotorModelDatabase


def _load_hw_interface_cls():
    script_path = (
        Path(__file__).resolve().parents[1]
        / "medlab_dynamixel_hardware_interface"
        / "scripts"
        / "dynamixel_hardware_interface.py"
    )
    spec = importlib.util.spec_from_file_location("dynamixel_hardware_interface", script_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.DynamixelHardwareInterface


def _make_stub_node(scale: float = 1.05):
    cls = _load_hw_interface_cls()
    node = cls.__new__(cls)
    models_dir = Path(__file__).resolve().parents[1] / "models"
    db = MotorModelDatabase(models_dir)
    model = db.get_model(1210)  # xc330_t181
    node.motors = [
        {"name": "wrist_bending", "id": 5, "model": model, "mode": "current_based_position"}
    ]
    node.zero_offsets = {"wrist_bending": 0.0}
    node.position_deadband_ticks = 0
    node._last_written_raw = {}
    node.profile_velocity_scale = scale
    return node, model


def test_omitted_velocity_falls_back_to_4_byte_position_write():
    node, _ = _make_stub_node()
    cmds, updates = node._build_dirty_write_commands({"wrist_bending": (0.1, None)})
    assert len(cmds) == 1
    dxl_id, addr, size, data = cmds[0]
    assert (dxl_id, addr, size) == (5, 116, 4)
    assert len(data) == 4
    assert "wrist_bending" in updates


def test_velocity_profile_packs_8_bytes_and_guards_slow_nonzero():
    node, model = _make_stub_node(scale=1.05)

    # Normal speed -> 8-byte write at addr 112 (Profile Velocity + Goal Position)
    cmds, updates = node._build_dirty_write_commands({"wrist_bending": (0.2, 2.0)})
    assert len(cmds) == 1
    dxl_id, addr, size, data = cmds[0]
    assert (dxl_id, addr, size) == (5, 112, 8)
    pv_raw = int.from_bytes(bytes(data[:4]), "little", signed=False)
    gv_scale = model.get_unit("Goal Velocity").scale
    assert pv_raw == round((2.0 * 1.05) / gv_scale)
    node._last_written_raw.update(updates)

    # Very slow non-zero move (0.005 rad/s -> < 0.5 raw ticks) must clamp >= 1, never 0
    cmds, updates = node._build_dirty_write_commands({"wrist_bending": (0.205, 0.005)})
    assert len(cmds) == 1
    pv_raw = int.from_bytes(bytes(cmds[0][3][:4]), "little", signed=False)
    assert pv_raw == 1
    node._last_written_raw.update(updates)

    # Unchanged position -> skipped even if velocity is non-zero
    cmds, _ = node._build_dirty_write_commands({"wrist_bending": (0.205, 0.5)})
    assert cmds == []

    # Isolated step jump with velocity=0.0 -> Profile Velocity = 0 (max speed)
    cmds, _ = node._build_dirty_write_commands({"wrist_bending": (0.5, 0.0)})
    assert len(cmds) == 1
    pv_raw = int.from_bytes(bytes(cmds[0][3][:4]), "little", signed=False)
    assert pv_raw == 0


def test_close_bus_disables_torque_even_when_global_rclpy_is_down(monkeypatch):
    import threading
    cls = _load_hw_interface_cls()
    node = cls.__new__(cls)
    models_dir = Path(__file__).resolve().parents[1] / "models"
    model = MotorModelDatabase(models_dir).get_model(1210)
    node.motors = [
        {"name": "wrist_bending", "id": 5, "model": model, "mode": "current_based_position"},
        {"name": "tip_roll", "id": 4, "model": model, "mode": "current_based_position"},
    ]
    node.transport = "xarm_ros2"
    node._stop_event = threading.Event()
    node._wake_event = threading.Event()
    node._bus_thread = None

    writes = []
    closed = []

    class _FakeBus:
        def write_bytes(self, dxl_id, addr, data):
            writes.append((dxl_id, addr, list(data)))

        def close(self):
            closed.append(True)

    node.bus = _FakeBus()
    # Simulate post-SIGINT state where global rclpy.ok() is already False.
    monkeypatch.setattr("rclpy.ok", lambda: False)
    node.close_bus()

    assert writes == [(5, 64, [0]), (4, 64, [0])]
    assert closed == [True]
    assert node.bus is None


def test_close_bus_keeps_torque_when_requested(monkeypatch):
    import threading
    cls = _load_hw_interface_cls()
    node = cls.__new__(cls)
    models_dir = Path(__file__).resolve().parents[1] / "models"
    model = MotorModelDatabase(models_dir).get_model(1210)
    node.motors = [
        {"name": "wrist_bending", "id": 5, "model": model, "mode": "current_based_position"},
        {"name": "tip_roll", "id": 4, "model": model, "mode": "current_based_position"},
    ]
    node.transport = "xarm_ros2"
    node.keep_torque_on_exit = True
    node._stop_event = threading.Event()
    node._wake_event = threading.Event()
    node._bus_thread = None

    writes = []
    closed = []

    class _FakeBus:
        def write_bytes(self, dxl_id, addr, data):
            writes.append((dxl_id, addr, list(data)))

        def close(self):
            closed.append(True)

    node.bus = _FakeBus()
    monkeypatch.setattr("rclpy.ok", lambda: False)
    node.close_bus()

    assert writes == []
    assert closed == [True]
    assert node.bus is None


def test_format_bus_error_reads_and_caches_hw_error_reg_70():
    from medlab_dynamixel_hardware_interface.utils.dxl_bus import DxlStatusError

    node, _ = _make_stub_node()
    node.motors[0]["id"] = 1
    node.motors[0]["name"] = "rail_insertion"
    node._reported_hw_errors = {}

    reads = []

    class _FakeBus:
        def read_hardware_error(self, dxl_id, address=70):
            reads.append((dxl_id, address))
            return 0x20

    node.bus = _FakeBus()
    exc = DxlStatusError(1, 0x80)
    msg1 = node._format_bus_error(exc)
    msg2 = node._format_bus_error(exc)

    assert "Overload Error (0x20)" in msg1
    assert "rail_insertion" in msg1
    assert msg1 == msg2
    assert reads == [(1, 70)]


def test_read_feedback_publishes_currents_ma_joint_state():
    from types import SimpleNamespace

    node, model = _make_stub_node()
    # xc330_t181: Present Current (addr 126, 2B), Present Velocity (128, 4B), Present Position (132, 4B)
    node.motors = [{
        "name": "wrist_bending",
        "id": 5,
        "model": model,
        "mode": "current_based_position",
        "current_scale": 1.0,
        "hw_limit_ma": 1400.0,
        "sw_limit_ma": 1400.0,
        "effort_register": "Present Current",
        "read_start": 126,
        "torque_enabled": True,
    }]
    node.zero_offsets = {"wrist_bending": 0.0}
    node._latest_feedback = {}
    node._reported_hw_errors = {}

    class _FakeClock:
        def now(self):
            return SimpleNamespace(to_msg=lambda: SimpleNamespace(sec=1, nanosec=2))

    node.get_clock = lambda: _FakeClock()

    published = {"js": [], "str": [], "ma": []}
    node.joint_state_pub = SimpleNamespace(publish=lambda m: published["js"].append(m))
    node.current_state_pub = SimpleNamespace(publish=lambda m: published["str"].append(m))
    node.current_joint_state_pub = SimpleNamespace(publish=lambda m: published["ma"].append(m))

    # 250 mA current, 0 vel, 2048 pos
    payload = (
        int(250).to_bytes(2, "little", signed=True)
        + int(0).to_bytes(4, "little", signed=True)
        + int(2048).to_bytes(4, "little", signed=True)
    )
    node.read_feedback(frames={5: payload})

    assert len(published["ma"]) == 1
    ma_msg = published["ma"][0]
    assert ma_msg.name == ["wrist_bending"]
    assert ma_msg.effort == [250.0]
