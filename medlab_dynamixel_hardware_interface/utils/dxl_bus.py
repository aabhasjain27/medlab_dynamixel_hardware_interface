"""Transport abstractions for Dynamixel Protocol 2.0 (USB-serial and xArm RS-485)."""

import logging
import threading
from typing import Dict, List, Optional, Sequence, Tuple


class DxlStatusError(RuntimeError):
    """Raised when a Dynamixel Protocol 2.0 status packet carries a non-zero error byte."""

    def __init__(self, dxl_id: int, error_byte: int):
        self.dxl_id = int(dxl_id)
        self.error_byte = int(error_byte)
        super().__init__(f"Motor {self.dxl_id}: Dynamixel status error=0x{self.error_byte:02X}")


_HW_ERROR_BITS = (
    (0x01, "Input Voltage Error"),
    (0x04, "Overheating Error"),
    (0x08, "Motor Encoder Error"),
    (0x10, "Electrical Shock Error"),
    (0x20, "Overload Error"),
)


def decode_hardware_error(status_byte: int) -> str:
    """Decode a Dynamixel Protocol 2.0 Hardware Error Status register (addr 70) byte."""
    val = int(status_byte) & 0xFF
    if val == 0:
        return "None (0x00)"
    flags = [label for bit, label in _HW_ERROR_BITS if val & bit]
    known_mask = sum(bit for bit, _ in _HW_ERROR_BITS)
    unknown = val & ~known_mask
    if unknown:
        flags.append(f"Unknown(0x{unknown:02X})")
    return f"{', '.join(flags)} (0x{val:02X})"


def dxl_crc16(data: Sequence[int]) -> Tuple[int, int]:
    """Compute Dynamixel Protocol 2.0 CRC-16 (poly 0x8005, init 0x0000)."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x8005) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFF, (crc >> 8) & 0xFF


def build_read_packet(dxl_id: int, address: int, read_len: int) -> List[int]:
    """Build a Dynamixel Protocol 2.0 Read (0x02) instruction packet."""
    packet = [
        0xFF, 0xFF, 0xFD, 0x00,
        dxl_id,
        0x07, 0x00,
        0x02,
        address & 0xFF, (address >> 8) & 0xFF,
        read_len & 0xFF, (read_len >> 8) & 0xFF,
    ]
    crc_l, crc_h = dxl_crc16(packet)
    packet.extend([crc_l, crc_h])
    return packet



def build_reboot_packet(dxl_id: int) -> List[int]:
    """Build a Dynamixel Protocol 2.0 Reboot (0x08) instruction packet."""
    packet = [0xFF, 0xFF, 0xFD, 0x00, dxl_id, 0x03, 0x00, 0x08]
    crc_l, crc_h = dxl_crc16(packet)
    packet.extend([crc_l, crc_h])
    return packet



def stuff_protocol2_bytes(data: Sequence[int]) -> List[int]:
    """Apply Dynamixel Protocol 2.0 byte stuffing (FF FF FD -> FF FF FD FD)."""
    out: List[int] = []
    for byte in data:
        out.append(byte)
        if len(out) >= 3 and out[-3] == 0xFF and out[-2] == 0xFF and out[-1] == 0xFD:
            out.append(0xFD)
    return out


def unstuff_protocol2_bytes(data: Sequence[int]) -> bytes:
    """Remove Dynamixel Protocol 2.0 byte stuffing (FF FF FD FD -> FF FF FD)."""
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        if (
            i + 3 < n
            and data[i] == 0xFF
            and data[i + 1] == 0xFF
            and data[i + 2] == 0xFD
            and data[i + 3] == 0xFD
        ):
            out.extend((0xFF, 0xFF, 0xFD))
            i += 4
        else:
            out.append(data[i])
            i += 1
    return bytes(out)


def build_write_packet(dxl_id: int, address: int, data: Sequence[int]) -> List[int]:
    """Build a Dynamixel Protocol 2.0 Write (0x03) instruction packet."""
    body = stuff_protocol2_bytes([
        0x03,
        address & 0xFF, (address >> 8) & 0xFF,
        *data,
    ])
    length = len(body) + 2
    packet = [
        0xFF, 0xFF, 0xFD, 0x00,
        dxl_id,
        length & 0xFF, (length >> 8) & 0xFF,
        *body,
    ]
    crc_l, crc_h = dxl_crc16(packet)
    packet.extend([crc_l, crc_h])
    return packet



def build_sync_read_packet(ids: Sequence[int], address: int, size: int) -> List[int]:
    """Build a Dynamixel Protocol 2.0 Sync Read (0x82) instruction packet."""
    length = 7 + len(ids)
    packet = [
        0xFF, 0xFF, 0xFD, 0x00,
        0xFE,
        length & 0xFF, (length >> 8) & 0xFF,
        0x82,
        address & 0xFF, (address >> 8) & 0xFF,
        size & 0xFF, (size >> 8) & 0xFF,
        *ids,
    ]
    crc_l, crc_h = dxl_crc16(packet)
    packet.extend([crc_l, crc_h])
    return packet



def build_bulk_read_packet(items: Sequence[Tuple[int, int, int]]) -> List[int]:
    """Build a Dynamixel Protocol 2.0 Bulk Read (0x92) packet for [(id, addr, size), ...]."""
    params = []
    for dxl_id, address, size in items:
        params.extend([
            dxl_id,
            address & 0xFF, (address >> 8) & 0xFF,
            size & 0xFF, (size >> 8) & 0xFF,
        ])
    length = 1 + len(params) + 2
    packet = [
        0xFF, 0xFF, 0xFD, 0x00,
        0xFE,
        length & 0xFF, (length >> 8) & 0xFF,
        0x92,
        *params,
    ]
    crc_l, crc_h = dxl_crc16(packet)
    packet.extend([crc_l, crc_h])
    return packet


def build_bulk_write_packet(commands: Sequence[Tuple[int, int, int, Sequence[int]]]) -> List[int]:
    """Build a Dynamixel Protocol 2.0 Bulk Write (0x93) packet for [(id, addr, size, data), ...]."""
    params = []
    for dxl_id, address, size, data in commands:
        params.extend([
            dxl_id,
            address & 0xFF, (address >> 8) & 0xFF,
            size & 0xFF, (size >> 8) & 0xFF,
            *data,
        ])
    body = stuff_protocol2_bytes([0x93, *params])
    length = len(body) + 2
    packet = [
        0xFF, 0xFF, 0xFD, 0x00,
        0xFE,
        length & 0xFF, (length >> 8) & 0xFF,
        *body,
    ]
    crc_l, crc_h = dxl_crc16(packet)
    packet.extend([crc_l, crc_h])
    return packet



def parse_status_packets(raw: Sequence[int], allow_hw_alert: bool = False) -> Dict[int, bytes]:
    """Extract all valid CRC-checked Protocol 2.0 Status Packets from a byte buffer."""
    results: Dict[int, bytes] = {}
    i = 0
    n = len(raw)
    while i + 11 <= n:
        if raw[i] != 0xFF or raw[i + 1] != 0xFF or raw[i + 2] != 0xFD or raw[i + 3] != 0x00:
            i += 1
            continue
        dxl_id = raw[i + 4]
        pkt_len = raw[i + 5] | (raw[i + 6] << 8)
        total_len = 7 + pkt_len
        if pkt_len < 4 or i + total_len > n:
            break
        frame = raw[i : i + total_len]
        crc_l, crc_h = dxl_crc16(frame[:-2])
        if (crc_l, crc_h) != (frame[-2], frame[-1]):
            i += 1
            continue
        body = unstuff_protocol2_bytes(frame[7:-2])
        if len(body) < 2 or body[0] != 0x55:
            i += total_len
            continue
        err = body[1]
        if err != 0 and not (allow_hw_alert and (err & ~0x80) == 0):
            raise DxlStatusError(dxl_id, err)
        results[dxl_id] = body[2:]
        i += total_len
    return results


def _packet_span_and_unstuffed_len(data: bytes) -> Tuple[int, int]:
    """Return (wire_end, unstuffed_total_len) for contiguous Protocol 2.0 packets at data[0:]."""
    pos = 0
    unstuffed = 0
    n = len(data)
    while pos + 11 <= n and data[pos : pos + 4] == b"\xff\xff\xfd\x00":
        pkt_len = data[pos + 5] | (data[pos + 6] << 8)
        total_len = 7 + pkt_len
        if pkt_len < 4 or pos + total_len > n:
            break
        body_unstuffed = unstuff_protocol2_bytes(data[pos + 7 : pos + total_len - 2])
        unstuffed += 9 + len(body_unstuffed)
        pos += total_len
    return pos, unstuffed


class SerialDxlBus:
    """Dynamixel SDK transport over a local serial port (/dev/ttyUSB*)."""

    def __init__(self, port_name: str, baudrate: int):
        self.port_name = port_name
        self.baudrate = baudrate
        self.port = None
        self.packet = None
        self.bulk_read = None
        self.bulk_write = None
        self._group_items: List[Tuple[int, int, int]] = []
        self._lock = threading.Lock()

    def open(self) -> None:
        from dynamixel_sdk import GroupBulkRead, GroupBulkWrite, PacketHandler, PortHandler

        self.port = PortHandler(self.port_name)
        self.packet = PacketHandler(2.0)
        if not self.port.openPort():
            raise RuntimeError(f"Cannot open {self.port_name}")
        if not self.port.setBaudRate(self.baudrate):
            raise RuntimeError(f"Cannot set baudrate {self.baudrate}")
        self.bulk_read = GroupBulkRead(self.port, self.packet)
        self.bulk_write = GroupBulkWrite(self.port, self.packet)

    def _check_result(self, result: int, error: int = 0, dxl_id: Optional[int] = None) -> None:
        if result != 0:
            raise RuntimeError(self.packet.getTxRxResult(result))
        if error != 0:
            if dxl_id is not None:
                raise DxlStatusError(dxl_id, error)
            raise RuntimeError(self.packet.getRxPacketError(error))

    def ping(self, dxl_id: int) -> int:
        with self._lock:
            model_number, result, error = self.packet.ping(self.port, dxl_id)
            self._check_result(result, error, dxl_id=dxl_id)
            return int(model_number)

    def reboot(self, dxl_id: int) -> None:
        with self._lock:
            result, error = self.packet.reboot(self.port, dxl_id)
            self._check_result(result, error)

    def read_bytes(self, dxl_id: int, address: int, size: int) -> bytes:
        with self._lock:
            data, result, error = self.packet.readTxRx(self.port, dxl_id, address, size)
            self._check_result(result, error, dxl_id=dxl_id)
            return bytes(data)

    def read_hardware_error(self, dxl_id: int, address: int = 70) -> int:
        with self._lock:
            data, result, error = self.packet.readTxRx(self.port, dxl_id, address, 1)
            self._check_result(result, error & ~0x80, dxl_id=dxl_id)
            if not data:
                raise RuntimeError(f"Motor {dxl_id}: short read at addr {address}")
            return int(data[0])

    def write_bytes(self, dxl_id: int, address: int, data: Sequence[int]) -> None:
        with self._lock:
            result, error = self.packet.writeTxRx(self.port, dxl_id, address, len(data), list(data))
            self._check_result(result, error, dxl_id=dxl_id)

    def configure_group_read(self, items: List[Tuple[int, int, int]]) -> None:
        with self._lock:
            self.bulk_read.clearParam()
            self._group_items = list(items)
            for dxl_id, start, size in self._group_items:
                if not self.bulk_read.addParam(dxl_id, start, size):
                    raise RuntimeError(f"Cannot register motor {dxl_id} for bulk reading")

    def group_read(self) -> Dict[int, bytes]:
        with self._lock:
            result = self.bulk_read.txRxPacket()
            self._check_result(result)
            out: Dict[int, bytes] = {}
            for dxl_id, start, size in self._group_items:
                if not self.bulk_read.isAvailable(dxl_id, start, size):
                    raise RuntimeError(f"Motor {dxl_id}: bulk read data unavailable")
                # GroupBulkRead.getData only supports <=4B; read byte-by-byte from data_dict
                data_bytes = bytes(
                    self.bulk_read.data_dict[dxl_id][i] for i in range(size)
                )
                out[dxl_id] = data_bytes
            return out

    def group_write(self, commands: List[Tuple[int, int, int, List[int]]]) -> None:
        with self._lock:
            self.bulk_write.clearParam()
            try:
                for dxl_id, address, size, data in commands:
                    if not self.bulk_write.addParam(dxl_id, address, size, data):
                        raise RuntimeError(f"Failed to add motor {dxl_id} to bulk write")
                result = self.bulk_write.txPacket()
                self._check_result(result)
            finally:
                self.bulk_write.clearParam()

    def close(self) -> None:
        with self._lock:
            if self.bulk_read is not None:
                self.bulk_read.clearParam()
                self.bulk_read = None
            if self.bulk_write is not None:
                self.bulk_write.clearParam()
                self.bulk_write = None
            if self.port is not None and self.port.is_open:
                self.port.closePort()


class XArmDxlBus:
    """Dynamixel Protocol 2.0 transport via xarm_ros2 transparent RS-485 services."""

    RX_BUFFER_BYTES = 250   # see _send_raw

    ADDR_MODEL_NUMBER = 0
    ADDR_RETURN_DELAY = 9
    ADDR_TORQUE_ENABLE = 64
    ADDR_HARDWARE_ERROR_STATUS = 70

    def __init__(
        self,
        xarm_ns: str,
        baudrate: int,
        timeout_ms: int = 200,
        use_503_port: bool = True,
        single_reads: Optional[bool] = None,
    ):
        self.xarm_ns = "/" + xarm_ns.strip("/") if xarm_ns.strip("/") else ""
        self.baudrate = int(baudrate)
        self.timeout_ms = int(timeout_ms)
        self.use_503_port = bool(use_503_port)
        self.single_reads = (self.baudrate >= 1000000) if single_reads is None else bool(single_reads)

        self._lock = threading.Lock()
        self._context = None
        self._client_node = None
        self._executor = None
        self._spin_thread = None
        self._cli_baud = None
        self._cli_timeout = None
        self._cli_data = None
        self._GetSetModbusData = None
        self._SetInt32 = None
        self._SetModbusTimeout = None

        self._group_items: List[Tuple[int, int, int]] = []
        self._group_packet: List[int] = []
        self._group_ret_len: int = 0
        self._single_read_packets: List[Tuple[int, List[int], int]] = []
        self._rr_index: int = 0
        self._priority_ids: List[int] = []

    def open(self) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from xarm_msgs.srv import GetSetModbusData, SetInt32, SetModbusTimeout

        self._GetSetModbusData = GetSetModbusData
        self._SetInt32 = SetInt32
        self._SetModbusTimeout = SetModbusTimeout

        self._context = rclpy.Context()
        self._context.init()
        self._client_node = rclpy.create_node(
            f"_xarm_dxl_bus_{id(self)}", context=self._context
        )
        self._cli_baud = self._client_node.create_client(
            SetInt32, f"{self.xarm_ns}/set_tgpio_modbus_baudrate"
        )
        self._cli_timeout = self._client_node.create_client(
            SetModbusTimeout, f"{self.xarm_ns}/set_tgpio_modbus_timeout"
        )
        self._cli_data = self._client_node.create_client(
            GetSetModbusData, f"{self.xarm_ns}/getset_tgpio_modbus_data"
        )

        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._client_node)
        self._spin_thread = threading.Thread(target=self._spin_executor, daemon=True)
        self._spin_thread.start()

        for name, cli in (
            ("set_tgpio_modbus_baudrate", self._cli_baud),
            ("set_tgpio_modbus_timeout", self._cli_timeout),
            ("getset_tgpio_modbus_data", self._cli_data),
        ):
            if not cli.wait_for_service(timeout_sec=15.0):
                raise RuntimeError(
                    f"Service {self.xarm_ns}/{name} not available. "
                    "Ensure xarm_driver is running with RS-485 services enabled."
                )

        req_b = SetInt32.Request()
        req_b.data = self.baudrate
        res_b = self._call_service(self._cli_baud, req_b)
        if res_b.ret != 0:
            raise RuntimeError(f"set_tgpio_modbus_baudrate failed: ret={res_b.ret}")

        req_t = SetModbusTimeout.Request()
        req_t.timeout = self.timeout_ms
        req_t.is_transparent_transmission = True
        res_t = self._call_service(self._cli_timeout, req_t)
        if res_t.ret != 0:
            raise RuntimeError(f"set_tgpio_modbus_timeout failed: ret={res_t.ret}")

    def _spin_executor(self) -> None:
        from rclpy.executors import ExternalShutdownException
        from rclpy._rclpy_pybind11 import RCLError

        try:
            if self._executor is not None:
                self._executor.spin()
        except ExternalShutdownException:
            pass
        except RCLError:
            # Benign shutdown race when rcl_shutdown() invalidates the context mid-wait.
            if self._context is not None and self._context.ok():
                raise

    def _call_service(self, client, req, timeout_sec: float = 2.0):
        if self._context is None or not self._context.ok():
            raise RuntimeError("xArm RS-485 context is shutting down")
        if not client.service_is_ready():
            raise RuntimeError("xArm RS-485 service is not available")
        done = threading.Event()
        future = client.call_async(req)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout=timeout_sec):
            raise TimeoutError("xArm RS-485 service call timed out")
        return future.result()

    def _send_raw(self, packet: List[int], ret_len: int, allow_partial: bool = False) -> bytes:
        req = self._GetSetModbusData.Request()
        req.modbus_data = packet
        req.modbus_length = len(packet)
        # The xArm SDK sizes its receive buffer from ret_length but copies the whole RS-485
        # reply (it passes an unbounded limit), so a reply longer than ret_length (stale or
        # extra bytes after a missed ack) overflows the heap inside the xArm driver. Always
        # ask for a large buffer; parse_status_packets ignores the trailing padding.
        req.ret_length = max(ret_len, self.RX_BUFFER_BYTES)
        req.host_id = 9  # END RS-485
        req.is_transparent_transmission = True
        req.use_503_port = self.use_503_port

        res = self._call_service(self._cli_data, req)
        data = bytes(res.ret_data)
        if any(data[ret_len:]):
            wire_end, unstuffed_len = _packet_span_and_unstuffed_len(data)
            if unstuffed_len != ret_len or any(data[wire_end:]):
                logging.getLogger(__name__).warning(
                    "RS-485 reply longer than the expected %d bytes (extra bytes on the bus)", ret_len)
        if res.ret != 0:
            if allow_partial and res.ret == 23 and data:
                return data
            raise RuntimeError(f"getset_tgpio_modbus_data ret={res.ret} ({res.message})")
        return data

    def ping(self, dxl_id: int) -> int:
        with self._lock:
            raw = self._send_raw(build_read_packet(dxl_id, self.ADDR_MODEL_NUMBER, 2), ret_len=13)
            frames = parse_status_packets(raw)
            if dxl_id not in frames or len(frames[dxl_id]) < 2:
                raise RuntimeError(f"Motor {dxl_id}: no valid Model Number response")
            model_number = int.from_bytes(frames[dxl_id][0:2], "little")

            # Ensure Return Delay Time = 0 us so multi-motor SyncRead stays in one xArm RX frame
            delay_raw = self._send_raw(build_read_packet(dxl_id, self.ADDR_RETURN_DELAY, 1), ret_len=12)
            delay_frames = parse_status_packets(delay_raw)
            if dxl_id in delay_frames and delay_frames[dxl_id][0] != 0:
                self._send_raw(build_write_packet(dxl_id, self.ADDR_TORQUE_ENABLE, [0]), ret_len=11)
                self._send_raw(build_write_packet(dxl_id, self.ADDR_RETURN_DELAY, [0]), ret_len=11)

            return model_number

    def reboot(self, dxl_id: int) -> None:
        with self._lock:
            # The reboot ack packet itself still carries the latched 0x80 bit before resetting.
            self._send_raw(build_reboot_packet(dxl_id), ret_len=11)

    def read_bytes(self, dxl_id: int, address: int, size: int) -> bytes:
        with self._lock:
            raw = self._send_raw(build_read_packet(dxl_id, address, size), ret_len=11 + size)
            frames = parse_status_packets(raw)
            if dxl_id not in frames or len(frames[dxl_id]) < size:
                raise RuntimeError(f"Motor {dxl_id}: short read at addr {address}")
            return frames[dxl_id][:size]

    def read_hardware_error(self, dxl_id: int, address: int = ADDR_HARDWARE_ERROR_STATUS) -> int:
        with self._lock:
            raw = self._send_raw(build_read_packet(dxl_id, address, 1), ret_len=12)
            frames = parse_status_packets(raw, allow_hw_alert=True)
            if dxl_id not in frames or len(frames[dxl_id]) < 1:
                raise RuntimeError(f"Motor {dxl_id}: short read at addr {address}")
            return int(frames[dxl_id][0])

    def write_bytes(self, dxl_id: int, address: int, data: Sequence[int]) -> None:
        with self._lock:
            raw = self._send_raw(build_write_packet(dxl_id, address, data), ret_len=11)
            frames = parse_status_packets(raw)
            if dxl_id not in frames:
                raise RuntimeError(f"Motor {dxl_id}: no write ack at addr {address}")

    def configure_group_read(self, items: List[Tuple[int, int, int]]) -> None:
        with self._lock:
            self._group_items = list(items)
            self._rr_index = 0
            if not self._group_items:
                self._group_packet = []
                self._group_ret_len = 0
                self._single_read_packets = []
                return
            self._single_read_packets = [
                (dxl_id, build_read_packet(dxl_id, addr, size), 11 + size)
                for dxl_id, addr, size in self._group_items
            ]
            first_addr, first_size = self._group_items[0][1], self._group_items[0][2]
            uniform = all(addr == first_addr and size == first_size for _, addr, size in self._group_items)
            if uniform:
                ids = [dxl_id for dxl_id, _, _ in self._group_items]
                self._group_packet = build_sync_read_packet(ids, first_addr, first_size)
            else:
                self._group_packet = build_bulk_read_packet(self._group_items)
            self._group_ret_len = sum(11 + size for _, _, size in self._group_items)

    def set_priority_read_ids(self, ids: Sequence[int]) -> None:
        """Prioritize specific motor IDs (e.g. velocity-mode homing) for single-read cycles."""
        with self._lock:
            self._priority_ids = list(ids)

    def _next_single_read_packet_locked(self) -> Tuple[int, List[int], int]:
        """Select the next single-read packet round-robin (prioritizing active priority IDs)."""
        pool = self._single_read_packets
        if self._priority_ids:
            priority_set = set(self._priority_ids)
            matches = [pkt for pkt in self._single_read_packets if pkt[0] in priority_set]
            if matches:
                pool = matches
        idx = self._rr_index % len(pool)
        self._rr_index = (self._rr_index + 1) % len(self._single_read_packets)
        return pool[idx]

    def _read_single_locked(self, packets: List[Tuple[int, List[int], int]]) -> Dict[int, bytes]:
        frames: Dict[int, bytes] = {}
        for dxl_id, pkt, ret_len in packets:
            raw = self._send_raw(pkt, ret_len=ret_len)
            parsed = parse_status_packets(raw)
            if dxl_id not in parsed:
                logging.getLogger(__name__).warning(
                    "Motor %d: missing single-read reply (raw[:32]=%s); retrying once",
                    dxl_id,
                    raw[:32].hex(),
                )
                raw = self._send_raw(pkt, ret_len=ret_len)
                parsed = parse_status_packets(raw)
                if dxl_id not in parsed:
                    raise RuntimeError(
                        f"Motor {dxl_id}: missing single-read reply (raw[:32]={raw[:32].hex()})"
                    )
            frames[dxl_id] = parsed[dxl_id]
        return frames

    def group_read(self, read_all: bool = False) -> Dict[int, bytes]:
        if not self._group_items:
            return {}
        with self._lock:
            if self.single_reads:
                if read_all:
                    return self._read_single_locked(self._single_read_packets)
                return self._read_single_locked([self._next_single_read_packet_locked()])
            raw = self._send_raw(self._group_packet, ret_len=self._group_ret_len, allow_partial=True)
            frames = parse_status_packets(raw)
            if not frames:
                raise RuntimeError("No valid motor frames in SyncRead/BulkRead response")
            return frames

    def group_write_and_read(self, commands: List[Tuple[int, int, int, List[int]]]) -> Dict[int, bytes]:
        """Send BulkWrite concatenated with one round-robin read in a single xArm round-trip."""
        if not commands:
            return self.group_read()
        if not self._group_items:
            self.group_write(commands)
            return {}
        bw_pkt = build_bulk_write_packet(commands)
        with self._lock:
            if self.single_reads:
                pkt_id, pkt, pkt_len = self._next_single_read_packet_locked()
                raw = self._send_raw(bw_pkt + pkt, ret_len=pkt_len)
                parsed = parse_status_packets(raw)
                if pkt_id not in parsed:
                    logging.getLogger(__name__).warning(
                        "Motor %d: missing BulkWrite+Read reply (raw[:32]=%s); retrying read once",
                        pkt_id,
                        raw[:32].hex(),
                    )
                    raw = self._send_raw(pkt, ret_len=pkt_len)
                    parsed = parse_status_packets(raw)
                    if pkt_id not in parsed:
                        raise RuntimeError(
                            f"Motor {pkt_id}: missing BulkWrite+Read reply (raw[:32]={raw[:32].hex()})"
                        )
                return {pkt_id: parsed[pkt_id]}
            raw = self._send_raw(bw_pkt + self._group_packet, ret_len=self._group_ret_len, allow_partial=True)
            frames = parse_status_packets(raw)
            if not frames:
                raise RuntimeError("No valid motor frames in BulkWrite+GroupRead response")
            return frames

    def group_write(self, commands: List[Tuple[int, int, int, List[int]]]) -> None:
        with self._lock:
            for dxl_id, address, _size, data in commands:
                raw = self._send_raw(build_write_packet(dxl_id, address, data), ret_len=11)
                frames = parse_status_packets(raw)
                if dxl_id not in frames:
                    raise RuntimeError(f"Motor {dxl_id}: no write ack at addr {address}")

    def close(self) -> None:
        if self._executor is not None:
            try:
                self._executor.shutdown(timeout_sec=0.5)
            except Exception:
                pass
            self._executor = None
        if self._spin_thread is not None and self._spin_thread.is_alive():
            self._spin_thread.join(timeout=0.5)
        self._spin_thread = None
        if self._client_node is not None:
            try:
                self._client_node.destroy_node()
            except Exception:
                pass
            self._client_node = None
        if self._context is not None:
            try:
                self._context.try_shutdown()
            except Exception:
                pass
            self._context = None
