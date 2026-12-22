"""Unit tests for Dynamixel 0x80 hardware error reading and decoding."""

import pytest

from medlab_dynamixel_hardware_interface.utils.dxl_bus import (
    DxlStatusError,
    XArmDxlBus,
    decode_hardware_error,
    dxl_crc16,
    parse_status_packets,
)


def _status_packet(dxl_id: int, error_byte: int, payload: bytes) -> bytes:
    length = 1 + 1 + len(payload) + 2
    pkt = [
        0xFF, 0xFF, 0xFD, 0x00,
        dxl_id,
        length & 0xFF, (length >> 8) & 0xFF,
        0x55, error_byte,
        *payload,
    ]
    crc_l, crc_h = dxl_crc16(pkt)
    pkt.extend([crc_l, crc_h])
    return bytes(pkt)


def test_decode_hardware_error():
    assert decode_hardware_error(0x00) == "None (0x00)"
    assert decode_hardware_error(0x20) == "Overload Error (0x20)"
    assert decode_hardware_error(0x21) == "Input Voltage Error, Overload Error (0x21)"
    assert decode_hardware_error(0x02) == "Unknown(0x02) (0x02)"


def test_parse_status_packets_hw_alert_handling():
    pkt = _status_packet(1, 0x80, bytes([0x20]))
    with pytest.raises(DxlStatusError) as exc_info:
        parse_status_packets(pkt)
    assert exc_info.value.dxl_id == 1
    assert exc_info.value.error_byte == 0x80

    # allow_hw_alert=True accepts 0x80 and extracts payload
    assert parse_status_packets(pkt, allow_hw_alert=True) == {1: bytes([0x20])}

    # Non-alert protocol error bits must still raise even with allow_hw_alert=True
    bad_pkt = _status_packet(1, 0x82, bytes([0x20]))
    with pytest.raises(DxlStatusError) as exc_info2:
        parse_status_packets(bad_pkt, allow_hw_alert=True)
    assert exc_info2.value.error_byte == 0x82


def test_xarm_bus_read_hardware_error_reads_reg_70_under_latched_0x80():
    bus = XArmDxlBus(xarm_ns="/arm_2/xarm7", baudrate=2000000, single_reads=True)
    sent = []

    def fake_send_raw(packet, ret_len, allow_partial=False):
        sent.append((list(packet), ret_len))
        # Read instruction: addr is bytes 8..9 (LE), size is bytes 10..11 (LE)
        addr = packet[8] | (packet[9] << 8)
        size = packet[10] | (packet[11] << 8)
        assert addr == 70
        assert size == 1
        return _status_packet(packet[4], 0x80, bytes([0x20]))

    bus._send_raw = fake_send_raw
    assert bus.read_hardware_error(1) == 0x20
    assert len(sent) == 1
