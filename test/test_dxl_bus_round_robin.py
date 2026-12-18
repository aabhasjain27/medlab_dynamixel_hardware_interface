"""Unit tests for XArmDxlBus round-robin and priority read scheduling."""

from medlab_dynamixel_hardware_interface.utils.dxl_bus import (
    XArmDxlBus,
    build_bulk_write_packet,
    dxl_crc16,
)


def _status_packet(dxl_id: int, payload: bytes) -> bytes:
    length = 1 + 1 + len(payload) + 2
    pkt = [
        0xFF, 0xFF, 0xFD, 0x00,
        dxl_id,
        length & 0xFF, (length >> 8) & 0xFF,
        0x55, 0x00,
        *payload,
    ]
    crc_l, crc_h = dxl_crc16(pkt)
    pkt.extend([crc_l, crc_h])
    return bytes(pkt)


def _make_bus_with_fake_transport(ids):
    bus = XArmDxlBus(xarm_ns="/arm_2/xarm7", baudrate=2000000, single_reads=True)
    calls = []

    def fake_send_raw(packet, ret_len, allow_partial=False):
        calls.append((list(packet), ret_len))
        # Last read packet in `packet` starts at the final 0xFF 0xFF 0xFD 0x00 header
        idx = len(packet) - 14  # build_read_packet is always 14 bytes
        assert packet[idx : idx + 4] == [0xFF, 0xFF, 0xFD, 0x00]
        assert packet[idx + 7] == 0x02
        dxl_id = packet[idx + 4]
        return _status_packet(dxl_id, bytes([dxl_id] * 10))

    bus._send_raw = fake_send_raw
    bus.configure_group_read([(i, 126, 10) for i in ids])
    return bus, calls


def test_round_robin_group_read_and_write_and_read():
    bus, calls = _make_bus_with_fake_transport([1, 2, 3, 4, 5, 6])

    # Idle group_read rotates through all 6 IDs, 1 per call
    seen_idle = [next(iter(bus.group_read().keys())) for _ in range(8)]
    assert seen_idle == [1, 2, 3, 4, 5, 6, 1, 2]
    assert len(calls) == 8

    # group_write_and_read continues round-robin rotation in 1 round-trip
    cmds = [(1, 116, 4, [1, 2, 3, 4])]
    seen_combined = [next(iter(bus.group_write_and_read(cmds).keys())) for _ in range(6)]
    assert seen_combined == [3, 4, 5, 6, 1, 2]
    assert len(calls) == 14
    # First packet of the combined TX should be the BulkWrite frame
    bw_len = len(build_bulk_write_packet(cmds))
    assert calls[8][0][:bw_len] == build_bulk_write_packet(cmds)


def test_priority_read_ids_and_read_all():
    bus, calls = _make_bus_with_fake_transport([1, 2, 3, 4, 5, 6])

    #Startup full read fetches all 6
    frames = bus.group_read(read_all=True)
    assert sorted(frames.keys()) == [1, 2, 3, 4, 5, 6]
    assert len(calls) == 6

    # Priority ID (e.g. rail_insertion in velocity homing mode) is read every cycle
    bus.set_priority_read_ids([1])
    seen_prio = [next(iter(bus.group_read().keys())) for _ in range(4)]
    assert seen_prio == [1, 1, 1, 1]

    # Clearing priority IDs restores full round-robin
    bus.set_priority_read_ids([])
    seen_rr = [next(iter(bus.group_read().keys())) for _ in range(6)]
    assert len(set(seen_rr)) == 6
