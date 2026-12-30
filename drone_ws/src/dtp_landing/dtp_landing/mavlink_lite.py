"""Minimal MAVLink 2 sender for LANDING_TARGET (no pymavlink dependency).

The PX4 precision-landing baseline feeds the marker position to PX4's own
precision landing (``precland`` + ``landing_target_pose``). PX4 v1.17 does not
expose ``landing_target_pose`` over uXRCE-DDS, but its MAVLink receiver turns a
LANDING_TARGET message in MAV_FRAME_LOCAL_NED into exactly that topic, which is
also how a real companion computer would feed it. Only that one message is
needed, so it is packed here directly.
"""

from __future__ import annotations

import socket
import struct
from typing import Sequence, Tuple

MSG_ID_LANDING_TARGET = 149
CRC_EXTRA_LANDING_TARGET = 200
MAV_FRAME_LOCAL_NED = 1
LANDING_TARGET_TYPE_VISION_FIDUCIAL = 2


def x25_crc(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def frame_v2(msg_id: int, payload: bytes, crc_extra: int, seq: int, sysid: int, compid: int) -> bytes:
    payload = payload.rstrip(b"\x00") or b"\x00"  # MAVLink 2 truncates trailing zeros
    header = struct.pack("<BBBBBBBHB", 0xFD, len(payload), 0, 0, seq & 0xFF, sysid, compid,
                         msg_id & 0xFFFF, (msg_id >> 16) & 0xFF)
    crc = x25_crc(header[1:] + payload + bytes([crc_extra]))
    return header + payload + struct.pack("<H", crc)


def landing_target_payload(time_usec: int, position_ned: Sequence[float], target_num: int = 0) -> bytes:
    """LANDING_TARGET with an absolute local-NED position (position_valid = 1)."""
    x, y, z = (float(v) for v in position_ned)
    base = struct.pack("<QfffffBB", int(time_usec), 0.0, 0.0, 0.0, 0.0, 0.0, target_num, MAV_FRAME_LOCAL_NED)
    ext = struct.pack("<fff4fBB", x, y, z, 1.0, 0.0, 0.0, 0.0, LANDING_TARGET_TYPE_VISION_FIDUCIAL, 1)
    return base + ext


class LandingTargetSender:
    """Send LANDING_TARGET to PX4's onboard MAVLink port (SITL instance 0: UDP 14580)."""

    def __init__(self, address: Tuple[str, int] = ("127.0.0.1", 14580), sysid: int = 1, compid: int = 191):
        self.address = address
        self.sysid, self.compid = sysid, compid
        self.seq = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sent = 0

    def send(self, position_ned: Sequence[float], time_usec: int = 0) -> None:
        pkt = frame_v2(MSG_ID_LANDING_TARGET, landing_target_payload(time_usec, position_ned),
                       CRC_EXTRA_LANDING_TARGET, self.seq, self.sysid, self.compid)
        self.seq += 1
        self.sock.sendto(pkt, self.address)
        self.sent += 1
