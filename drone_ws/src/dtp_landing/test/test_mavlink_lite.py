"""The hand-packed LANDING_TARGET must decode with the reference MAVLink library."""

import pytest

from dtp_landing.mavlink_lite import (MSG_ID_LANDING_TARGET, frame_v2, landing_target_payload,
                                      CRC_EXTRA_LANDING_TARGET, x25_crc)


def test_x25_known_value():
    assert x25_crc(b"123456789") == 0x6F91  # CRC-16/MCRF4XX check value


def test_frame_decodes_with_pymavlink():
    mavutil = pytest.importorskip("pymavlink.mavutil")
    from pymavlink.dialects.v20 import common

    pkt = frame_v2(MSG_ID_LANDING_TARGET, landing_target_payload(123, [1.5, -2.0, 0.25]),
                   CRC_EXTRA_LANDING_TARGET, 7, 1, 191)
    mav = common.MAVLink(None)
    msg = mav.parse_char(pkt)
    assert msg is not None and msg.get_type() == "LANDING_TARGET"
    assert msg.frame == common.MAV_FRAME_LOCAL_NED and msg.position_valid == 1
    assert (msg.x, msg.y, msg.z) == pytest.approx((1.5, -2.0, 0.25))
    assert msg.time_usec == 123 and msg.get_srcComponent() == 191
