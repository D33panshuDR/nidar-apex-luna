"""Enumerations and helpers for the RS_* MAVLink messages (protocol/mavlink/message_definitions/rescueswarm.xml).

The numeric values here are the wire values documented in the XML and docs/protocol.md. The C++ core
mirrors them in ``gcs/core/libs/app/include/rs/app/mission_desk.hpp``.
"""

from __future__ import annotations

from enum import IntEnum, IntFlag

from .dialect import rescueswarm as mav

GCS_SYSID = 255  # default; fleet.yaml gcs.sysid is what counts
WIFI_RSSI_NAME = "WIFI_RSSI"  # NAMED_VALUE_FLOAT: Wi-Fi level at the drone, dBm (C++: signal_map.hpp)
COMPANION_COMPID = mav.MAV_COMP_ID_ONBOARD_COMPUTER  # 191
RS_AIR_VERSION = 1_00  # major*100 + minor


class AirRole(IntEnum):
    SURVEY = 1
    DELIVERY = 2


class Health(IntFlag):
    FC_LINK = 1 << 0
    GCS_HEARD = 1 << 1
    DETECTOR = 1 << 2
    PAYLOAD = 1 << 3
    LORA = 1 << 4


class DeliveryPhase(IntEnum):
    IDLE = 0
    ACCEPTED = 1
    TAKEOFF = 2
    TRANSIT = 3
    DESCEND = 4
    RELEASING = 5
    RELEASED = 6
    CONFIRMED = 7
    CLIMBING = 8
    RETURNING = 9
    DONE = 10
    ABORTED = 11
    REJECTED = 12


class DeliveryReason(IntEnum):
    NONE = 0
    BUSY = 1
    NO_KITS = 2
    NOT_READY = 3          # FC not connected / EKF / GPS, or the drop-zone check is down
    TIMEOUT = 4
    EXPIRED = 5
    OPERATOR_ABORT = 6
    RELEASE_FAILED = 7
    FC_FAILSAFE = 8
    ARM_FAILED = 9


class ModuleId(IntEnum):
    """RS_MODULE_COMMAND.module."""

    SURVEY_PIPELINE = 1


class SurveyState(IntFlag):
    """RS_MODULE_STATUS.state of a survey drone."""

    ON = 1 << 0       # the operator switched the survey pipeline on; held in memory only, a reboot clears it
    RUNNING = 1 << 1  # the pipeline process is running


class DeliveryAction(IntEnum):
    START = 0
    ABORT = 1


class TargetAckState(IntEnum):
    REJECTED = 0
    REPORTED = 1
    CONFIRMED = 2
    MERGED = 3


def deg_to_e7(deg: float) -> int:
    return round(deg * 1e7)


def e7_to_deg(v: int) -> float:
    return v / 1e7


def new_mavlink(sysid: int, compid: int = COMPANION_COMPID) -> mav.MAVLink:
    """MAVLink 2 encoder/decoder for the rescueswarm dialect, without a file (use ``pack``/``parse_buffer``)."""
    m = mav.MAVLink(None, srcSystem=sysid, srcComponent=compid)
    m.robust_parsing = True
    return m
