"""rs_air <-> GCS link over the Wi-Fi IP network.

Two deployments, same interface (:class:`GcsLink`):

* **router** (field default): ``mavlink-router`` on the companion owns the FC serial port and the GCS UDP
  endpoint; rs_air is one more router endpoint. Its FC connection therefore also carries GCS traffic, and
  RS_* messages to the GCS are written to that same connection.
* **bridge** (SITL, or a companion without mavlink-router): rs_air owns the FC connection and is itself the
  drone's only UDP client of the GCS. It forwards every FC message to the GCS and every non-RS_* GCS
  message to the FC, like a minimal mavlink-router. RS_* messages from the GCS are consumed here and never
  reach the FC.

Either way the GCS sees exactly one UDP peer per drone, which is what rs_core's per-vehicle adapter expects.
"""

from __future__ import annotations

import logging
import socket
import time
from collections.abc import Callable
from typing import Protocol

from rs_common.dialect import rescueswarm as mav
from rs_common.protocol import COMPANION_COMPID, GCS_SYSID, new_mavlink

from .fc.mavlink import MavlinkFci

logger = logging.getLogger(__name__)

GcsHandler = Callable[[mav.MAVLink_message], None]
MAX_DATAGRAM = 65535


class GcsLink(Protocol):
    @property
    def last_gcs_rx(self) -> float:
        """Monotonic time a message from the GCS was last received (-inf if never)."""

    def send(self, msg: mav.MAVLink_message) -> None:
        """Send one RS_* message to the GCS."""

    def on_gcs_message(self, handler: GcsHandler) -> None:
        """Register the handler for RS_* messages from the GCS."""


def _is_rs(msg: mav.MAVLink_message) -> bool:
    return msg.get_type().startswith("RS_")


class RouterLink:
    """GCS traffic shares the FC connection (mavlink-router endpoint)."""

    def __init__(self, fci: MavlinkFci, clock: Callable[[], float] = time.monotonic, gcs_sysid: int = GCS_SYSID) -> None:
        self.fci = fci
        self.clock = clock
        self.gcs_sysid = gcs_sysid
        self.last_gcs_rx = float("-inf")
        self._handlers: list[GcsHandler] = []
        fci.observers.append(self._observe)

    def on_gcs_message(self, handler: GcsHandler) -> None:
        self._handlers.append(handler)

    def send(self, msg: mav.MAVLink_message) -> None:
        self.fci.conn.mav.send(msg)

    def _observe(self, msg: mav.MAVLink_message) -> None:
        if msg.get_srcSystem() != self.gcs_sysid:
            return
        self.last_gcs_rx = self.clock()
        if _is_rs(msg):
            for h in self._handlers:
                h(msg)


class BridgeLink:
    """rs_air is the drone's UDP client of the GCS and relays FC <-> GCS traffic."""

    def __init__(self, fci: MavlinkFci, gcs_host: str, gcs_port: int, sysid: int,
                 clock: Callable[[], float] = time.monotonic, gcs_sysid: int = GCS_SYSID) -> None:
        self.fci = fci
        self.clock = clock
        self.gcs_sysid = gcs_sysid
        self.addr = (gcs_host, gcs_port)
        self.last_gcs_rx = float("-inf")
        self.rx_bytes = 0
        self.tx_bytes = 0
        self._handlers: list[GcsHandler] = []
        self._parser = new_mavlink(sysid, COMPANION_COMPID)
        self._enc = new_mavlink(sysid, COMPANION_COMPID)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        fci.observers.append(self._from_fc)
        fci.pumps.append(self.pump)

    def close(self) -> None:
        self.sock.close()

    def on_gcs_message(self, handler: GcsHandler) -> None:
        self._handlers.append(handler)

    def send(self, msg: mav.MAVLink_message) -> None:
        self._sendto(msg.pack(self._enc))

    def _sendto(self, data: bytes) -> None:
        try:
            self.sock.sendto(data, self.addr)
            self.tx_bytes += len(data)
        except OSError as err:  # network down (AP roaming, cable): the link layer reports it, we keep going
            logger.debug("gcs send failed", extra={"error": str(err)})

    def _from_fc(self, msg: mav.MAVLink_message) -> None:
        self._sendto(bytes(msg.get_msgbuf()))

    def pump(self) -> None:
        """Drain GCS datagrams: RS_* to the handlers, everything else to the FC."""
        while True:
            try:
                data, _ = self.sock.recvfrom(MAX_DATAGRAM)
            except BlockingIOError:
                return
            except OSError as err:
                logger.debug("gcs recv failed", extra={"error": str(err)})
                return
            self.rx_bytes += len(data)
            for msg in self._parser.parse_buffer(data) or []:
                if msg.get_type() == "BAD_DATA":
                    continue
                if msg.get_srcSystem() == self.gcs_sysid:
                    self.last_gcs_rx = self.clock()
                if _is_rs(msg):
                    for h in self._handlers:
                        h(msg)
                else:
                    self.fci.conn.write(msg.get_msgbuf())
