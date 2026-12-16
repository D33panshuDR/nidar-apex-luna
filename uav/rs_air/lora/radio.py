"""LoRa radios for rs_air: the hardware module (tarang_core through ctypes) and a UDP simulation for SITL.

Both implement :class:`Radio`. The node (:mod:`rs_air.lora.node`) only uses that protocol, so tests drive it
with an in-memory fake.

Simulated air (``sim:<base_port>``), also implemented by the GCS (``gcs/core/libs/lora/src/udp_sim_radio.cpp``):
every node binds ``127.0.0.1:<base_port + node>`` where node 0 is the GCS (ROOT) and node N is the drone with
sysid N. A datagram is ``<8-byte sender EUI><frame>``; the simulated EUI of node N is ``52:53:00:00:00:00:00:N``.
"""

from __future__ import annotations

import ctypes
import logging
import os
import socket
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

from .frames import LoraError

logger = logging.getLogger(__name__)

EUI_LEN = 8
MAX_RX = 64
REPO = Path(__file__).resolve().parents[3]
DEFAULT_LIB = REPO / "build" / "lora-native" / "libtarang_c.so"
SIM_EUI_PREFIX = bytes([0x52, 0x53, 0, 0, 0, 0, 0])


class RadioError(LoraError):
    """The radio cannot be opened, configured or used."""


@dataclass(frozen=True, slots=True)
class RxFrame:
    data: bytes
    source: bytes | None  # sender EUI; ROOT receivers only


class Radio(Protocol):
    def send(self, data: bytes) -> bool:
        """Transmit one frame to the GCS (a drone is a SLAVE: no address). False if it was not handed to the radio."""

    def receive(self) -> list[RxFrame]:
        """Frames received since the last call (non-blocking)."""

    def close(self) -> None: ...


def sim_eui(node: int) -> bytes:
    return SIM_EUI_PREFIX + bytes([node])


class UdpSimRadio:
    """Simulated LoRa module of node ``node`` on localhost UDP (see the module docstring)."""

    def __init__(self, node: int, base_port: int, peers: tuple[int, ...] = ()) -> None:
        """
        Args:
            node: 0 for the GCS (ROOT), the drone's sysid otherwise.
            base_port: UDP port of node 0.
            peers: nodes a broadcast reaches (ROOT only).
        """
        if not 0 <= node <= 254 or not 1024 <= base_port <= 65535 - 255:
            raise RadioError(f"bad simulated radio node {node} / base port {base_port}")
        self.node = node
        self.base_port = base_port
        self.peers = peers
        self.eui = sim_eui(node)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        try:
            self.sock.bind(("127.0.0.1", base_port + node))
        except OSError as err:
            self.sock.close()
            raise RadioError(f"cannot bind simulated radio port {base_port + node}: {err}") from err

    def _sendto(self, data: bytes, node: int) -> bool:
        try:
            self.sock.sendto(self.eui + data, ("127.0.0.1", self.base_port + node))
            return True
        except OSError as err:
            logger.debug("sim radio send failed", extra={"error": str(err)})
            return False

    def send(self, data: bytes) -> bool:
        return self._sendto(data, 0)

    def send_to(self, data: bytes, dest: bytes | None) -> bool:
        """ROOT: unicast to a simulated EUI, or broadcast to ``peers`` when ``dest`` is None."""
        if dest is not None:
            return self._sendto(data, dest[-1])
        sent = [self._sendto(data, n) for n in self.peers]  # every peer, even after one failure
        return all(sent)

    def receive(self) -> list[RxFrame]:
        out: list[RxFrame] = []
        while True:
            try:
                dgram = self.sock.recv(512)
            except BlockingIOError:
                return out
            except OSError as err:
                logger.debug("sim radio recv failed", extra={"error": str(err)})
                return out
            if len(dgram) <= EUI_LEN:
                continue
            src = dgram[:EUI_LEN]
            # Like the real firmware: a ROOT learns the sender's address, a SLAVE does not.
            out.append(RxFrame(dgram[EUI_LEN:], src if self.node == 0 else None))

    def close(self) -> None:
        self.sock.close()


class _Lib:
    """Signatures of uav/rs_air/lora/native/tarang_c.cpp."""

    def __init__(self, path: Path) -> None:
        try:
            lib = ctypes.CDLL(str(path))
        except OSError as err:
            raise RadioError(f"cannot load {path} ({err}); build it with `pixi run -e air lora-native`") from err
        vp, cp, ip, u8p = ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int, ctypes.POINTER(ctypes.c_uint8)
        lib.tarang_open.argtypes = [cp, ip, cp, ip]
        lib.tarang_open.restype = vp
        lib.tarang_close.argtypes = [vp]
        lib.tarang_close.restype = None
        lib.tarang_apply.argtypes = [vp, cp, cp, ip]
        lib.tarang_apply.restype = ip
        lib.tarang_send.argtypes = [vp, u8p, ip, u8p, ip, cp, ip]
        lib.tarang_send.restype = ip
        lib.tarang_recv.argtypes = [vp, u8p, ip, u8p, ctypes.POINTER(ctypes.c_int), ip]
        lib.tarang_recv.restype = ip
        lib.tarang_link_quality.argtypes = [vp, ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_double)]
        lib.tarang_link_quality.restype = ip
        lib.tarang_info.argtypes = [vp, cp, ip]
        lib.tarang_info.restype = ip
        self.lib = lib


SEND_OUTCOMES = ("ack", "nack", "timeout", "sent")


class TarangRadio:
    """A TarangConnect-LN module on a serial port, through tarang_core (third_party/tarang)."""

    def __init__(self, port: str, settings: dict[str, str] | None = None, simulate: bool = False,
                 lib_path: Path | None = None) -> None:
        """Open the module and apply ``settings`` (written to flash only if they differ).

        Args:
            port: serial device, e.g. ``/dev/ttyUSB1``.
            settings: module parameters by tarang key, e.g. ``{"role": "SLAVE", "confirm": "0"}``.
            simulate: use tarang_core's built-in module simulator instead of ``port``.
            lib_path: the C API library (default ``$RS_TARANG_LIB`` or ``build/lora-native/libtarang_c.so``).

        Raises:
            RadioError: the library is missing, the module does not answer, or a setting was refused.
        """
        self._lib = _Lib(lib_path or Path(os.environ.get("RS_TARANG_LIB", str(DEFAULT_LIB)))).lib
        err = ctypes.create_string_buffer(256)
        self._h = self._lib.tarang_open(port.encode(), 1 if simulate else 0, err, len(err))
        if not self._h:
            raise RadioError(f"cannot open LoRa module {port}: {err.value.decode(errors='replace')}")
        self.port = port
        if settings:
            text = ";".join(f"{k}={v}" for k, v in settings.items())
            if self._lib.tarang_apply(self._h, text.encode(), err, len(err)) != 0:
                msg = err.value.decode(errors="replace")
                self.close()
                raise RadioError(f"LoRa module {port} refused settings {text!r}: {msg}")
        self.info = self._info()
        self.tx_errors = 0
        self._buf = (ctypes.c_uint8 * 256)()
        self._src = (ctypes.c_uint8 * EUI_LEN)()

    def _info(self) -> str:
        buf = ctypes.create_string_buffer(128)
        self._lib.tarang_info(self._h, buf, len(buf))
        return buf.value.decode(errors="replace")

    def send(self, data: bytes, dest: bytes | None = None, timeout_ms: int = 0) -> bool:
        if not self._h:
            return False
        arr = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
        dst = (ctypes.c_uint8 * EUI_LEN).from_buffer_copy(dest) if dest is not None else None
        err = ctypes.create_string_buffer(256)
        r = self._lib.tarang_send(self._h, arr, len(data), dst, timeout_ms, err, len(err))
        if r < 0 or SEND_OUTCOMES[r] in ("nack", "timeout"):
            self.tx_errors += 1
            logger.warning("lora send failed", extra={"port": self.port, "outcome": r,
                                                      "error": err.value.decode(errors="replace")})
            return False
        return True

    def receive(self) -> list[RxFrame]:
        out: list[RxFrame] = []
        has_src = ctypes.c_int(0)
        while self._h and len(out) < MAX_RX:
            n = self._lib.tarang_recv(self._h, self._buf, len(self._buf), self._src, ctypes.byref(has_src), 0)
            if n < 0:
                raise RadioError(f"LoRa module {self.port} disconnected")
            if n == 0:
                break
            out.append(RxFrame(bytes(self._buf[:n]), bytes(self._src) if has_src.value else None))
        return out

    def link_quality(self) -> tuple[int, float] | None:
        """RSSI (dBm) and SNR (dB) of the last received frame."""
        rssi, snr = ctypes.c_int(0), ctypes.c_double(0)
        if not self._h or self._lib.tarang_link_quality(self._h, ctypes.byref(rssi), ctypes.byref(snr)) != 0:
            return None
        return rssi.value, snr.value

    def close(self) -> None:
        if self._h:
            self._lib.tarang_close(self._h)
            self._h = None


def open_radio(device: str, sysid: int, settings: dict[str, str]) -> Radio:
    """``sim:<base_port>`` for the simulated air, otherwise a serial device with a Tarang module.

    Raises:
        RadioError: bad device string, or the radio cannot be opened.
    """
    if device.startswith("sim:"):
        port = device.removeprefix("sim:")
        if not port.isdigit():
            raise RadioError(f"simulated LoRa device must be sim:<base_port>, got {device!r}")
        return UdpSimRadio(sysid, int(port))
    # role and confirm last: the shim applies settings in order, so these win over any alias in ``settings``
    owned = {"role": "SLAVE", "confirm": "0"}  # app-level ACKs instead of module ACKs
    return TarangRadio(device, {**{k: v for k, v in settings.items() if k not in owned}, **owned})
