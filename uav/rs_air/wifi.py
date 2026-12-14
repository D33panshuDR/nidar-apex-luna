"""Wi-Fi level of the companion, as the drone's radio receives the access point."""

from __future__ import annotations

from pathlib import Path

PROC_WIRELESS = Path("/proc/net/wireless")


def read_wifi_dbm(path: Path = PROC_WIRELESS) -> float | None:
    """Return the level of the first associated wireless interface in dBm, or None if there is none.

    Reads the kernel's wireless statistics: two header lines, then ``iface: status link level noise ...`` per
    interface. A level that is not negative is a driver's relative scale, not dBm, and is not reported.
    """
    try:
        lines = path.read_text(encoding="ascii", errors="replace").splitlines()[2:]
    except OSError:
        return None  # no wireless support in this kernel, or not Linux
    for line in lines:
        fields = line.partition(":")[2].split()
        try:
            level = float(fields[2])
        except (IndexError, ValueError):
            continue
        if -120 < level < 0:
            return level
    return None
