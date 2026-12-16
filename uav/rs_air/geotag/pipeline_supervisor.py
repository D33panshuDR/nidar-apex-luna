"""Run the scout's detection pipeline (``nidar_pipeline``: camera, detector, geotag datagrams, video) on command.

The operator switches it on and off from the GCS (``RS_MODULE_COMMAND``). The rules, all deliberate:

* **Wanted is held in memory only.** A Jetson that reboots, or an ``rs_air`` that restarts, comes up in the starting
  state: detection off. The operator presses Start again. Nothing is written to disk.
* **The network does not matter.** Once wanted, the pipeline keeps running whatever happens to the link or the GCS.
  Nothing here looks at the link; the GCS only ever *changes* the wanted flag.
* **A crashed pipeline is restarted** (back-off 2 s doubling to 30 s) for as long as it is wanted.
* **The child dies with ``rs_air``** (``PR_SET_PDEATHSIG``): no orphaned pipeline keeps the camera and GPU when
  ``rs_air`` is killed, and a new ``rs_air`` never meets a leftover one.
* **Stopping is graceful and never blocks the agent loop**: SIGINT now (the pipeline writes its summary and closes the
  camera), SIGKILL if it is still there after ``STOP_GRACE_S``.

Process creation is injected (``spawn``), so the supervisor is tested without a Jetson.
"""

from __future__ import annotations

import ctypes
import logging
import os
import signal
import subprocess
from collections.abc import Callable
from pathlib import Path
from typing import Protocol

from rs_common.config import SurveyConfig
from rs_common.protocol import SurveyState

logger = logging.getLogger(__name__)

RETRY_MIN_S = 2.0
RETRY_MAX_S = 30.0
HEALTHY_AFTER_S = 10.0   # a pipeline that survives this long resets the back-off
STOP_GRACE_S = 8.0       # SIGINT, then SIGKILL after this long
SILENT_RESTART_S = 45.0  # wanted and running, but no frame for this long (camera or GPU hung): restart it


class Process(Protocol):
    def poll(self) -> int | None: ...

    def interrupt(self) -> None: ...

    def kill(self) -> None: ...


Spawn = Callable[[], Process]


class PipelineSupervisor:
    """Supervises one pipeline process; call :meth:`tick` from the agent loop (20 Hz, never blocks)."""

    def __init__(self, spawn: Spawn, alive: Callable[[], bool] | None = None) -> None:
        """``alive``: True while the pipeline's frames arrive. A pipeline that is running but silent for
        ``SILENT_RESTART_S`` is hung (a stalled camera does not exit), so it is stopped and started again."""
        self.spawn = spawn
        self.alive = alive
        self.silent_since: float | None = None
        self.wanted = False
        self.proc: Process | None = None
        self.started_at = 0.0
        self.retry_at = 0.0
        self.backoff = RETRY_MIN_S
        self.stop_at: float | None = None   # when SIGINT was sent to a process that is being stopped
        self.starts = 0
        self.restarts = 0

    @property
    def running(self) -> bool:
        return self.proc is not None and self.stop_at is None

    def state(self) -> int:
        """``RS_MODULE_STATUS.state`` of a survey drone."""
        return int((SurveyState.ON if self.wanted else SurveyState(0)) | (SurveyState.RUNNING if self.running else SurveyState(0)))

    def set_wanted(self, on: bool, now: float) -> None:
        """The operator's command. Idempotent: asking for the state it already is in changes nothing."""
        if on == self.wanted:
            return
        self.wanted = on
        logger.info("survey pipeline requested", extra={"state": "ON" if on else "OFF"})
        if on:
            self.retry_at = now
            self.backoff = RETRY_MIN_S

    def tick(self, now: float) -> None:
        if self.proc is not None:
            code = self.proc.poll()
            if code is not None:
                self.proc = None
                was_stopping = self.stop_at is not None
                self.stop_at = None
                if was_stopping or not self.wanted:
                    logger.info("survey pipeline stopped", extra={"exit_code": code})
                else:
                    self.restarts += 1
                    self.retry_at = now + self.backoff
                    logger.warning("survey pipeline exited; restarting",
                                   extra={"exit_code": code, "retry_in_s": self.backoff, "restarts": self.restarts})
                    self.backoff = min(self.backoff * 2, RETRY_MAX_S)
                return
            if self.stop_at is not None:   # being stopped (also when the operator pressed Start again meanwhile)
                if now - self.stop_at >= STOP_GRACE_S:
                    logger.warning("survey pipeline ignored SIGINT; killing it")
                    self.proc.kill()
                return
            if not self.wanted:
                self.stop_at = now
                self.proc.interrupt()
                return
            if now - self.started_at >= HEALTHY_AFTER_S:
                self.backoff = RETRY_MIN_S
            if self.alive is not None:
                if self.alive():
                    self.silent_since = None
                else:
                    if self.silent_since is None:
                        self.silent_since = max(now, self.started_at)
                    if now - self.silent_since >= SILENT_RESTART_S:
                        logger.warning("survey pipeline is running but sends no frames; restarting it",
                                       extra={"silent_s": round(now - self.silent_since)})
                        self.silent_since = None
                        self.stop_at = now
                        self.restarts += 1
                        self.proc.interrupt()
            return
        if not self.wanted or now < self.retry_at:
            return
        try:
            self.proc = self.spawn()
        except OSError as err:  # script missing, not executable
            self.retry_at = now + RETRY_MAX_S
            logger.error("cannot start the survey pipeline", extra={"error": str(err)})
            return
        self.started_at = now
        self.silent_since = None
        self.starts += 1
        logger.info("survey pipeline started", extra={"starts": self.starts})

    def close(self) -> None:
        """``rs_air`` is shutting down: stop the pipeline for good (it would die with us anyway)."""
        self.wanted = False
        if self.proc is not None:
            self.proc.interrupt()   # graceful; if we die first, PR_SET_PDEATHSIG ends it anyway
            self.proc = None


def pipeline_command(cfg: SurveyConfig, root: Path, stream_to: str, mavlink_default: str = "") -> tuple[list[str], dict[str, str]]:
    """The command and environment that start the pipeline (``uav/edge/run_live.sh``, which ``exec``s ``nidar_pipeline``).

    Args:
        cfg: ``survey`` settings (engine, camera arguments, stream options).
        root: the repository root.
        stream_to: ``host:port`` of the GCS video port (5600 + sysid), or empty for no video.
        mavlink_default: the pipeline's Pixhawk link when ``survey.pipeline_mavlink`` is ``auto`` ("" = auto-detect).
    """
    cmd = [str(root / "uav" / "edge" / "run_live.sh"), "0", cfg.pipeline_engine, *cfg.pipeline_args]
    env = dict(os.environ)
    env["PUBLISH"] = cfg.pipeline_listen
    mav = cfg.pipeline_mavlink if cfg.pipeline_mavlink != "auto" else mavlink_default
    env["MAV_DEV"] = mav
    env["STREAM"] = stream_to if cfg.pipeline_stream else ""
    env["STREAM_OPTS"] = " ".join(cfg.pipeline_stream_opts)
    return cmd, env


# ------------------------------------------------------------------------------------------------ real processes
def _die_with_parent() -> None:  # pragma: no cover - runs in the forked child
    try:
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGTERM)   # PR_SET_PDEATHSIG
    except OSError:
        pass


class PopenProcess:
    """``nidar_pipeline`` as a child in its own session; signals go to its whole process group."""

    def __init__(self, cmd: list[str], cwd: Path, env: dict[str, str], log_path: Path) -> None:
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with log_path.open("ab") as log:
            self.p = subprocess.Popen(cmd, cwd=cwd, env=env, stdin=subprocess.DEVNULL, stdout=log,
                                      stderr=subprocess.STDOUT, start_new_session=True,
                                      preexec_fn=_die_with_parent)  # noqa: PLW1509 - rs_air's agent loop is single-threaded

    def poll(self) -> int | None:
        return self.p.poll()

    def _signal(self, sig: int) -> None:
        try:
            os.killpg(self.p.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    def interrupt(self) -> None:
        self._signal(signal.SIGINT)

    def kill(self) -> None:
        self._signal(signal.SIGKILL)
        self.p.wait()


def popen_pipeline_spawner(cmd: list[str], cwd: Path, env: dict[str, str], log_path: Path) -> Spawn:
    def spawn() -> Process:
        return PopenProcess(cmd, cwd, env, log_path)

    return spawn
