"""Keep the video pipeline running: start it, notice when it dies, restart with back-off.

Process creation is injected (``spawn``), so the supervisor is tested without ffmpeg.
"""

from __future__ import annotations

import logging
import subprocess
from collections.abc import Callable
from pathlib import Path
from typing import IO, Protocol

logger = logging.getLogger(__name__)

RETRY_MIN_S = 2.0
RETRY_MAX_S = 30.0
HEALTHY_AFTER_S = 3.0   # a pipeline that survives this long resets the back-off


class Process(Protocol):
    def poll(self) -> int | None: ...

    def stop(self) -> None: ...


Spawn = Callable[[list[list[str]]], Process]


class Streamer:
    """Supervises one pipeline; call :meth:`tick` from the agent loop.

    Args:
        commands: from :func:`~rs_air.stream.pipeline.build_commands`.
        spawn: starts the commands and returns a handle (see :class:`PopenPipeline`).
        destination: ``host:port``, for logs.
    """

    def __init__(self, commands: list[list[str]], spawn: Spawn, destination: str) -> None:
        self.commands = commands
        self.spawn = spawn
        self.destination = destination
        self.proc: Process | None = None
        self.started_at = 0.0
        self.retry_at = 0.0
        self.backoff = RETRY_MIN_S
        self.starts = 0
        self.stopped = False

    @property
    def running(self) -> bool:
        return self.proc is not None

    def tick(self, now: float) -> None:
        if self.stopped:
            return
        if self.proc is not None:
            code = self.proc.poll()
            if code is None:
                if now - self.started_at >= HEALTHY_AFTER_S:
                    self.backoff = RETRY_MIN_S
                return
            self.proc = None
            self.retry_at = now + self.backoff
            logger.warning("video pipeline exited; restarting",
                           extra={"exit_code": code, "retry_in_s": self.backoff, "to": self.destination})
            self.backoff = min(self.backoff * 2, RETRY_MAX_S)
            return
        if now < self.retry_at:
            return
        try:
            self.proc = self.spawn(self.commands)
        except OSError as err:  # ffmpeg or rpicam-vid missing, or not executable
            self.retry_at = now + RETRY_MAX_S
            logger.error("cannot start video pipeline", extra={"error": str(err), "cmd": self.commands[0][0]})
            return
        self.started_at = now
        self.starts += 1
        logger.info("video pipeline started", extra={"to": self.destination, "starts": self.starts})

    def stop(self) -> None:
        self.stopped = True
        if self.proc is not None:
            self.proc.stop()
            self.proc = None


class PopenPipeline:
    """The commands as real processes, each one's stdout piped into the next one's stdin.

    Args:
        commands: processes in pipe order.
        log: file that receives every process's stderr.
    """

    def __init__(self, commands: list[list[str]], log: IO[bytes]) -> None:
        self.procs: list[subprocess.Popen[bytes]] = []
        prev_out: IO[bytes] | None = None
        try:
            for i, cmd in enumerate(commands):
                last = i == len(commands) - 1
                p = subprocess.Popen(cmd, stdin=prev_out if prev_out is not None else subprocess.DEVNULL,
                                     stdout=subprocess.DEVNULL if last else subprocess.PIPE, stderr=log)
                if prev_out is not None:
                    prev_out.close()  # the next process owns the read end now
                prev_out = p.stdout
                self.procs.append(p)
        except OSError:
            self.stop()
            raise

    def poll(self) -> int | None:
        """None while every process runs; otherwise the first exit code found (the rest are stopped)."""
        for p in self.procs:
            code = p.poll()
            if code is not None:
                self.stop()
                return code
        return None

    def stop(self) -> None:
        for p in self.procs:
            if p.poll() is None:
                p.kill()  # ffmpeg blocked on I/O can ignore SIGTERM; nothing here needs a clean shutdown
        for p in self.procs:
            p.wait()


def popen_spawner(log_path: Path) -> Spawn:
    """A :data:`Spawn` that starts :class:`PopenPipeline` and appends stderr to ``log_path``."""
    log_path.parent.mkdir(parents=True, exist_ok=True)

    def spawn(commands: list[list[str]]) -> Process:
        with log_path.open("ab") as log:  # each child keeps its own copy of the descriptor
            return PopenPipeline(commands, log)

    return spawn
