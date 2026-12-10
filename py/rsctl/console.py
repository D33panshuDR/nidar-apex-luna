"""``rsctl console``: a MAVLink command line for one drone, run by rs_core (grammar: type ``help``).

Interactive by default; ``-c LINE`` runs one line and exits with 0 (done) or 3 (refused or failed). Ctrl-C stops a
running command (for example ``watch``) and returns to the prompt; Ctrl-D or ``exit`` leaves.
"""

from __future__ import annotations

import time
from collections.abc import Callable, Iterable
from typing import Protocol

from rs.v1 import console_pb2 as console


class ConsoleCall(Protocol):
    def __iter__(self): ...

    def cancel(self) -> bool: ...


class ConsoleClient(Protocol):
    def console(self, v: str, line: str) -> ConsoleCall: ...


PREFIX = {console.CONSOLE_INFO: "..", console.CONSOLE_RESULT: "ok", console.CONSOLE_ERROR: "error",
          console.CONSOLE_MESSAGE: "<<"}


def format_output(o: console.ConsoleOutput) -> str:
    """One output line as printed: time, a two-letter kind, text (multi-line help is printed as is)."""
    if o.kind == console.CONSOLE_RESULT and "\n" in o.text:
        return o.text
    t = time.strftime("%H:%M:%S", time.localtime(o.ts_unix_ms / 1000)) if o.ts_unix_ms else "--:--:--"
    return f"{t} {PREFIX.get(o.kind, '??'):<5} {o.text}"


def run_line(g: ConsoleClient, vehicle: str, line: str, out: Callable[[str], None]) -> bool:
    """Run one line, printing every output. Returns True if it ended with a result, False otherwise."""
    call = g.console(vehicle, line)
    last = None
    try:
        for o in call:
            out(format_output(o))
            last = o.kind
    except KeyboardInterrupt:
        call.cancel()
        out("stopped")
        return True
    return last == console.CONSOLE_RESULT


def repl(g: ConsoleClient, vehicle: str, read: Callable[[str], str], out: Callable[[str], None]) -> int:
    """Interactive loop. ``read`` is ``input`` in production (readline history and editing apply)."""
    out(f"MAVLink console for {vehicle}. Type 'help' for commands, Ctrl-C stops a command, Ctrl-D leaves.")
    while True:
        try:
            line = read(f"{vehicle}> ").strip()
        except EOFError:
            out("")
            return 0
        except KeyboardInterrupt:
            out("(Ctrl-D or 'exit' to leave)")
            continue
        if line in ("exit", "quit"):
            return 0
        if line:
            run_line(g, vehicle, line, out)


def main(g: ConsoleClient, vehicle: str, lines: Iterable[str], read: Callable[[str], str],
         out: Callable[[str], None]) -> int:
    """``-c`` lines run in order and stop at the first failure; without them, the interactive loop."""
    lines = list(lines)
    if not lines:
        return repl(g, vehicle, read, out)
    for line in lines:
        if not run_line(g, vehicle, line, out):
            return 3
    return 0
