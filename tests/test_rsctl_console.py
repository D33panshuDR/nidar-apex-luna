"""rsctl console: output formatting, one-shot exit codes, the interactive loop and Ctrl-C (fake console calls)."""
from rs.v1 import console_pb2 as pb
from rsctl import console as con
from rsctl.__main__ import build_parser


def line(kind: int, text: str) -> pb.ConsoleOutput:
    return pb.ConsoleOutput(kind=kind, text=text, ts_unix_ms=0)


class FakeCall:
    def __init__(self, outputs, interrupt_after: int | None = None) -> None:
        self.outputs = outputs
        self.interrupt_after = interrupt_after
        self.cancelled = False

    def __iter__(self):
        for i, o in enumerate(self.outputs):
            if self.interrupt_after is not None and i == self.interrupt_after:
                raise KeyboardInterrupt
            yield o

    def cancel(self) -> bool:
        self.cancelled = True
        return True


class FakeGcs:
    def __init__(self, replies: dict[str, FakeCall]) -> None:
        self.replies = replies
        self.sent: list[tuple[str, str]] = []

    def console(self, v: str, text: str) -> FakeCall:
        self.sent.append((v, text))
        return self.replies[text]


OK = FakeCall([line(pb.CONSOLE_INFO, "sent"), line(pb.CONSOLE_RESULT, "set_mode GUIDED done")])
BAD = FakeCall([line(pb.CONSOLE_ERROR, "EC_DENIED: raw MAV_CMDs need a dev profile")])


def test_lines_are_printed_with_time_and_kind():
    assert con.format_output(line(pb.CONSOLE_ERROR, "boom")) == "--:--:-- error boom"
    assert con.format_output(line(pb.CONSOLE_MESSAGE, "HEARTBEAT {}")) == "--:--:-- <<    HEARTBEAT {}"


def test_multi_line_help_is_printed_as_is():
    assert con.format_output(line(pb.CONSOLE_RESULT, "a\nb")) == "a\nb"


def test_one_shot_lines_run_in_order_and_exit_zero():
    g = FakeGcs({"mode GUIDED": OK, "arm": OK})
    out: list[str] = []

    code = con.main(g, "S1", ["mode GUIDED", "arm"], input, out.append)

    assert code == 0 and g.sent == [("S1", "mode GUIDED"), ("S1", "arm")]


def test_one_shot_stops_at_the_first_failure_with_exit_three():
    g = FakeGcs({"long X": BAD, "arm": OK})

    code = con.main(g, "S1", ["long X", "arm"], input, [].append)

    assert code == 3 and g.sent == [("S1", "long X")]


def test_ctrl_c_cancels_the_running_command_and_keeps_the_console():
    watch = FakeCall([line(pb.CONSOLE_MESSAGE, "A"), line(pb.CONSOLE_MESSAGE, "B")], interrupt_after=1)
    g = FakeGcs({"watch": watch, "arm": OK})
    inputs = iter(["watch", "arm", "exit"])
    out: list[str] = []

    code = con.repl(g, "S1", lambda _prompt: next(inputs), out.append)

    assert code == 0 and watch.cancelled and "stopped" in out and g.sent[-1] == ("S1", "arm")


def test_end_of_input_leaves_the_console():
    def eof(_prompt: str) -> str:
        raise EOFError

    assert con.repl(FakeGcs({}), "S1", eof, [].append) == 0


def test_console_subcommand_collects_repeated_lines():
    args = build_parser().parse_args(["console", "S1", "-c", "mode GUIDED", "-c", "arm"])

    assert (args.vehicle, args.lines) == ("S1", ["mode GUIDED", "arm"])
