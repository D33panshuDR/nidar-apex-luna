"""Video stream: ffmpeg command lines, GCS port, config checks, and the restart supervisor (fake processes)."""
import pytest
from pydantic import ValidationError
from rs_air.stream.pipeline import build_commands, stream_port
from rs_air.stream.streamer import RETRY_MAX_S, RETRY_MIN_S, Streamer
from rs_common.config import StreamConfig


def arg_after(cmd: list[str], flag: str) -> str:
    return cmd[cmd.index(flag) + 1]


def test_port_is_base_plus_sysid():
    assert stream_port(StreamConfig(base_port=5600), sysid=11) == 5611


def test_default_command_sends_low_latency_h264_in_mpegts_over_udp():
    (cmd,) = build_commands(StreamConfig(), "10.0.0.2", 5611)

    assert cmd[0] == "ffmpeg" and cmd[-1] == "udp://10.0.0.2:5611?pkt_size=1316"
    assert (arg_after(cmd, "-c:v"), arg_after(cmd, "-tune"), cmd[-5:-1]) == (
        "libx264", "zerolatency", ["-f", "mpegts", "-flush_packets", "1"])
    assert (arg_after(cmd, "-b:v"), arg_after(cmd, "-g"), arg_after(cmd, "-bf")) == ("500k", "15", "0")


def test_frame_size_and_rate_come_from_config():
    (cmd,) = build_commands(StreamConfig(width_px=320, height_px=240, fps=10), "h", 1)

    assert "scale=320:240" in arg_after(cmd, "-vf") and "fps=10" in arg_after(cmd, "-vf")


@pytest.mark.parametrize(("cfg", "expected_input"), [
    (StreamConfig(source="test"), "testsrc2=size=640x360:rate=15"),
    (StreamConfig(source="file", file="/data/clip.mp4"), "/data/clip.mp4"),
    (StreamConfig(source="v4l2", device="/dev/video2"), "/dev/video2"),
])
def test_ffmpeg_reads_the_configured_source(cfg, expected_input):
    (cmd,) = build_commands(cfg, "h", 1)

    assert arg_after(cmd, "-i") == expected_input


def test_rpicam_source_pipes_raw_frames_from_rpicam_vid_into_ffmpeg():
    cam, ff = build_commands(StreamConfig(source="rpicam"), "h", 1)

    assert cam[0] == "rpicam-vid" and cam[-2:] == ["-o", "-"] and arg_after(cam, "--codec") == "yuv420"
    assert arg_after(ff, "-i") == "pipe:0" and arg_after(ff, "-video_size") == "640x360"


def test_hardware_encoder_drops_the_libx264_options():
    (cmd,) = build_commands(StreamConfig(encoder="h264_v4l2m2m"), "h", 1)

    assert arg_after(cmd, "-c:v") == "h264_v4l2m2m" and "-preset" not in cmd


def test_label_is_burnt_in_with_special_characters_escaped():
    (cmd,) = build_commands(StreamConfig(), "h", 1, label="S1: 50%")

    assert "drawtext=text='S1\\: 50\\% %{localtime\\:%T}'" in arg_after(cmd, "-vf")


@pytest.mark.parametrize("bad", [
    {"source": "file"},                # no file
    {"width_px": 641},                 # odd size
    {"host": "10.0.0.2; rm -rf /"},
    {"bitrate_kbps": 50},
])
def test_invalid_stream_settings_are_rejected(bad):
    with pytest.raises(ValidationError):
        StreamConfig(**bad)


class FakeProc:
    def __init__(self) -> None:
        self.code: int | None = None
        self.stopped = False

    def poll(self) -> int | None:
        return self.code

    def stop(self) -> None:
        self.stopped = True


class FakeSpawn:
    def __init__(self, fail: bool = False) -> None:
        self.fail = fail
        self.procs: list[FakeProc] = []

    def __call__(self, commands: list[list[str]]) -> FakeProc:
        if self.fail:
            raise FileNotFoundError("ffmpeg")
        self.procs.append(FakeProc())
        return self.procs[-1]


def test_streamer_starts_the_pipeline_on_the_first_tick():
    spawn = FakeSpawn()
    s = Streamer([["ffmpeg"]], spawn, "h:1")

    s.tick(0.0)

    assert s.running and len(spawn.procs) == 1


def test_dead_pipeline_is_restarted_after_the_back_off():
    spawn = FakeSpawn()
    s = Streamer([["ffmpeg"]], spawn, "h:1")
    s.tick(0.0)
    spawn.procs[0].code = 1
    s.tick(1.0)

    s.tick(1.0 + RETRY_MIN_S - 0.1)
    early = len(spawn.procs)
    s.tick(1.0 + RETRY_MIN_S)

    assert (early, len(spawn.procs)) == (1, 2)


def test_back_off_doubles_for_a_pipeline_that_keeps_dying():
    spawn = FakeSpawn()
    s = Streamer([["ffmpeg"]], spawn, "h:1")
    s.tick(0.0)
    spawn.procs[0].code = 1
    s.tick(0.5)
    s.tick(0.5 + RETRY_MIN_S)
    spawn.procs[1].code = 1

    s.tick(3.0)

    assert s.retry_at == 3.0 + 2 * RETRY_MIN_S


def test_missing_ffmpeg_is_retried_slowly_without_crashing():
    s = Streamer([["ffmpeg"]], FakeSpawn(fail=True), "h:1")

    s.tick(0.0)

    assert not s.running and s.retry_at == RETRY_MAX_S


def test_stop_ends_the_pipeline_and_prevents_restarts():
    spawn = FakeSpawn()
    s = Streamer([["ffmpeg"]], spawn, "h:1")
    s.tick(0.0)

    s.stop()
    s.tick(100.0)

    assert spawn.procs[0].stopped and len(spawn.procs) == 1 and not s.running
