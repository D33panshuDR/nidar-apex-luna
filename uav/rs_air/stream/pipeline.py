"""Build the ffmpeg command lines that capture, encode and send one drone's video.

Why this shape: H.264 at 640x360, 15 fps and 500 kbit/s uses about 0.5 Mbit/s of the mesh per drone, and
MPEG-TS over UDP needs no session setup and recovers on its own after packet loss or a GCS restart (a keyframe
every second). On a Raspberry Pi 4 ``h264_v4l2m2m`` encodes in hardware; the Pi 5 has no H.264 encoder, so it
uses ``libx264 -preset ultrafast`` on the CPU.

The commands are argument lists, never shell strings.
"""

from __future__ import annotations

from rs_common.config import StreamConfig

GOP_S = 1  # keyframe interval: how long a freshly opened GCS view waits for its first picture


def stream_port(cfg: StreamConfig, sysid: int) -> int:
    """UDP port on the GCS for this drone: ``base_port + sysid``."""
    return cfg.base_port + sysid


def _escape_drawtext(text: str) -> str:
    return text.replace("\\", "\\\\").replace(":", "\\:").replace("'", "\\'").replace("%", "\\%")


def build_commands(cfg: StreamConfig, host: str, port: int, label: str = "") -> list[list[str]]:
    """Return the processes to run, in pipe order (stdout of each feeds stdin of the next).

    Args:
        cfg: ``stream`` section of air.yaml.
        host: GCS address to send to.
        port: GCS UDP port.
        label: text burnt into the picture (top left), with the time; empty = none. For tests and demos.

    Returns:
        One command (ffmpeg reads the source itself), or two for ``rpicam`` (``rpicam-vid`` writes raw frames
        that ffmpeg encodes).
    """
    w, h, fps = cfg.width_px, cfg.height_px, cfg.fps
    ff = ["ffmpeg", "-hide_banner", "-loglevel", "warning", "-nostdin"]
    pre: list[list[str]] = []
    if cfg.source == "test":
        ff += ["-re", "-f", "lavfi", "-i", f"testsrc2=size={w}x{h}:rate={fps}"]
    elif cfg.source == "file":
        ff += ["-re", "-stream_loop", "-1", "-i", cfg.file]
    elif cfg.source == "v4l2":
        ff += ["-f", "v4l2", "-framerate", str(fps), "-video_size", f"{w}x{h}", "-i", cfg.device]
    else:  # rpicam: Raspberry Pi camera through libcamera
        pre.append(["rpicam-vid", "-t", "0", "--nopreview", "--width", str(w), "--height", str(h),
                    "--framerate", str(fps), "--codec", "yuv420", "-o", "-"])
        ff = [x for x in ff if x != "-nostdin"]
        ff += ["-f", "rawvideo", "-pix_fmt", "yuv420p", "-video_size", f"{w}x{h}", "-framerate", str(fps),
               "-i", "pipe:0"]
    vf = f"scale={w}:{h}:force_original_aspect_ratio=decrease,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2,fps={fps}"
    if label:
        vf += (f",drawtext=text='{_escape_drawtext(label)} %{{localtime\\:%T}}'"
               ":x=8:y=8:fontsize=20:fontcolor=white:box=1:boxcolor=black@0.5")
    kbps = cfg.bitrate_kbps
    ff += ["-an", "-vf", vf, "-pix_fmt", "yuv420p", "-c:v", cfg.encoder]
    if cfg.encoder == "libx264":
        ff += ["-preset", "ultrafast", "-tune", "zerolatency", "-profile:v", "baseline"]
    ff += ["-b:v", f"{kbps}k", "-maxrate", f"{kbps}k", "-bufsize", f"{max(kbps // 2, 50)}k",
           "-g", str(fps * GOP_S), "-bf", "0",
           "-f", "mpegts", "-flush_packets", "1", f"udp://{host}:{port}?pkt_size=1316"]
    return [*pre, ff]
