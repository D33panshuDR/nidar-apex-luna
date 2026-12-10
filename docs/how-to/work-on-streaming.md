# Work on video streaming

This guide is for anyone running, testing or changing the live video from the drones: turning it on for a drone, choosing a camera, viewing it in the GCS Streams tab, or tuning bandwidth. It covers the data path, where the code lives, the settings, and how to test without drones.

**Design in one line:** each drone sends H.264 video in MPEG-TS over UDP, 640×360 at 15 fps and 500 kbit/s by default, to GCS port `5600 + sysid`. The GCS decodes a stream only while the Streams tab shows it.

## How video gets from a drone to the screen

```
drone companion computer                              GCS laptop (Tauri UI backend, Rust)              webview
 camera / test video                                   UDP socket :5600+sysid  (only while viewed)
   ffmpeg: scale, 15 fps, H.264 500 kbit/s ──UDP──▶      counts kbit/s, last packet, source address
   (rpicam-vid │ ffmpeg for the Pi camera)               ffmpeg decoder: MPEG-TS ─▶ JPEG at tile size  ──Channel──▶ canvas
   supervised by rs_air (restart with back-off)          one thread per drone                                 tile + stats
```

- **Why H.264 over UDP:** about 0.5 Mbit/s per drone on the mesh, so 10 drones use about 5 Mbit/s. There is no session to set up, and a keyframe every second means a GCS that starts late, or packets lost in a handover between mesh nodes, cost at most one second of picture.
- **Why the GCS decodes to JPEG:** the Tauri webview (WebKitGTK) has no dependable way to play raw H.264. Decoding in ffmpeg and drawing JPEG frames on a canvas works in any webview, needs no change to the content security policy, and lets the GCS shrink the picture to the tile size: 20 drones are decoded at 180p and 5 fps.
- **Why receivers run only while the tab is open:** a closed tab costs nothing. The drones keep sending, so opening the tab shows a picture within one keyframe, about 1 s.

## Directory structure

| Path | What it holds | Change it when |
|---|---|---|
| `uav/rs_air/stream/pipeline.py` | `build_commands` (ffmpeg and rpicam-vid argument lists for each source and encoder), `stream_port`. | **Adding a camera source or changing encoding.** |
| `uav/rs_air/stream/streamer.py` | `Streamer` (start, notice exit, restart with back-off 2–30 s), `PopenPipeline` (real processes, piped). | How the pipeline is supervised. |
| `uav/rs_air/stream/__main__.py` | `python -m rs_air.stream`: the stream alone, without a flight controller (bench, demo). | Rarely. |
| `uav/rs_air/__main__.py` | Starts the streamer next to the agent when `stream.enabled` is true. | Rarely. |
| `shared/py/rs_common/config.py` | `StreamConfig` (`air.yaml` → `stream:`). | A new setting. Document it below. |
| `gcs/ui/src-tauri/src/stream.rs` | GCS receiver: UDP socket, ffmpeg decoder, `JpegSplitter`, stats; commands `stream_open`, `stream_close`, `stream_stats`. | How the GCS receives or decodes. |
| `gcs/ui/src/streams.ts` | Streams tab: tile grid, decoder size per tile count (`outputFor`), focus, role filter, stats line. | The viewer. |
| `gcs/ui/src/api.ts` | Typed wrappers `api.streamOpen`, `streamClose`, `streamStats`. | With any command change. |
| `sim/stream_demo.py` | Streams a test video as every drone in `fleet.yaml`. | Rarely. |
| `tests/air/test_stream.py` | Command lines, ports, config checks, supervisor with fake processes. | With every drone-side change. |

## Settings

### `config/air.yaml`, `stream:` (on each drone)

All optional. Streaming is off until `enabled: true`.

| Key | Default | Meaning |
|---|---|---|
| `enabled` | `false` | Start the stream with `rs_air`. |
| `source` | `test` | `test` (generated pattern, no camera), `file` (a video in a loop), `v4l2` (USB camera), `rpicam` (Raspberry Pi camera through `rpicam-vid`). |
| `file` | none | Video to play with `source: file`. |
| `device` | `/dev/video0` | USB camera with `source: v4l2`. |
| `width_px`, `height_px` | 640, 360 | Picture size sent, even numbers. The source is scaled and letterboxed to it. |
| `fps` | 15 | Frames per second sent (1–30). |
| `bitrate_kbps` | 500 | H.264 bitrate, also the cap (100–8000). |
| `encoder` | `libx264` | `libx264` (CPU, any machine) or `h264_v4l2m2m` (Raspberry Pi 4 hardware encoder). |
| `host` | host of `--gcs` | GCS address. Required in router mode (no `--gcs`). |
| `base_port` | 5600 | The drone sends to `base_port + sysid`. Must match the GCS. |

### GCS

| Name | Kind | Default | Meaning |
|---|---|---|---|
| `RS_VIDEO_BASE_PORT` | env, UI process | `5600` | The GCS listens on `RS_VIDEO_BASE_PORT + sysid` for each drone (1024–65000). |

**Firewall:** allow inbound UDP `5601`–`5855` (base + sysid) on the GCS, next to the MAVLink ports in [field-experiments.md](field-experiments.md).

### Requirements

`ffmpeg` on the GCS and on every drone that streams (`sudo apt install ffmpeg`; Raspberry Pi OS includes it). `rpicam-vid` for `source: rpicam` (included in Raspberry Pi OS). Neither comes from pixi.

## Try it without drones

The test video is not in git (`sim/media/` is ignored):

```bash
pixi run fetch-test-video
```

Start the core (it gives the UI the fleet list), the demo streams, and the UI, each in its own terminal:

```bash
pixi run core
```

```bash
pixi run stream-demo
```

```bash
pixi run ui
```

Open the **Streams** tab at the top. Every drone in `config/fleet.yaml` gets a tile, showing the test video with its callsign and the time burnt in, so you can check that each tile shows the right drone. `pixi run stream-demo --only S1,D1` streams two drones, and `--source test` uses a generated pattern instead of the video.

## Turn it on for a drone

1. Install ffmpeg on the companion computer.
2. In the drone's `air.yaml`:

   ```yaml
   stream:
     enabled: true
     source: rpicam          # or v4l2 for a USB camera
     encoder: h264_v4l2m2m   # Pi 4; leave libx264 on a Pi 5
     host: 192.168.1.10      # the GCS; not needed with --gcs
   ```

3. Restart `rs_air`. Its log shows `video pipeline started to=192.168.1.10:56xx`. ffmpeg's own messages go to `runs/air-logs/stream-<callsign>.ffmpeg.log`.
4. On the GCS, open the Streams tab: the tile turns **LIVE** and shows kbit/s, fps and the drone's address.

To test the camera and the link before involving `rs_air`, run only the stream on the drone:

```bash
pixi run -e air stream --callsign S1 --host 192.168.1.10
```

## Read the tile

| Badge | Meaning | Check |
|---|---|---|
| `waiting` | The GCS listens, no packets yet. | Is the stream running on the drone (`rs_air` log)? Right `host`? Same `base_port`? GCS firewall? |
| `live` | Packets arrive and pictures decode. | — |
| `stalled` | Packets stopped more than 2 s ago. | Drone out of mesh range, ffmpeg on the drone restarting (its log), drone rebooted. |
| `error` | The GCS decoder could not start or keeps failing. | Is `ffmpeg` installed on the GCS? The text under the picture has the message. |

The stats line shows the UDP port, received kbit/s, decoded fps and the sender's address. A sender address you do not expect means two drones share a sysid, or a drone is configured with another drone's `base_port`.

## Change encoding or add a source

1. **A new source:** add a value to `StreamConfig.source` and a branch in `build_commands` that produces the input arguments. Everything after `-i` (scaling, encoding, MPEG-TS, UDP) stays the same, so the GCS needs no change. Check flag names against `ffmpeg -h demuxer=<name>` or the tool's `--help` on the drone.
2. **Test it** in `tests/air/test_stream.py`: assert on the argument list (input, size, rate). Then run the source on the device with `pixi run -e air stream ...` and watch the tile.
3. **Bitrate and size:** the defaults suit people-finding at survey altitude over a shared mesh. More pixels cost bandwidth in proportion: 1280×720 needs about 1.5–2 Mbit/s for similar quality. Keep `fps × 1 s` as the keyframe interval (`GOP_S`), so viewers recover quickly after loss.

The GCS side is format-agnostic within MPEG-TS: any codec ffmpeg decodes works. H.265 needs roughly half the bitrate for the same picture, but no Pi has a hardware H.265 encoder, and software H.265 is too slow for live use on a Pi.

## Test it

| Level | Command | What it covers |
|---|---|---|
| Drone side, unit | `pixi run pytest tests/air/test_stream.py` | Command lines, ports, config validation, restart and back-off |
| GCS side, unit | `pixi run ui-test` | JPEG splitting, decoder arguments, callsign checks |
| GCS side, with ffmpeg | `pixi run ui-test-video` | A real ffmpeg sender to a real receiver: frames arrive, stats report `live` |
| UI types and lint | `pixi run ui-check` and `pixi run ui-lint` | `streams.ts`, `stream.rs` |
| By eye | `pixi run stream-demo` with the UI | The whole path, every drone in the fleet |

## Not done yet

- **Start and stop from the GCS.** Drones stream all the time once enabled. An on-demand command would save mesh bandwidth when nobody watches.
- **Recording.** The GCS does not save video. To record one drone, leave the Streams tab (only one program can own the port) and run `ffmpeg -i udp://0.0.0.0:<port> -c copy out.ts` on the GCS.
- **Source check.** The GCS accepts packets from any address on a drone's port. The stats line shows the sender so a wrong one is visible.
- **Tested on hardware:** `rpicam` and `h264_v4l2m2m` are built from the tools' documented flags but have not been run on a Pi yet.
