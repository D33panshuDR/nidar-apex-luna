//! Live video from the drones (see docs/how-to/work-on-streaming.md).
//!
//! Each drone sends H.264 in MPEG-TS over UDP to port `base + sysid` (base 5600, `RS_VIDEO_BASE_PORT`).
//! While the Streams tab shows a drone, a receiver thread owns that port: it counts the traffic (for the link
//! stats on the tile) and pipes it into an `ffmpeg` decoder that writes JPEG frames, which go to the webview over
//! a raw-bytes Tauri channel. Nothing listens while the tab is closed, so a hidden tab costs no CPU.
//!
//! The UDP socket is read here, not by ffmpeg, because an ffmpeg blocked on a socket ignores SIGTERM and could not
//! be told apart from "no packets"; this way the receiver always knows whether data arrives and from where.

use std::collections::HashMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{SocketAddr, UdpSocket};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use serde::Serialize;
use tauri::ipc::{Channel, InvokeResponseBody};
use tauri::State;

pub const DEFAULT_BASE_PORT: u16 = 5600;
const READ_TIMEOUT: Duration = Duration::from_millis(200);
const DECODER_RETRY: Duration = Duration::from_secs(2);
const DECODER_MISSING_RETRY: Duration = Duration::from_secs(10);
const STATS_EVERY: Duration = Duration::from_secs(1);
const MAX_JPEG_BYTES: usize = 4 << 20; // a decoder that never ends a frame must not grow memory without limit

/// Decoder output settings, chosen by the UI from the tile size.
#[derive(Clone, Copy, Debug)]
pub struct Output {
    pub max_height: u32,
    pub fps: u32,
}

/// What the Streams tab shows under each picture.
#[derive(Clone, Debug, Default, Serialize)]
pub struct StreamStats {
    pub callsign: String,
    pub port: u16,
    /// "waiting" (no packets yet), "live", "stalled" (packets stopped), "error" (decoder problem).
    pub state: String,
    pub rx_kbps: f64,
    pub fps: f64,
    pub last_packet_age_s: Option<f64>,
    pub source: Option<String>,
    pub error: Option<String>,
}

/// Splits a byte stream of concatenated JPEG images (ffmpeg `image2pipe`) into whole images.
#[derive(Default)]
pub struct JpegSplitter {
    buf: Vec<u8>,
}

impl JpegSplitter {
    /// Add bytes; return every image completed by them, oldest first.
    pub fn push(&mut self, data: &[u8]) -> Vec<Vec<u8>> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        loop {
            let Some(start) = find(&self.buf, &[0xFF, 0xD8], 0) else {
                self.buf.clear();
                break;
            };
            // EOI (FF D9) cannot occur inside entropy-coded data (FF is byte-stuffed there), and ffmpeg's
            // mjpeg encoder writes no embedded thumbnails, so the first EOI ends the image.
            let Some(end) = find(&self.buf, &[0xFF, 0xD9], start + 2) else {
                self.buf.drain(..start);
                if self.buf.len() > MAX_JPEG_BYTES {
                    self.buf.clear();
                }
                break;
            };
            out.push(self.buf[start..end + 2].to_vec());
            self.buf.drain(..end + 2);
        }
        out
    }
}

fn find(hay: &[u8], needle: &[u8], from: usize) -> Option<usize> {
    if from >= hay.len() {
        return None;
    }
    hay[from..].windows(needle.len()).position(|w| w == needle).map(|i| i + from)
}

/// The ffmpeg command that turns MPEG-TS on stdin into JPEG images on stdout.
pub fn decoder_args(out: Output) -> Vec<String> {
    let vf = format!("fps={},scale=-2:'min({},ih)'", out.fps, out.max_height);
    [
        "-hide_banner", "-loglevel", "error", "-fflags", "nobuffer", "-flags", "low_delay", "-probesize", "65536",
        "-analyzeduration", "500000", "-f", "mpegts", "-i", "pipe:0", "-an", "-vf", &vf, "-c:v", "mjpeg", "-q:v",
        "7", "-f", "image2pipe", "pipe:1",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect()
}

struct Shared {
    stop: AtomicBool,
    frames: AtomicU64,
    stats: Mutex<StreamStats>,
}

/// One drone's receiver: a UDP socket, an ffmpeg decoder and the threads that move data between them.
pub struct Receiver {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl Receiver {
    /// Bind `port` and start receiving. `on_frame` gets each JPEG; returning false stops the receiver.
    pub fn start(
        callsign: &str,
        port: u16,
        out: Output,
        ffmpeg: &str,
        on_frame: impl FnMut(Vec<u8>) -> bool + Send + 'static,
    ) -> std::io::Result<Receiver> {
        let socket = UdpSocket::bind(("0.0.0.0", port))?;
        socket.set_read_timeout(Some(READ_TIMEOUT))?;
        let shared = Arc::new(Shared {
            stop: AtomicBool::new(false),
            frames: AtomicU64::new(0),
            stats: Mutex::new(StreamStats {
                callsign: callsign.to_string(),
                port,
                state: "waiting".into(),
                ..Default::default()
            }),
        });
        let sh = shared.clone();
        let ffmpeg = ffmpeg.to_string();
        let name = callsign.to_string();
        let thread = std::thread::Builder::new()
            .name(format!("stream-{name}"))
            .spawn(move || rx_loop(&name, socket, out, &ffmpeg, sh, on_frame))?;
        log::info!("stream {callsign}: listening on udp {port}");
        Ok(Receiver { shared, thread: Some(thread) })
    }

    pub fn stats(&self) -> StreamStats {
        self.shared.stats.lock().map(|s| s.clone()).unwrap_or_default()
    }

    /// Stop and wait for the threads (at most about one socket read timeout) so the port is free again.
    pub fn stop(mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

struct Decoder {
    child: Child,
    stdin: ChildStdin,
    reader: Option<JoinHandle<()>>,
}

impl Decoder {
    fn kill(mut self) {
        drop(self.stdin);
        let _ = self.child.kill();
        let _ = self.child.wait();
        if let Some(r) = self.reader.take() {
            let _ = r.join();
        }
    }
}

fn spawn_decoder(
    name: &str,
    ffmpeg: &str,
    out: Output,
    shared: &Arc<Shared>,
    on_frame: &Arc<Mutex<dyn FnMut(Vec<u8>) -> bool + Send>>,
) -> std::io::Result<Decoder> {
    let mut child = Command::new(ffmpeg)
        .args(decoder_args(out))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()?;
    let stdin = child.stdin.take().expect("stdin is piped");
    let mut stdout = child.stdout.take().expect("stdout is piped");
    let stderr = child.stderr.take().expect("stderr is piped");
    let (sh, cb) = (shared.clone(), on_frame.clone());
    let reader = std::thread::Builder::new().name(format!("stream-{name}-out")).spawn(move || {
        let mut split = JpegSplitter::default();
        let mut buf = vec![0u8; 64 * 1024];
        while let Ok(n) = stdout.read(&mut buf) {
            if n == 0 {
                break;
            }
            for jpeg in split.push(&buf[..n]) {
                sh.frames.fetch_add(1, Ordering::Relaxed);
                let keep = cb.lock().map(|mut f| f(jpeg)).unwrap_or(false);
                if !keep {
                    sh.stop.store(true, Ordering::Relaxed);
                    return;
                }
            }
        }
    })?;
    let (sh, n) = (shared.clone(), name.to_string());
    std::thread::Builder::new().name(format!("stream-{name}-err")).spawn(move || {
        for line in BufReader::new(stderr).lines().map_while(Result::ok) {
            log::warn!("stream {n} decoder: {line}");
            if let Ok(mut s) = sh.stats.lock() {
                s.error = Some(line);
            }
        }
    })?;
    Ok(Decoder { child, stdin, reader: Some(reader) })
}

fn rx_loop(
    name: &str,
    socket: UdpSocket,
    out: Output,
    ffmpeg: &str,
    shared: Arc<Shared>,
    on_frame: impl FnMut(Vec<u8>) -> bool + Send + 'static,
) {
    let on_frame: Arc<Mutex<dyn FnMut(Vec<u8>) -> bool + Send>> = Arc::new(Mutex::new(on_frame));
    let mut decoder: Option<Decoder> = None;
    let mut retry_at = Instant::now();
    let mut buf = vec![0u8; 65536];
    let (mut win_start, mut win_bytes, mut win_frames) = (Instant::now(), 0u64, 0u64);
    let mut last_packet: Option<Instant> = None;
    let mut source: Option<SocketAddr> = None;
    while !shared.stop.load(Ordering::Relaxed) {
        if decoder.is_none() && Instant::now() >= retry_at {
            match spawn_decoder(name, ffmpeg, out, &shared, &on_frame) {
                Ok(d) => decoder = Some(d),
                Err(e) => {
                    log::error!("stream {name}: cannot start {ffmpeg}: {e}");
                    set_error(&shared, format!("cannot start {ffmpeg}: {e}"));
                    retry_at = Instant::now() + DECODER_MISSING_RETRY;
                }
            }
        }
        match socket.recv_from(&mut buf) {
            Ok((n, from)) => {
                win_bytes += n as u64;
                last_packet = Some(Instant::now());
                if source != Some(from) {
                    log::info!("stream {name}: packets from {from}");
                    source = Some(from);
                }
                if let Some(d) = decoder.as_mut() {
                    if let Err(e) = d.stdin.write_all(&buf[..n]) {
                        log::warn!("stream {name}: decoder input closed ({e}); restarting it");
                        set_error(&shared, format!("decoder stopped: {e}"));
                        if let Some(d) = decoder.take() {
                            d.kill();
                        }
                        retry_at = Instant::now() + DECODER_RETRY;
                    }
                }
            }
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(e) => {
                log::warn!("stream {name}: receive failed: {e}");
                std::thread::sleep(READ_TIMEOUT);
            }
        }
        if let Some(d) = decoder.as_mut() {
            if let Ok(Some(status)) = d.child.try_wait() {
                log::warn!("stream {name}: decoder exited ({status}); restarting it");
                if let Some(d) = decoder.take() {
                    d.kill();
                }
                retry_at = Instant::now() + DECODER_RETRY;
            }
        }
        let elapsed = win_start.elapsed();
        if elapsed >= STATS_EVERY {
            let frames = shared.frames.load(Ordering::Relaxed);
            let secs = elapsed.as_secs_f64();
            if let Ok(mut s) = shared.stats.lock() {
                s.rx_kbps = (win_bytes as f64 * 8.0 / 1000.0 / secs * 10.0).round() / 10.0;
                s.fps = ((frames - win_frames) as f64 / secs * 10.0).round() / 10.0;
                s.last_packet_age_s = last_packet.map(|t| (t.elapsed().as_secs_f64() * 10.0).round() / 10.0);
                s.source = source.map(|a| a.to_string());
                s.state = match (last_packet, decoder.is_some()) {
                    (_, false) => "error",
                    (None, true) => "waiting",
                    (Some(t), true) if t.elapsed() > Duration::from_secs(2) => "stalled",
                    (Some(_), true) if s.fps > 0.0 => "live",
                    _ => "waiting",
                }
                .into();
                if s.state == "live" {
                    s.error = None;
                }
            }
            (win_start, win_bytes, win_frames) = (Instant::now(), 0, frames);
        }
    }
    if let Some(d) = decoder.take() {
        d.kill();
    }
    log::info!("stream {name}: closed");
}

fn set_error(shared: &Shared, msg: String) {
    if let Ok(mut s) = shared.stats.lock() {
        s.error = Some(msg);
        s.state = "error".into();
    }
}

// ------------------------------------------------------------------------------------------ Tauri commands

/// All open receivers, by callsign.
pub struct StreamHub {
    base_port: u16,
    receivers: Mutex<HashMap<String, Receiver>>,
}

impl StreamHub {
    /// `RS_VIDEO_BASE_PORT` (1024-65000) or 5600.
    pub fn from_env() -> StreamHub {
        let base_port = match std::env::var("RS_VIDEO_BASE_PORT") {
            Err(_) => DEFAULT_BASE_PORT,
            Ok(v) => match v.parse::<u16>() {
                Ok(p) if (1024..=65000).contains(&p) => p,
                _ => {
                    log::error!("RS_VIDEO_BASE_PORT={v:?} is not a port in 1024-65000; using {DEFAULT_BASE_PORT}");
                    DEFAULT_BASE_PORT
                }
            },
        };
        StreamHub { base_port, receivers: Mutex::new(HashMap::new()) }
    }

    fn take(&self, callsign: &str) -> Option<Receiver> {
        self.receivers.lock().ok()?.remove(callsign)
    }
}

fn valid_callsign(c: &str) -> bool {
    !c.is_empty() && c.len() <= 16 && c.chars().all(|ch| ch.is_ascii_alphanumeric() || ch == '-' || ch == '_')
}

/// Start (or restart with new output settings) the receiver for one drone. Returns its UDP port.
#[tauri::command]
pub async fn stream_open(
    hub: State<'_, Arc<StreamHub>>,
    callsign: String,
    sysid: u8,
    max_height: u32,
    fps: u32,
    on_frame: Channel<InvokeResponseBody>,
) -> Result<u16, String> {
    if !valid_callsign(&callsign) || sysid == 0 {
        return Err(format!("invalid stream request for {callsign:?} sysid {sysid}"));
    }
    let out = Output { max_height: max_height.clamp(90, 1080), fps: fps.clamp(1, 30) };
    let port = hub.base_port.checked_add(u16::from(sysid)).ok_or("stream port out of range")?;
    let hub = hub.inner().clone();
    tauri::async_runtime::spawn_blocking(move || {
        if let Some(old) = hub.take(&callsign) {
            old.stop();
        }
        let rx = Receiver::start(&callsign, port, out, "ffmpeg", move |jpeg| {
            on_frame.send(InvokeResponseBody::Raw(jpeg)).is_ok()
        })
        .map_err(|e| format!("cannot listen on udp {port} for {callsign}: {e}"))?;
        hub.receivers.lock().map_err(|_| "stream table poisoned".to_string())?.insert(callsign, rx);
        Ok(port)
    })
    .await
    .map_err(|e| e.to_string())?
}

/// Stop the receiver for one drone (no-op if it is not open).
#[tauri::command]
pub async fn stream_close(hub: State<'_, Arc<StreamHub>>, callsign: String) -> Result<(), String> {
    let hub = hub.inner().clone();
    tauri::async_runtime::spawn_blocking(move || {
        if let Some(rx) = hub.take(&callsign) {
            rx.stop();
        }
    })
    .await
    .map_err(|e| e.to_string())
}

/// Link and decoder stats of every open receiver.
#[tauri::command]
pub fn stream_stats(hub: State<'_, Arc<StreamHub>>) -> Vec<StreamStats> {
    hub.receivers.lock().map(|m| m.values().map(Receiver::stats).collect()).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    const A: &[u8] = &[0xFF, 0xD8, 1, 2, 0xFF, 0xD9];
    const B: &[u8] = &[0xFF, 0xD8, 3, 0xFF, 0x00, 0xFF, 0xD9];

    #[test]
    fn whole_images_in_one_chunk_are_split() {
        let mut s = JpegSplitter::default();

        let out = s.push(&[A, B].concat());

        assert_eq!(out, vec![A.to_vec(), B.to_vec()]);
    }

    #[test]
    fn image_split_across_chunks_is_reassembled() {
        let mut s = JpegSplitter::default();

        let first = s.push(&A[..3]);
        let second = s.push(&A[3..]);

        assert_eq!((first.len(), second), (0, vec![A.to_vec()]));
    }

    #[test]
    fn bytes_before_the_first_image_are_dropped() {
        let mut s = JpegSplitter::default();

        let out = s.push(&[&[9, 9, 9][..], A].concat());

        assert_eq!(out, vec![A.to_vec()]);
    }

    #[test]
    fn unfinished_image_is_dropped_past_the_size_limit() {
        let mut s = JpegSplitter::default();
        s.push(&[0xFF, 0xD8]);

        s.push(&vec![0u8; MAX_JPEG_BYTES]);

        assert!(s.buf.is_empty());
    }

    #[test]
    fn decoder_scales_down_to_the_requested_height_and_rate() {
        let args = decoder_args(Output { max_height: 240, fps: 8 });

        assert!(args.contains(&"fps=8,scale=-2:'min(240,ih)'".to_string()));
        assert_eq!(&args[args.len() - 2..], ["image2pipe", "pipe:1"]);
    }

    #[test]
    fn callsigns_are_checked() {
        assert!(valid_callsign("S1") && valid_callsign("D-2_a"));
        assert!(!valid_callsign("") && !valid_callsign("a b") && !valid_callsign("x/../y"));
    }

    /// Real ffmpeg on both ends: a test pattern sent to a port arrives as JPEG frames. Needs ffmpeg on PATH.
    #[test]
    #[ignore = "needs ffmpeg; run with `pixi run ui-test-video`"]
    fn receiver_turns_a_udp_stream_into_jpeg_frames() {
        let port = 25611;
        let frames = Arc::new(AtomicU64::new(0));
        let f = frames.clone();
        let rx = Receiver::start("T1", port, Output { max_height: 180, fps: 10 }, "ffmpeg", move |jpeg| {
            assert_eq!(&jpeg[..2], &[0xFF, 0xD8]);
            f.fetch_add(1, Ordering::Relaxed);
            true
        })
        .expect("bind");
        let mut sender = Command::new("ffmpeg")
            .args(["-hide_banner", "-loglevel", "error", "-nostdin", "-re", "-f", "lavfi", "-i",
                   "testsrc2=size=320x240:rate=15", "-t", "4", "-c:v", "libx264", "-preset", "ultrafast",
                   "-tune", "zerolatency", "-g", "15", "-bf", "0", "-f", "mpegts", "-flush_packets", "1"])
            .arg(format!("udp://127.0.0.1:{port}?pkt_size=1316"))
            .spawn()
            .expect("ffmpeg sender");
        std::thread::sleep(Duration::from_millis(3000));
        let live = rx.stats(); // mid-stream: the last 1 s window had packets and frames
        sender.wait().expect("sender ran");
        std::thread::sleep(Duration::from_millis(500));

        rx.stop();

        assert!(frames.load(Ordering::Relaxed) >= 15, "frames {}", frames.load(Ordering::Relaxed));
        assert!(live.state == "live" && live.rx_kbps > 0.0 && live.fps > 0.0 && live.source.is_some(), "{live:?}");
    }
}
