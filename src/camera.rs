//! Camera service: runs `rpicam-vid | ffmpeg` and publishes H.264 to MediaMTX over RTSP.
//!
//! rpicam-vid captures raw YUV420 and ffmpeg encodes it with libx264 (the Pi 5 has no
//! hardware H.264 encoder), Constrained Baseline with no B-frames, as low-latency as x264 goes.
//! The pipeline is restarted if either process dies or stalls, and both are stopped on
//! exit, Ctrl+C or SIGTERM. Status goes to `STATUS_FILE` for the robot dashboard.

use std::collections::VecDeque;
use std::fs;
use std::io::{BufRead, BufReader, Read};
use std::os::unix::process::CommandExt;
use std::process::{Child, Command, ExitCode, ExitStatus, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::thread::{self, sleep};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};

/// Read by the telemetry server.
pub const STATUS_FILE: &str = "/tmp/picrawler-camera.json";
const OVERLAY_FILE: &str = "/tmp/picrawler-camera-overlay.txt";
const FONT: &str = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf";
const DEFAULT_URL: &str = "rtsp://127.0.0.1:8554/cam";
/// `--debug-tcp` output for ffplay, instead of publishing to MediaMTX.
const DEBUG_TCP_URL: &str = "tcp://0.0.0.0:8888?listen=1";
/// The full IMX415 sensor; every preset reads all of it (same field of view) and the ISP scales.
const SENSOR_MODE: &str = "3864:2192:10:P";
/// Fastest whole-number frame rate of `SENSOR_MODE` (44.86 fps); no preset may exceed it.
const MAX_FULL_FOV_FPS: u32 = 44;
/// Exit code for "no camera": systemd must not restart for this (RestartPreventExitStatus).
const EXIT_NO_CAMERA: u8 = 3;
const ENCODER_NICE: i32 = 5;
const LOG_EVERY: Duration = Duration::from_secs(10);
/// No ffmpeg progress for this long means the pipeline is stuck.
const STALL_AFTER: Duration = Duration::from_secs(10);
/// How long a new pipeline may take to encode its first frame (camera start-up).
const FIRST_FRAME_WITHIN: Duration = Duration::from_secs(20);
/// A pipeline that ran this long resets the restart backoff.
const STABLE_AFTER: Duration = Duration::from_secs(60);
const MAX_BACKOFF: Duration = Duration::from_secs(30);

#[derive(Clone, Copy, Debug)]
pub struct Preset {
    pub name: &'static str,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub bitrate_mbps: u32,
    /// Keyframe interval in frames.
    pub gop: u32,
}

/// The first preset is the default.
pub const PRESETS: [Preset; 2] = [
    Preset { name: "1080p", width: 1920, height: 1080, fps: 44, bitrate_mbps: 8, gop: 44 },
    Preset { name: "4k", width: 3840, height: 2160, fps: 22, bitrate_mbps: 25, gop: 22 },
];

const _: () = {
    let mut i = 0;
    while i < PRESETS.len() {
        assert!(PRESETS[i].fps <= MAX_FULL_FOV_FPS, "preset fps exceeds the full-FOV sensor maximum");
        i += 1;
    }
};

impl Preset {
    fn describe(&self) -> String {
        format!(
            "{}x{} @ {} fps, {} Mbps, GOP {}",
            self.width, self.height, self.fps, self.bitrate_mbps, self.gop
        )
    }
}

/// What the dashboard sees in `STATUS_FILE`.
#[derive(Serialize, Deserialize, Default, Clone)]
pub struct Status {
    pub state: String,
    pub preset: String,
    pub width: u32,
    pub height: u32,
    pub target_fps: u32,
    pub fps: Option<f64>,
    pub speed: Option<f64>,
    pub behind_s: Option<f64>,
    pub frames: u64,
    pub restarts: u32,
    pub updated_unix: f64,
}

fn usage() -> String {
    let names: Vec<&str> = PRESETS.iter().map(|p| p.name).collect();
    let presets: String = PRESETS
        .iter()
        .enumerate()
        .map(|(i, p)| format!("\n    {:<8}{}{}", p.name, p.describe(), if i == 0 { " (default)" } else { "" }))
        .collect();
    format!(
        "\
Usage: rob314-picrawler camera [OPTIONS]

Streams the camera to MediaMTX (watch at http://<pi>:8889/cam). Ctrl+C stops it.

Options:
  --preset NAME       one of:{presets}
  --fps-overlay       draw measured fps/speed on the video (costs CPU)
  --no-fps-overlay
  --url URL           RTSP publish URL (default {DEFAULT_URL})
  --debug-tcp         serve MPEG-TS on {DEBUG_TCP_URL} for ffplay instead of
                      publishing to MediaMTX (one viewer; waits for it to connect)
  -h, --help

Environment (used by the systemd unit; options override them):
  PICRAWLER_CAMERA_PRESET={}
  PICRAWLER_CAMERA_FPS_OVERLAY=0|1",
        names.join("|")
    )
}

/// Where the encoder sends the stream.
#[derive(Clone)]
enum Output {
    Rtsp(String),
    DebugTcp,
}

impl Output {
    fn describe(&self) -> String {
        match self {
            Output::Rtsp(url) => format!("publishing to {url}"),
            Output::DebugTcp => format!("serving MPEG-TS for ffplay on {DEBUG_TCP_URL}"),
        }
    }
}

struct Args {
    preset: Preset,
    overlay: bool,
    output: Output,
}

fn find_preset(name: &str) -> Result<Preset> {
    let name = name.trim().to_ascii_lowercase();
    PRESETS.into_iter().find(|p| p.name == name).with_context(|| {
        let names: Vec<&str> = PRESETS.iter().map(|p| p.name).collect();
        format!("unknown preset {name:?} (expected {})", names.join(" or "))
    })
}

fn parse_args(args: &[String]) -> Result<Option<Args>> {
    let env = |k: &str| std::env::var(k).ok().filter(|v| !v.trim().is_empty());
    let mut parsed = Args {
        preset: match env("PICRAWLER_CAMERA_PRESET") {
            Some(name) => find_preset(&name)?,
            None => PRESETS[0],
        },
        overlay: env("PICRAWLER_CAMERA_FPS_OVERLAY").is_some_and(|v| matches!(v.trim(), "1" | "true" | "yes")),
        output: Output::Rtsp(DEFAULT_URL.into()),
    };
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "-h" | "--help" => return Ok(None),
            "--preset" => parsed.preset = find_preset(it.next().map(String::as_str).unwrap_or_default())?,
            "--fps-overlay" => parsed.overlay = true,
            "--no-fps-overlay" => parsed.overlay = false,
            "--url" => parsed.output = Output::Rtsp(it.next().cloned().context("--url needs a value")?),
            "--debug-tcp" => parsed.output = Output::DebugTcp,
            s => bail!("unknown camera option {s:?}"),
        }
    }
    Ok(Some(parsed))
}

/// Entry point for `rob314-picrawler camera`.
pub fn main(args: &[String]) -> ExitCode {
    let args = match parse_args(args) {
        Ok(Some(a)) => a,
        Ok(None) => {
            println!("{}", usage());
            return ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("error: {e:#}\n\n{}", usage());
            return ExitCode::FAILURE;
        }
    };

    let stop = Arc::new(AtomicBool::new(false));
    let handler_stop = stop.clone();
    if let Err(e) = ctrlc::set_handler(move || handler_stop.store(true, Ordering::Relaxed)) {
        eprintln!("warning: couldn't install signal handler: {e}");
    }

    match check_camera() {
        Ok(true) => {}
        Ok(false) => return ExitCode::from(EXIT_NO_CAMERA),
        Err(e) => {
            eprintln!("error: {e:#}");
            return ExitCode::from(EXIT_NO_CAMERA);
        }
    }

    let result = Supervisor::new(args, stop).run();
    let _ = fs::remove_file(STATUS_FILE);
    let _ = fs::remove_file(OVERLAY_FILE);
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e:#}");
            ExitCode::FAILURE
        }
    }
}

/// Is a camera attached? CSI cameras aren't hot-pluggable, so a missing one is fatal.
/// Logs `rpicam-hello --list-cameras` when there isn't one.
fn check_camera() -> Result<bool> {
    let out = Command::new("rpicam-hello")
        .args(["--list-cameras", "-n"])
        .output()
        .context("running rpicam-hello (is rpicam-apps installed?)")?;
    let text = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    let found = text.lines().any(|l| {
        let l = l.trim_start();
        l.split_once(" : ").is_some_and(|(n, _)| n.parse::<u32>().is_ok())
    });
    if !found {
        eprintln!("error: no camera detected. `rpicam-hello --list-cameras` said:\n{}", text.trim_end());
        eprintln!("Check the ribbon cable and the dtoverlay in /boot/firmware/config.txt, then reboot (CSI cameras are not hot-pluggable).");
    }
    Ok(found)
}

/// Run a child with its niceness raised by `nice`, killed if this process dies.
fn guarded(cmd: &mut Command, nice: i32) -> &mut Command {
    // SAFETY: only async-signal-safe libc calls between fork and exec.
    unsafe {
        cmd.pre_exec(move || {
            libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM);
            if nice != 0 {
                libc::nice(nice);
            }
            Ok(())
        })
    }
}

fn signal(child: &Child, sig: i32) {
    // SAFETY: plain kill(2) on a pid we own and haven't reaped yet.
    unsafe {
        libc::kill(child.id() as i32, sig);
    }
}

/// Wait up to `timeout` for `child` to exit.
fn wait_for(child: &mut Child, timeout: Duration) -> Option<ExitStatus> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Ok(Some(status)) = child.try_wait() {
            return Some(status);
        }
        if Instant::now() >= deadline {
            return None;
        }
        sleep(Duration::from_millis(50));
    }
}

/// One `-progress` block from ffmpeg.
#[derive(Default, Clone, Copy)]
struct Progress {
    frame: u64,
    fps: Option<f64>,
    speed: Option<f64>,
    out_time_s: Option<f64>,
}

/// Forward a child's stderr to ours, line by line, keeping the last few lines for error reports.
fn forward_stderr(src: impl Read + Send + 'static, prefix: &'static str, tail: Arc<Mutex<VecDeque<String>>>) {
    thread::spawn(move || {
        for line in BufReader::new(src).lines().map_while(Result::ok) {
            if line.trim().is_empty() {
                continue;
            }
            eprintln!("[{prefix}] {line}");
            let mut t = tail.lock().unwrap();
            if t.len() == 20 {
                t.pop_front();
            }
            t.push_back(line);
        }
    });
}

/// Parse ffmpeg's `-progress pipe:1` output into one `Progress` per block.
fn read_progress(src: impl Read + Send + 'static) -> Receiver<Progress> {
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let mut p = Progress::default();
        for line in BufReader::new(src).lines().map_while(Result::ok) {
            let Some((key, value)) = line.split_once('=') else { continue };
            let value = value.trim();
            match key {
                "frame" => p.frame = value.parse().unwrap_or(p.frame),
                "fps" => p.fps = value.parse().ok(),
                "speed" => p.speed = value.trim_end_matches('x').parse().ok(),
                "out_time_us" => p.out_time_s = value.parse::<f64>().ok().map(|us| us / 1e6),
                "progress" if tx.send(p).is_err() => return,
                _ => {}
            }
        }
    });
    rx
}

struct Pipeline {
    camera: Child,
    encoder: Child,
    progress: Receiver<Progress>,
    camera_log: Arc<Mutex<VecDeque<String>>>,
    encoder_log: Arc<Mutex<VecDeque<String>>>,
}

impl Pipeline {
    fn start(args: &Args) -> Result<Self> {
        let p = args.preset;
        let (w, h, fps, gop) = (p.width.to_string(), p.height.to_string(), p.fps.to_string(), p.gop.to_string());

        let mut camera = guarded(Command::new("rpicam-vid").args([
            "-t", "0", "-n", "-v", "0",
            "--mode", SENSOR_MODE,
            "--width", &w, "--height", &h, "--framerate", &fps,
            "--codec", "yuv420", "-o", "-",
        ]), 0)
        .env("LIBCAMERA_LOG_LEVELS", "*:WARN")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .context("starting rpicam-vid")?;
        let frames = camera.stdout.take().unwrap();

        let bitrate = format!("{}M", p.bitrate_mbps);
        let mut ffmpeg_args: Vec<String> = [
            "-hide_banner", "-loglevel", "warning", "-nostats", "-progress", "pipe:1",
            "-f", "rawvideo", "-pix_fmt", "yuv420p", "-s", &format!("{w}x{h}"), "-r", &fps, "-i", "-",
        ]
        .map(String::from)
        .to_vec();
        if args.overlay {
            let size = p.height / 30;
            ffmpeg_args.extend([
                "-vf".into(),
                format!(
                    "drawtext=fontfile={FONT}:textfile={OVERLAY_FILE}:reload=1:x={size}:y={size}:\
                     fontsize={size}:fontcolor=white:box=1:boxcolor=black@0.5:boxborderw={}",
                    size / 3
                ),
            ]);
        }
        ffmpeg_args.extend(
            [
                "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency",
                // Constrained Baseline, no B-frames: what browsers' WebRTC decoders expect.
                "-profile:v", "baseline", "-bf", "0", "-pix_fmt", "yuv420p",
                "-b:v", &bitrate, "-maxrate", &bitrate, "-bufsize", &bitrate,
                "-g", &gop,
            ]
            .map(String::from),
        );
        ffmpeg_args.extend(
            match &args.output {
                Output::Rtsp(url) => ["-f", "rtsp", "-rtsp_transport", "tcp", url],
                Output::DebugTcp => ["-f", "mpegts", DEBUG_TCP_URL, "", ""],
            }
            .into_iter()
            .filter(|a| !a.is_empty())
            .map(String::from),
        );

        let encoder = guarded(Command::new("ffmpeg").args(&ffmpeg_args), ENCODER_NICE)
            .stdin(Stdio::from(frames))
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn();
        let mut encoder = match encoder {
            Ok(e) => e,
            Err(e) => {
                signal(&camera, libc::SIGKILL);
                let _ = camera.wait();
                return Err(e).context("starting ffmpeg");
            }
        };

        let camera_log = Arc::default();
        let encoder_log = Arc::default();
        forward_stderr(camera.stderr.take().unwrap(), "rpicam-vid", Arc::clone(&camera_log));
        forward_stderr(encoder.stderr.take().unwrap(), "ffmpeg", Arc::clone(&encoder_log));
        let progress = read_progress(encoder.stdout.take().unwrap());
        Ok(Self { camera, encoder, progress, camera_log, encoder_log })
    }

    /// Which process has died, if any.
    fn exited(&mut self) -> Option<String> {
        let describe = |name: &str, s: ExitStatus, log: &Mutex<VecDeque<String>>| {
            let tail = log.lock().unwrap().iter().rev().take(3).rev().cloned().collect::<Vec<_>>().join(" | ");
            format!("{name} exited ({s}){}", if tail.is_empty() { String::new() } else { format!(": {tail}") })
        };
        if let Ok(Some(s)) = self.camera.try_wait() {
            return Some(describe("rpicam-vid", s, &self.camera_log));
        }
        if let Ok(Some(s)) = self.encoder.try_wait() {
            return Some(describe("ffmpeg", s, &self.encoder_log));
        }
        None
    }

    fn camera_busy(&self) -> bool {
        self.camera_log.lock().unwrap().iter().any(|l| l.contains("busy") || l.contains("acquire"))
    }

    /// Stop the camera first so ffmpeg sees end-of-input and closes the RTSP session cleanly.
    fn stop(mut self) {
        signal(&self.camera, libc::SIGINT);
        if wait_for(&mut self.camera, Duration::from_secs(3)).is_none() {
            signal(&self.camera, libc::SIGKILL);
            let _ = self.camera.wait();
        }
        if wait_for(&mut self.encoder, Duration::from_secs(2)).is_none() {
            signal(&self.encoder, libc::SIGTERM);
            if wait_for(&mut self.encoder, Duration::from_secs(2)).is_none() {
                signal(&self.encoder, libc::SIGKILL);
                let _ = self.encoder.wait();
            }
        }
    }
}

struct Supervisor {
    args: Args,
    stop: Arc<AtomicBool>,
    status: Status,
}

impl Supervisor {
    fn new(args: Args, stop: Arc<AtomicBool>) -> Self {
        let p = args.preset;
        let status = Status {
            preset: p.name.into(),
            width: p.width,
            height: p.height,
            target_fps: p.fps,
            ..Default::default()
        };
        Self { args, stop, status }
    }

    fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    fn publish_status(&mut self, state: &str) {
        self.status.state = state.into();
        self.status.updated_unix = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0);
        if let Ok(json) = serde_json::to_vec(&self.status) {
            write_atomic(STATUS_FILE, &json);
        }
        if self.args.overlay {
            let text = match (self.status.fps, self.status.speed) {
                (Some(fps), Some(speed)) => format!("{fps:.1} fps  {speed:.2}x"),
                _ => "-- fps".into(),
            };
            write_atomic(OVERLAY_FILE, text.as_bytes());
        }
    }

    fn run(&mut self) -> Result<()> {
        let p = self.args.preset;
        println!(
            "camera: preset {} ({}), fps overlay {}, {}",
            p.name,
            p.describe(),
            if self.args.overlay { "on" } else { "off" },
            self.args.output.describe()
        );
        let mut backoff = Duration::from_secs(1);
        loop {
            self.status.fps = None;
            self.status.speed = None;
            self.status.behind_s = None;
            self.status.frames = 0;
            self.publish_status("starting");
            let pipeline = Pipeline::start(&self.args)?;
            let started = Instant::now();
            let reason = self.watch(pipeline);
            let Some(reason) = reason else { return Ok(()) };

            eprintln!("camera: pipeline stopped: {reason}");
            if !check_camera()? {
                bail!("camera disappeared");
            }
            if started.elapsed() >= STABLE_AFTER {
                backoff = Duration::from_secs(1);
            }
            self.status.restarts += 1;
            self.publish_status("restarting");
            eprintln!("camera: restarting in {}s (restart #{})", backoff.as_secs(), self.status.restarts);
            let until = Instant::now() + backoff;
            while Instant::now() < until {
                if self.stopped() {
                    return Ok(());
                }
                sleep(Duration::from_millis(100));
            }
            backoff = (backoff * 2).min(MAX_BACKOFF);
        }
    }

    /// Supervise one pipeline until it fails (returns why) or we're asked to stop (returns None).
    fn watch(&mut self, mut pipeline: Pipeline) -> Option<String> {
        let started = Instant::now();
        // When the encoder last produced a new frame; None until its first one.
        let mut last_progress: Option<Instant> = None;
        let mut last_log = Instant::now();
        let streaming_state = match self.args.output {
            Output::Rtsp(_) => "streaming",
            Output::DebugTcp => "debug-tcp",
        };
        // (wall clock, encoded media time) at the first progress report, to measure drift.
        let mut origin: Option<(Instant, f64)> = None;
        let mut slow_reports = 0;

        let reason = loop {
            if self.stopped() {
                println!("camera: stopping");
                pipeline.stop();
                return None;
            }
            if let Some(reason) = pipeline.exited() {
                let busy = pipeline.camera_busy();
                pipeline.stop();
                break if busy {
                    format!("{reason} (camera in use by another process? only one may open it)")
                } else {
                    reason
                };
            }
            match last_progress {
                Some(at) if at.elapsed() > STALL_AFTER => {
                    pipeline.stop();
                    break format!("no frames encoded for {}s", STALL_AFTER.as_secs());
                }
                // In debug-tcp mode ffmpeg waits, legitimately, until ffplay connects.
                None if matches!(self.args.output, Output::Rtsp(_)) && started.elapsed() > FIRST_FRAME_WITHIN => {
                    pipeline.stop();
                    break format!("no frames encoded within {}s of starting", FIRST_FRAME_WITHIN.as_secs());
                }
                _ => {}
            }

            match pipeline.progress.recv_timeout(Duration::from_millis(200)) {
                Ok(p) => {
                    if p.frame > self.status.frames {
                        last_progress = Some(Instant::now());
                    }
                    self.status.frames = p.frame;
                    self.status.fps = p.fps;
                    self.status.speed = p.speed;
                    if let Some(t) = p.out_time_s.filter(|t| *t > 0.0) {
                        let (wall0, t0) = *origin.get_or_insert((Instant::now(), t));
                        self.status.behind_s = Some(wall0.elapsed().as_secs_f64() - (t - t0));
                    }
                    self.publish_status(streaming_state);
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => sleep(Duration::from_millis(200)),
            }

            if last_log.elapsed() >= LOG_EVERY && self.status.fps.is_some() {
                last_log = Instant::now();
                let s = &self.status;
                let fmt = |v: Option<f64>, d: usize| v.map_or("n/a".into(), |v| format!("{v:.d$}"));
                println!(
                    "camera: speed={}x fps={} frames={} behind={}s up={}s",
                    fmt(s.speed, 3), fmt(s.fps, 1), s.frames, fmt(s.behind_s, 2), started.elapsed().as_secs()
                );
                // A live source can't encode faster than real time, so ~1.0x is healthy;
                // a growing `behind` means latency is building up.
                let slow = s.speed.is_some_and(|v| v < 0.98) || s.behind_s.is_some_and(|b| b > 1.0);
                slow_reports = if slow { slow_reports + 1 } else { 0 };
                if slow_reports >= 3 {
                    eprintln!(
                        "camera: WARNING encoder is not keeping up (speed {}x, {}s behind); \
                         latency will grow. Try a smaller preset or turn off the fps overlay.",
                        fmt(s.speed, 3), fmt(s.behind_s, 2)
                    );
                }
            }
        };
        Some(reason)
    }
}

fn write_atomic(path: &str, bytes: &[u8]) {
    let tmp = format!("{path}.tmp");
    if fs::write(&tmp, bytes).is_ok() {
        let _ = fs::rename(&tmp, path);
    }
}

/// The camera service's latest status, if it's running and has written one recently.
pub fn read_status() -> Option<Status> {
    let status: Status = serde_json::from_slice(&fs::read(STATUS_FILE).ok()?).ok()?;
    let now = SystemTime::now().duration_since(UNIX_EPOCH).ok()?.as_secs_f64();
    (now - status.updated_unix < 5.0).then_some(status)
}
