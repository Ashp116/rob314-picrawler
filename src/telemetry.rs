//! Live telemetry shared between the motion loop and a small HTTP server for the dashboard.

use std::collections::VecDeque;
use std::fs;
use std::io::Read;
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Result, anyhow};
use serde::Serialize;
use serde_json::json;
use tiny_http::{Header, Method, Request, Response, Server};

use crate::camera;
use crate::control;
use crate::picrawler::FrameInfo;

const DASHBOARD: &str = include_str!("../web/index.html");
const PUSHUP_Z: f64 = -75.9;

#[derive(Serialize)]
pub struct Telemetry {
    pub mode: &'static str,
    pub action: Option<String>,
    pub cycle: usize,
    pub cycles: usize,
    pub speed: f64,
    pub support: u8,
    pub frames: u64,
    pub limited_frames: u64,
    pub last_limited: bool,
    pub servos: [f64; 12],
    pub offsets: [f64; 12],
    pub legs: [[f64; 3]; 4],
    pub battery_v: Option<f64>,
    /// Push-up reps seen since start (or the last reset).
    pub pushups: u64,
    #[serde(skip)]
    started: Instant,
    #[serde(skip)]
    frame_times: VecDeque<Instant>,
    #[serde(skip)]
    pushup_down: bool,
}

pub type Shared = Arc<Mutex<Telemetry>>;

impl Telemetry {
    pub fn new(mode: &'static str, offsets: [f64; 12]) -> Shared {
        Arc::new(Mutex::new(Self {
            mode,
            action: None,
            cycle: 0,
            cycles: 0,
            speed: 0.0,
            support: 0,
            frames: 0,
            limited_frames: 0,
            last_limited: false,
            servos: [0.0; 12],
            offsets,
            legs: [[60.0, 0.0, -30.0]; 4],
            battery_v: None,
            pushups: 0,
            started: Instant::now(),
            frame_times: VecDeque::new(),
            pushup_down: false,
        }))
    }

    pub fn record_frame(&mut self, f: &FrameInfo) {
        self.servos = *f.targets;
        self.legs = *f.coords;
        self.support = f.support;
        self.last_limited = f.limited;
        self.frames += 1;
        if f.limited {
            self.limited_frames += 1;
        }
        // The "push up" gait's down frame puts both front feet at Z_PUSH (-76 mm).
        let down = f.coords[0][2] <= PUSHUP_Z && f.coords[1][2] <= PUSHUP_Z;
        if down && !self.pushup_down {
            self.pushups += 1;
        }
        self.pushup_down = down;
        let now = Instant::now();
        self.frame_times.push_back(now);
        while self.frame_times.front().is_some_and(|t| now - *t > Duration::from_secs(1)) {
            self.frame_times.pop_front();
        }
    }

    fn to_json(&self) -> serde_json::Value {
        let now = Instant::now();
        let fps = self.frame_times.iter().filter(|t| now - **t <= Duration::from_secs(1)).count();
        let mut v = serde_json::to_value(self).unwrap_or_default();
        v["uptime_s"] = json!(self.started.elapsed().as_secs_f64());
        v["fps"] = json!(fps);
        v["system"] = system_stats();
        v["camera"] = json!(camera::read_status());
        v["services"] = service_states();
        v
    }
}

/// Units the camera depends on, shown on the dashboard so a reboot can be checked from the browser.
const SERVICES: [&str; 2] = ["mediamtx.service", "picrawler-camera.service"];
const SERVICES_REFRESH: Duration = Duration::from_secs(2);

fn uptime_s() -> Option<f64> {
    fs::read_to_string("/proc/uptime").ok()?.split_whitespace().next()?.parse().ok()
}

/// State of `SERVICES` from `systemctl show`, cached so polling the dashboard doesn't spawn systemctl each time.
fn service_states() -> serde_json::Value {
    static CACHE: Mutex<Option<(Instant, serde_json::Value)>> = Mutex::new(None);
    let mut cache = CACHE.lock().unwrap();
    if let Some((at, v)) = cache.as_ref()
        && at.elapsed() < SERVICES_REFRESH
    {
        return v.clone();
    }

    let uptime = uptime_s();
    let out = Command::new("systemctl")
        .args(["show", "-p", "Id,LoadState,ActiveState,SubState,UnitFileState,ActiveEnterTimestampMonotonic"])
        .args(SERVICES)
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).into_owned());
    let units: Vec<serde_json::Value> = out
        .as_deref()
        .unwrap_or_default()
        .split("\n\n")
        .filter_map(|block| {
            let field = |k: &str| {
                block.lines().find_map(|l| l.strip_prefix(k)?.strip_prefix('=')).map(str::to_string)
            };
            let id = field("Id")?;
            let entered_us = field("ActiveEnterTimestampMonotonic").and_then(|v| v.parse::<f64>().ok());
            let active = field("ActiveState");
            let active_for_s = match (active.as_deref(), uptime, entered_us) {
                (Some("active"), Some(up), Some(us)) if us > 0.0 => Some(up - us / 1e6),
                _ => None,
            };
            Some(json!({
                "id": id,
                "installed": field("LoadState").as_deref() == Some("loaded"),
                "active": active,
                "sub": field("SubState"),
                "enabled": field("UnitFileState"),
                "active_for_s": active_for_s,
            }))
        })
        .collect();
    let v = json!({ "boot_uptime_s": uptime, "units": units });
    *cache = Some((Instant::now(), v.clone()));
    v
}

/// CPU temperature, load and memory from /sys and /proc.
fn system_stats() -> serde_json::Value {
    let read = |p: &str| fs::read_to_string(p).ok();
    let cpu_temp_c = read("/sys/class/thermal/thermal_zone0/temp")
        .and_then(|s| s.trim().parse::<f64>().ok())
        .map(|m| m / 1000.0);
    let load = read("/proc/loadavg").map(|s| {
        s.split_whitespace().take(3).filter_map(|x| x.parse::<f64>().ok()).collect::<Vec<_>>()
    });
    let mem_used_pct = read("/proc/meminfo").and_then(|s| {
        let field = |name: &str| {
            s.lines()
                .find(|l| l.starts_with(name))?
                .split_whitespace()
                .nth(1)?
                .parse::<f64>()
                .ok()
        };
        Some((1.0 - field("MemAvailable:")? / field("MemTotal:")?) * 100.0)
    });
    let cores = thread::available_parallelism().map(|n| n.get()).unwrap_or(1);
    json!({ "cpu_temp_c": cpu_temp_c, "load": load, "cores": cores, "mem_used_pct": mem_used_pct })
}

/// Parse a small JSON body and hand it to a control function.
fn control_call(
    request: &mut Request,
    f: impl FnOnce(control::Request) -> Result<()>,
) -> (u16, serde_json::Value) {
    let mut body = String::new();
    if request.as_reader().take(4096).read_to_string(&mut body).is_err() {
        return (400, json!({ "error": "unreadable body" }));
    }
    let parsed = serde_json::from_str(if body.trim().is_empty() { "{}" } else { &body });
    match parsed.map_err(anyhow::Error::from).and_then(f) {
        Ok(()) => (200, json!({ "ok": true })),
        Err(e) => (400, json!({ "error": format!("{e:#}") })),
    }
}

/// Serve the dashboard at `/`, telemetry JSON at `/api/telemetry`, `POST /api/pushups/reset`,
/// and, when `control` is given, the remote-control endpoints (`POST /api/drive`, `/api/action`,
/// `/api/stop`), on a background thread.
pub fn serve(shared: Shared, control: Option<control::Shared>, port: u16) -> Result<()> {
    let server = Server::http(("0.0.0.0", port)).map_err(|e| anyhow!("binding port {port}: {e}"))?;
    println!("dashboard: http://{}:{port}/", hostname());
    thread::spawn(move || {
        let html = Header::from_bytes("Content-Type", "text/html; charset=utf-8").unwrap();
        let json_type = Header::from_bytes("Content-Type", "application/json").unwrap();
        let no_cache = Header::from_bytes("Cache-Control", "no-store").unwrap();
        for mut request in server.incoming_requests() {
            let json_response = |(status, body): (u16, serde_json::Value)| {
                Response::from_string(body.to_string())
                    .with_status_code(status)
                    .with_header(json_type.clone())
                    .with_header(no_cache.clone())
            };
            let post = *request.method() == Method::Post;
            let response = match (request.url(), post, &control) {
                ("/" | "/index.html", false, _) => Response::from_string(DASHBOARD).with_header(html.clone()),
                ("/api/telemetry", false, _) => {
                    let mut v = shared.lock().map(|t| t.to_json()).unwrap_or_default();
                    v["control"] = control.as_ref().map_or(json!({ "enabled": false }), |c| c.to_json());
                    json_response((200, v))
                }
                ("/api/pushups/reset", true, _) => {
                    if let Ok(mut t) = shared.lock() {
                        t.pushups = 0;
                    }
                    json_response((200, json!({ "ok": true })))
                }
                ("/api/drive", true, Some(c)) => json_response(control_call(&mut request, |r| c.drive(r))),
                ("/api/action", true, Some(c)) => json_response(control_call(&mut request, |r| c.action(r))),
                ("/api/stop", true, Some(c)) => {
                    c.stop();
                    json_response((200, json!({ "ok": true })))
                }
                ("/api/drive" | "/api/action" | "/api/stop", true, None) => {
                    json_response((403, json!({ "error": "remote control is off (started with --no-control)" })))
                }
                _ => Response::from_string("not found").with_status_code(404).with_header(no_cache.clone()),
            };
            let _ = request.respond(response);
        }
    });
    Ok(())
}

fn hostname() -> String {
    fs::read_to_string("/etc/hostname")
        .map(|s| format!("{}.local", s.trim()))
        .unwrap_or_else(|_| "localhost".into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gaits::MoveList;

    #[test]
    fn counts_push_up_reps() {
        for reps in 1..=3 {
            let t = Telemetry::new("dry-run", [0.0; 12]);
            let mut t = t.lock().unwrap();
            for coords in MoveList::new().push_up_reps(reps) {
                t.record_frame(&FrameInfo { targets: &[0.0; 12], coords: &coords, limited: false, support: 0 });
            }
            assert_eq!(t.pushups, reps as u64);
        }
    }
}
