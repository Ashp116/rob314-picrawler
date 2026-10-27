//! Remote control from the dashboard: a joystick that drives walking gaits, one-shot actions,
//! and an emergency stop.
//!
//! Driving is dead-man style: the page re-sends the held direction every ~200 ms, and the
//! robot only starts another gait cycle while those keep arriving. Letting go, closing the
//! tab or losing Wi-Fi all stop it after the current cycle. Stop aborts mid-cycle.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::{Result, bail};
use serde::Deserialize;
use serde_json::json;

use crate::gaits::{ACTIONS, WALKING};

/// A drive command older than this is treated as released.
const DRIVE_TIMEOUT: Duration = Duration::from_millis(600);
const MAX_QUEUED: usize = 3;

#[derive(Deserialize)]
pub struct Request {
    pub action: Option<String>,
    pub speed: Option<f64>,
}

pub struct Command {
    pub action: String,
    pub speed: f64,
}

#[derive(Default)]
struct State {
    drive: Option<(Command, Instant)>,
    queued: VecDeque<Command>,
}

pub struct Control {
    state: Mutex<State>,
    /// Shared with the crawler, which checks it between frames.
    pub interrupt: Arc<AtomicBool>,
}

pub type Shared = Arc<Control>;

fn validate(action: &str, allowed: &[&str], speed: Option<f64>) -> Result<Command> {
    let action = action.replace('_', " ");
    if !allowed.contains(&action.as_str()) {
        bail!("unknown action {action:?}");
    }
    let speed = speed.unwrap_or(100.0);
    if !(0.0..=100.0).contains(&speed) {
        bail!("speed must be 0-100");
    }
    Ok(Command { action, speed })
}

impl Control {
    pub fn new(interrupt: Arc<AtomicBool>) -> Shared {
        Arc::new(Self { state: Mutex::default(), interrupt })
    }

    /// Hold (or, with no action, release) a walking direction.
    pub fn drive(&self, req: Request) -> Result<()> {
        let mut state = self.state.lock().unwrap();
        state.drive = match req.action {
            Some(a) => Some((validate(&a, &WALKING, req.speed)?, Instant::now())),
            None => None,
        };
        Ok(())
    }

    /// Queue a one-shot action (pose, wave, dance...), run once the current cycle ends.
    pub fn action(&self, req: Request) -> Result<()> {
        let cmd = validate(req.action.as_deref().unwrap_or_default(), &ACTIONS, req.speed)?;
        let mut state = self.state.lock().unwrap();
        if state.queued.len() >= MAX_QUEUED {
            bail!("busy: {MAX_QUEUED} actions already queued");
        }
        state.queued.push_back(cmd);
        Ok(())
    }

    /// Drop everything and abort the move in progress.
    pub fn stop(&self) {
        let mut state = self.state.lock().unwrap();
        state.drive = None;
        state.queued.clear();
        self.interrupt.store(true, Ordering::Relaxed);
    }

    /// The next thing the motion loop should do: a queued action, else a held direction.
    pub fn next(&self) -> Option<Command> {
        let mut state = self.state.lock().unwrap();
        if let Some(cmd) = state.queued.pop_front() {
            return Some(cmd);
        }
        match &state.drive {
            Some((cmd, at)) if at.elapsed() < DRIVE_TIMEOUT => {
                Some(Command { action: cmd.action.clone(), speed: cmd.speed })
            }
            Some(_) => {
                state.drive = None;
                None
            }
            None => None,
        }
    }

    pub fn to_json(&self) -> serde_json::Value {
        let state = self.state.lock().unwrap();
        let drive = state
            .drive
            .as_ref()
            .filter(|(_, at)| at.elapsed() < DRIVE_TIMEOUT)
            .map(|(c, _)| c.action.clone());
        let queued: Vec<&str> = state.queued.iter().map(|c| c.action.as_str()).collect();
        json!({ "enabled": true, "drive": drive, "queued": queued })
    }
}
