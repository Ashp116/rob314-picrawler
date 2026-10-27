//! The PiCrawler itself, ported from `picrawler.Picrawler`.

use std::collections::HashMap;
use std::fs;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use anyhow::{Result, bail};

use crate::gaits::{MoveList, WALKING};
use crate::hat::ServoDriver;
use crate::kinematics::{Frame, coord2polar, limit_angle, polar2coord};
use crate::robot::Robot;

/// PWM channel for each servo, 3 per leg.
pub const PIN_LIST: [u8; 12] = [9, 10, 11, 3, 4, 5, 0, 1, 2, 6, 7, 8];
const DIRECTION: [f64; 12] = [1., 1., -1., 1., 1., 1., 1., 1., -1., 1., 1., 1.];
const OFFSET_KEY: &str = "picrawler_servo_offset_list";

/// What `do_step` just sent, for printing or telemetry.
pub struct FrameInfo<'a> {
    pub targets: &'a [f64; 12],
    pub coords: &'a Frame,
    /// Whether any servo angle had to be clamped to its limit.
    pub limited: bool,
    /// Which leg pair is supporting the body (0 or 1).
    pub support: u8,
}

pub type FrameCallback = Box<dyn FnMut(&FrameInfo)>;

pub struct Picrawler<D: ServoDriver> {
    pub robot: Robot<D, 12>,
    pub moves: MoveList,
    step_list: HashMap<&'static str, Vec<Frame>>,
    stand_position: u8,
    pub current_coord: Frame,
    /// When set, `do_action` stops between frames.
    pub stop: Option<Arc<AtomicBool>>,
    /// Called for every frame sent.
    pub on_frame: Option<FrameCallback>,
}

impl<D: ServoDriver> Picrawler<D> {
    pub fn new(driver: D, offset: [f64; 12], realtime: bool) -> Result<Self> {
        let robot = Robot::new(driver, PIN_LIST, offset, DIRECTION, realtime)?;
        let mut moves = MoveList::new();
        // Snapshotted once like the original, so `do_step("stand")` always includes the ready frame.
        let step_list = HashMap::from([("stand", moves.stand()), ("sit", moves.sit())]);
        Ok(Self {
            robot,
            moves,
            step_list,
            stand_position: 0,
            current_coord: [[60.0, 0.0, -30.0]; 4],
            stop: None,
            on_frame: None,
        })
    }

    fn stopped(&self) -> bool {
        self.stop.as_ref().is_some_and(|s| s.load(Ordering::Relaxed))
    }

    /// Run a named gait `steps` times.
    pub fn do_action(&mut self, name: &str, steps: usize, speed: f64) -> Result<()> {
        let name = name.replace('_', " ");
        for _ in 0..steps {
            self.moves.stand_position = self.stand_position;
            if WALKING.contains(&name.as_str()) {
                self.stand_position ^= 1;
            }
            let Some(frames) = self.moves.get(&name) else {
                bail!("no such action: {name:?}");
            };
            for frame in &frames {
                if self.stopped() {
                    return Ok(());
                }
                self.do_step(frame, speed)?;
            }
        }
        Ok(())
    }

    /// Battery voltage, if the driver can read it.
    pub fn battery_voltage(&mut self) -> Option<f64> {
        self.robot.driver_mut().battery_voltage().ok().flatten()
    }

    /// Run the preset `"stand"` or `"sit"` frames.
    pub fn do_named_step(&mut self, name: &str, speed: f64) -> Result<()> {
        let Some(frames) = self.step_list.get(name).cloned() else {
            bail!("no such step: {name:?} (expected \"stand\" or \"sit\")");
        };
        for frame in &frames {
            self.do_step(frame, speed)?;
        }
        Ok(())
    }

    /// Move all four leg tips to `frame`. Returns the servo targets sent.
    pub fn do_step(&mut self, frame: &Frame, speed: f64) -> Result<[f64; 12]> {
        let mut targets = [0.0; 12];
        let mut limited = false;
        for (leg, coord) in frame.iter().enumerate() {
            let [alpha, beta, gamma] = coord2polar(*coord);
            let (l, angles) = limit_angle([beta, alpha, gamma]);
            limited |= l;
            targets[leg * 3..leg * 3 + 3].copy_from_slice(&angles);
        }

        self.current_coord = if limited {
            std::array::from_fn(|leg| polar2coord(targets[leg * 3..leg * 3 + 3].try_into().unwrap()))
        } else {
            *frame
        };

        if let Some(cb) = self.on_frame.as_mut() {
            cb(&FrameInfo {
                targets: &targets,
                coords: &self.current_coord,
                limited,
                support: self.moves.stand_position,
            });
        }
        self.robot.servo_move(targets, speed)?;
        Ok(targets)
    }
}

/// Read servo offsets from `~/.config/.picrawler.config` (written by the Python calibration).
/// Missing or unreadable files mean no offsets.
pub fn load_offsets() -> [f64; 12] {
    let mut offset = [0.0; 12];
    let Some(text) = offset_file().and_then(|p| fs::read_to_string(p).ok()) else {
        return offset;
    };
    let Some(value) = text
        .lines()
        .filter(|l| !l.starts_with('#'))
        .find_map(|l| l.split_once('=').filter(|(k, _)| k.trim() == OFFSET_KEY).map(|(_, v)| v))
    else {
        return offset;
    };
    let values: Vec<f64> = value
        .trim()
        .trim_matches(['[', ']'])
        .split(',')
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    if values.len() == 12 {
        offset.copy_from_slice(&values);
    } else {
        eprintln!("warning: ignoring {OFFSET_KEY} with {} values (expected 12)", values.len());
    }
    offset
}

/// Under sudo, use the invoking user's home like robot_hat does.
fn offset_file() -> Option<PathBuf> {
    let home = std::env::var("SUDO_USER")
        .ok()
        .and_then(|user| {
            fs::read_to_string("/etc/passwd").ok()?.lines().find_map(|l| {
                let f: Vec<&str> = l.split(':').collect();
                (f.first() == Some(&user.as_str())).then(|| f.get(5).map(|h| h.to_string()))?
            })
        })
        .or_else(|| std::env::var("HOME").ok())?;
    Some(PathBuf::from(home).join(".config/.picrawler.config"))
}
