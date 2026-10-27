//! Multi-servo motion with speed control, ported from `robot_hat.Robot`.

use std::thread::sleep;
use std::time::{Duration, Instant};

use anyhow::Result;

use crate::hat::ServoDriver;

/// Servo max degrees per second (60deg / 0.14s at 4.8V).
const MAX_DPS: f64 = 428.0;
/// Interpolation tick in ms.
const STEP_TIME: f64 = 10.0;

pub struct Robot<D: ServoDriver, const N: usize> {
    driver: D,
    pins: [u8; N],
    pub offset: [f64; N],
    pub direction: [f64; N],
    /// Last commanded angle of each servo, before offset and direction.
    pub positions: [f64; N],
    /// Sleep between ticks so moves take real time. Off for dry runs.
    pub realtime: bool,
}

impl<D: ServoDriver, const N: usize> Robot<D, N> {
    /// Move every servo to its zero (plus offset), one at a time to avoid a current spike.
    pub fn new(driver: D, pins: [u8; N], offset: [f64; N], direction: [f64; N], realtime: bool) -> Result<Self> {
        let mut robot = Self { driver, pins, offset, direction, positions: [0.0; N], realtime };
        for i in 0..N {
            robot.driver.set_angle(pins[i], offset[i])?;
            if realtime {
                sleep(Duration::from_millis(150));
            }
        }
        Ok(robot)
    }

    pub fn driver_mut(&mut self) -> &mut D {
        &mut self.driver
    }

    fn write_all(&mut self) -> Result<()> {
        for i in 0..N {
            let angle = self.direction[i] * (self.positions[i] + self.offset[i]);
            self.driver.set_angle(self.pins[i], angle)?;
        }
        Ok(())
    }

    /// Move all servos to `targets` together so they finish at the same time.
    /// `speed` is 0..100; the move takes `1000 - 9.9 * speed` ms unless that would exceed `MAX_DPS`.
    pub fn servo_move(&mut self, targets: [f64; N], speed: f64) -> Result<()> {
        let speed = speed.clamp(0.0, 100.0);
        let delta: Vec<f64> = (0..N).map(|i| targets[i] - self.positions[i]).collect();
        let max_delta = delta.iter().fold(0.0_f64, |m, d| m.max(d.abs())).trunc();
        if max_delta == 0.0 {
            self.pause(Duration::from_secs_f64(STEP_TIME / 1000.0));
            return Ok(());
        }

        let mut total_time = -9.9 * speed + 1000.0;
        if max_delta / total_time * 1000.0 > MAX_DPS {
            total_time = max_delta / MAX_DPS * 1000.0;
        }
        let max_step = ((total_time / STEP_TIME) as usize).max(1);
        let steps: Vec<f64> = delta.iter().map(|d| d / max_step as f64).collect();

        let tick = Duration::from_secs_f64(STEP_TIME / 1000.0);
        for _ in 0..max_step {
            let start = Instant::now();
            for (pos, step) in self.positions.iter_mut().zip(&steps) {
                *pos += step;
            }
            self.write_all()?;
            self.pause(tick.saturating_sub(start.elapsed()));
        }
        Ok(())
    }

    fn pause(&self, d: Duration) {
        if self.realtime {
            sleep(d);
        }
    }
}
