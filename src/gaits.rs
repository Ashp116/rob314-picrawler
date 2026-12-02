//! Gait tables, ported from `Picrawler.MoveList`.
//!
//! Like the Python original, generating a gait mutates state: `stand`/`sit` change
//! `z_current`, `ready` flips `ready_state`, and gaits that need the robot standing
//! prepend the `stand` frames when it isn't.

use crate::kinematics::{Coord, Frame};

const LENGTH_SIDE: f64 = 77.0;
const X_DEFAULT: f64 = 45.0;
const X_TURN: f64 = 70.0;
const X_START: f64 = 0.0;
const Y_DEFAULT: f64 = 45.0;
const Y_TURN: f64 = 130.0;
const Y_WAVE: f64 = 120.0;
const Y_START: f64 = 0.0;
const Z_DEFAULT: f64 = -50.0;
const Z_UP: f64 = -30.0;
const Z_WAVE: f64 = 60.0;
const Z_TURN: f64 = -40.0;
const Z_PUSH: f64 = -76.0;

/// Gaits that alternate the supporting leg pair each cycle.
pub const WALKING: [&str; 6] = [
    "forward",
    "backward",
    "turn left",
    "turn right",
    "turn left angle",
    "turn right angle",
];

pub const ACTIONS: [&str; 15] = [
    "stand",
    "sit",
    "forward",
    "backward",
    "turn left",
    "turn right",
    "turn left angle",
    "turn right angle",
    "look left",
    "look right",
    "look up",
    "look down",
    "wave",
    "push up",
    "dance",
];

pub struct MoveList {
    pub z_current: f64,
    pub stand_position: u8,
    pub ready_state: u8,
    pub angle: f64,
    turn_x0: f64,
    turn_y0: f64,
    turn_x1: f64,
    turn_y1: f64,
}

impl Default for MoveList {
    fn default() -> Self {
        Self::new()
    }
}

impl MoveList {
    pub fn new() -> Self {
        // Foot sites used by turn_left / turn_right.
        let temp_a = ((2.0 * X_DEFAULT + LENGTH_SIDE).powi(2) + Y_DEFAULT.powi(2)).sqrt();
        let temp_b = 2.0 * (Y_START + Y_DEFAULT) + LENGTH_SIDE;
        let temp_c = ((2.0 * X_DEFAULT + LENGTH_SIDE).powi(2)
            + (2.0 * Y_START + Y_DEFAULT + LENGTH_SIDE).powi(2))
        .sqrt();
        let temp_alpha =
            ((temp_a.powi(2) + temp_b.powi(2) - temp_c.powi(2)) / 2.0 / temp_a / temp_b).acos();
        let turn_x1 = (temp_a - LENGTH_SIDE) / 2.0;
        let turn_y1 = Y_START + Y_DEFAULT / 2.0;
        Self {
            z_current: Z_UP,
            stand_position: 0,
            ready_state: 0,
            angle: 30.0,
            turn_x0: turn_x1 - temp_b * temp_alpha.cos(),
            turn_y0: temp_b * temp_alpha.sin() - turn_y1 - LENGTH_SIDE,
            turn_x1,
            turn_y1,
        }
    }

    /// Look up a gait by name (`"turn left"` and `"turn_left"` both work).
    pub fn get(&mut self, name: &str) -> Option<Vec<Frame>> {
        Some(match name.replace('_', " ").as_str() {
            "stand" => self.stand(),
            "sit" => self.sit(),
            "ready" => self.ready(),
            "forward" => self.standing(0, Self::forward),
            "backward" => self.standing(0, Self::backward),
            "turn left" => self.standing(1, Self::turn_left),
            "turn right" => self.standing(1, Self::turn_right),
            "turn left angle" => self.standing(1, Self::turn_left_angle),
            "turn right angle" => self.standing(1, Self::turn_right_angle),
            "look left" => self.standing(1, Self::look_left),
            "look right" => self.standing(1, Self::look_right),
            "look up" => self.standing(0, Self::look_up),
            "look down" => self.standing(0, Self::look_down),
            "wave" => self.standing(0, Self::wave),
            "push up" => self.push_up(),
            "dance" => self.dance(),
            _ => return None,
        })
    }

    pub fn is_sit(&self) -> bool {
        self.z_current == Z_UP
    }

    pub fn is_stand(&self) -> bool {
        self.z_current == Z_DEFAULT
    }

    /// `@normal_action(mode)`: when `stand_position == 1`, mirror which legs do what.
    /// Mode 0 swaps legs 0<->1 and 2<->3, mode 1 swaps 0<->2 and 1<->3.
    fn normal_action(&self, mode: u8, frames: Vec<Frame>) -> Vec<Frame> {
        if self.stand_position == 0 {
            return frames;
        }
        frames
            .into_iter()
            .map(|s| match mode {
                0 => [s[1], s[0], s[3], s[2]],
                _ => [s[2], s[3], s[0], s[1]],
            })
            .collect()
    }

    /// `@check_stand` + `@normal_action(mode)`.
    fn standing(&mut self, mode: u8, body: fn(&Self) -> Vec<Frame>) -> Vec<Frame> {
        let mut action = Vec::new();
        if !self.is_stand() {
            action.extend(self.stand());
        }
        let frames = body(self);
        action.extend(self.normal_action(mode, frames));
        action
    }

    fn ready_frame(&self) -> Frame {
        let z = self.z_current;
        [
            [X_DEFAULT, Y_DEFAULT, z],
            [X_TURN, Y_START, z],
            [X_TURN, Y_START, z],
            [X_DEFAULT, Y_DEFAULT, z],
        ]
    }

    pub fn ready(&mut self) -> Vec<Frame> {
        let frame = self.ready_frame();
        self.ready_state = 1;
        vec![frame]
    }

    pub fn sit(&mut self) -> Vec<Frame> {
        self.z_current = Z_UP;
        let frames = vec![self.ready_frame()];
        self.normal_action(0, frames)
    }

    pub fn stand(&mut self) -> Vec<Frame> {
        let mut frames = Vec::new();
        if self.ready_state == 0 {
            frames.extend(self.ready());
        }
        self.z_current = Z_DEFAULT;
        // Lower the body gradually instead of in one jump.
        for k in [0.35, 0.55, 0.75, 0.9, 1.0] {
            let z = self.z_current * k;
            frames.push([
                [X_DEFAULT, Y_DEFAULT, z],
                [X_DEFAULT, Y_START, z],
                [X_DEFAULT, Y_START, z],
                [X_DEFAULT, Y_DEFAULT, z],
            ]);
        }
        self.normal_action(0, frames)
    }

    fn forward(&self) -> Vec<Frame> {
        let z = self.z_current;
        vec![
            [[X_DEFAULT, Y_DEFAULT, z], [X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z]],
            [[X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT * 2.0, Z_UP], [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z]],
            [[X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT * 2.0, z], [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z]],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT * 2.0, z]],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT * 2.0, Z_UP]],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_TURN, Y_START, Z_UP]],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
        ]
    }

    fn backward(&self) -> Vec<Frame> {
        let z = self.z_current;
        vec![
            [[X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z], [X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_DEFAULT, z]],
            [[X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT * 2.0, Z_UP], [X_DEFAULT, Y_DEFAULT, z]],
            [[X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT * 2.0, z], [X_DEFAULT, Y_DEFAULT, z]],
            [[X_DEFAULT, Y_DEFAULT * 2.0, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
            [[X_DEFAULT, Y_DEFAULT * 2.0, Z_UP], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
            [[X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
        ]
    }

    fn turn_left(&self) -> Vec<Frame> {
        let z = self.z_current;
        let (x0, y0, x1, y1) = (self.turn_x0, self.turn_y0, self.turn_x1, self.turn_y1);
        vec![
            [[X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z], [X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_DEFAULT, z]],
            [[x1, y1, z], [x1, y1, z], [x0, y0, Z_UP], [x0, y0, z]],
            [[x1, y1, z], [x1, y1, z], [x0, y0, z], [x0, y0, z]],
            [[x1, y1, z], [x1, y1, z], [x0, y0, z], [x0, y0, Z_UP]],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_TURN, Y_START, Z_UP]],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
        ]
    }

    fn turn_right(&self) -> Vec<Frame> {
        let z = self.z_current;
        let (x0, y0, x1, y1) = (self.turn_x0, self.turn_y0, self.turn_x1, self.turn_y1);
        // The last leg's `[x1, x1, z]` (not `[x1, y1, z]`) is kept as-is from the original gait.
        vec![
            [[X_DEFAULT, Y_DEFAULT, z], [X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z]],
            [[x0, y0, z], [x0, y0, Z_UP], [x1, y1, z], [x1, x1, z]],
            [[x0, y0, z], [x0, y0, z], [x1, y1, z], [x1, x1, z]],
            [[x0, y0, Z_UP], [x0, y0, z], [x1, y1, z], [x1, x1, z]],
            [[X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
        ]
    }

    /// Foot positions for rotating the body by `angle` degrees in place.
    fn turn_angle_coord(&self, angle: f64) -> [[f64; 2]; 3] {
        let half = LENGTH_SIDE / 2.0;

        let angle1 = (Y_DEFAULT / (X_DEFAULT + half)).atan().to_degrees();
        let r1 = (Y_DEFAULT.powi(2) + (X_DEFAULT + half).powi(2)).sqrt();
        let x1 = r1 * (angle1 - angle).to_radians().cos() - half;
        let y1 = r1 * (angle1 - angle).to_radians().sin();

        let x2 = (X_DEFAULT + half) * angle.to_radians().cos() - half;
        let y2 = (X_DEFAULT + half) * angle.to_radians().sin();

        let angle2 = ((X_DEFAULT + half) / (Y_DEFAULT + LENGTH_SIDE)).atan().to_degrees();
        let r2 = ((X_DEFAULT + half).powi(2) + (Y_DEFAULT + LENGTH_SIDE).powi(2)).sqrt();
        let x3 = r2 * (angle2 - angle).to_radians().sin() - half + 10.0;
        let y3 = r2 * (angle2 - angle).to_radians().cos() - LENGTH_SIDE;

        [[x1, y1], [x2, y2], [x3, y3]]
    }

    fn turn_sites(&self) -> (Coord, Coord, Coord) {
        let z = self.z_current;
        let [[x1, y1], [x2, y2], [x3, y3]] = self.turn_angle_coord(self.angle);
        ([x1, y1, z], [x2, y2, z], [x3, y3, z])
    }

    fn look_left(&self) -> Vec<Frame> {
        let z = self.z_current;
        let (t1, t2, t3) = self.turn_sites();
        vec![
            [[X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z], [X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_DEFAULT, z]],
            [t1, t2, [X_TURN, Y_START, Z_UP], t3],
        ]
    }

    fn look_right(&self) -> Vec<Frame> {
        let z = self.z_current;
        let (t1, t2, t3) = self.turn_sites();
        vec![
            [[X_DEFAULT, Y_DEFAULT, z], [X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z]],
            [t3, [X_TURN, Y_START, Z_UP], t2, t1],
        ]
    }

    fn turn_left_angle(&self) -> Vec<Frame> {
        let z = self.z_current;
        let (t1, t2, t3) = self.turn_sites();
        let t3_up = [t3[0], t3[1], Z_UP];
        vec![
            [[X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_START, z], [X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_DEFAULT, z]],
            [t1, t2, [X_TURN, Y_START, Z_UP], t3],
            [t1, t2, [X_DEFAULT, Y_DEFAULT, z], t3],
            [t1, t2, [X_DEFAULT, Y_DEFAULT, z], t3_up],
            [t1, t2, [X_TURN, Y_DEFAULT, z], [X_TURN, Y_START, Z_UP]],
            [t1, t2, [X_TURN, Y_DEFAULT, z], [X_DEFAULT, Y_START, z]],
        ]
    }

    fn turn_right_angle(&self) -> Vec<Frame> {
        let z = self.z_current;
        let (t1, t2, t3) = self.turn_sites();
        let t3_up = [t3[0], t3[1], Z_UP];
        vec![
            [[X_DEFAULT, Y_DEFAULT, z], [X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z]],
            [t3, [X_TURN, Y_START, Z_UP], t2, t1],
            [t3, [X_DEFAULT, Y_DEFAULT, z], t2, t1],
            [t3_up, [X_DEFAULT, Y_DEFAULT, z], t2, t1],
            [[X_TURN, Y_START, Z_UP], [X_DEFAULT, Y_DEFAULT, z], t2, t1],
            [[X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], t2, t1],
        ]
    }

    fn look_up(&self) -> Vec<Frame> {
        vec![[
            [X_DEFAULT, Y_DEFAULT, Z_DEFAULT],
            [X_DEFAULT, Y_START, Z_DEFAULT],
            [X_TURN, Y_START, Z_UP],
            [X_DEFAULT, Y_DEFAULT, Z_UP],
        ]]
    }

    fn look_down(&self) -> Vec<Frame> {
        let z = self.z_current;
        vec![[
            [X_DEFAULT, Y_DEFAULT, Z_UP],
            [X_TURN, Y_START, Z_UP],
            [X_DEFAULT, Y_START, z],
            [X_DEFAULT, Y_DEFAULT, z],
        ]]
    }

    fn wave(&self) -> Vec<Frame> {
        let z = self.z_current;
        let rest = |leg1: Coord| [[X_DEFAULT, Y_DEFAULT, z], leg1, [X_DEFAULT, Y_START, z], [X_DEFAULT, Y_DEFAULT, z]];
        vec![
            rest([X_TURN, Y_START, Z_UP]),
            rest([X_START, Y_WAVE, Z_WAVE]),
            rest([X_START, Y_WAVE, Z_UP]),
            rest([X_START, Y_WAVE, Z_WAVE]),
            rest([X_START, Y_WAVE, Z_UP]),
            rest([X_START, Y_WAVE, Z_WAVE]),
            rest([X_START, Y_WAVE, Z_UP]),
            rest([X_TURN, Y_START, Z_UP]),
            rest([X_DEFAULT, Y_START, z]),
        ]
    }

    /// Push-ups with a random rep count of 1 to 3.
    pub fn push_up(&mut self) -> Vec<Frame> {
        use std::hash::{BuildHasher, Hasher};
        // std's RandomState is randomly seeded, so a fresh hasher's output is a cheap random u64.
        let reps = std::collections::hash_map::RandomState::new().build_hasher().finish() % 3 + 1;
        self.push_up_reps(reps as usize)
    }

    pub fn push_up_reps(&mut self, reps: usize) -> Vec<Frame> {
        let mut frames = Vec::new();
        if !self.is_sit() {
            frames.extend(self.sit());
        }
        let up = [[X_TURN, Y_START, Z_TURN], [X_TURN, Y_START, Z_TURN], [X_START, Y_TURN, Z_TURN], [X_START, Y_TURN, Z_TURN]];
        let down = [[X_TURN, Y_START, Z_PUSH], [X_TURN, Y_START, Z_PUSH], [X_START, Y_TURN, Z_TURN], [X_START, Y_TURN, Z_TURN]];
        frames.push(up);
        for _ in 0..reps {
            frames.extend([down, up]);
        }
        let z = self.z_current;
        frames.push(if self.stand_position == 0 {
            [[X_DEFAULT, Y_DEFAULT, z], [X_TURN, Y_START, z], [X_TURN, Y_START, z], [X_DEFAULT, Y_DEFAULT, z]]
        } else {
            [[X_TURN, Y_START, z], [X_DEFAULT, Y_DEFAULT, z], [X_DEFAULT, Y_DEFAULT, z], [X_TURN, Y_START, z]]
        });
        frames
    }

    fn rotate_body_absolute_x(&self, degree_x: f64) -> Frame {
        let r = degree_x.to_radians();
        let dz = (LENGTH_SIDE / 2.0 + Y_DEFAULT) * r.sin();
        let dy = (LENGTH_SIDE / 2.0 + Y_DEFAULT) * (1.0 - r.cos());
        [
            [X_DEFAULT, Y_DEFAULT - dy, Z_DEFAULT + dz],
            [X_DEFAULT, Y_DEFAULT - dy, Z_DEFAULT - dz],
            [X_DEFAULT, Y_DEFAULT - dy, Z_DEFAULT - dz],
            [X_DEFAULT, Y_DEFAULT - dy, Z_DEFAULT + dz],
        ]
    }

    fn rotate_body_absolute_y(&self, degree_y: f64) -> Frame {
        let r = degree_y.to_radians();
        let dz = (LENGTH_SIDE / 2.0 + X_DEFAULT) * r.sin();
        let dx = (LENGTH_SIDE / 2.0 + X_DEFAULT) * (1.0 - r.cos());
        [
            [X_DEFAULT - dx, Y_DEFAULT, Z_DEFAULT + dz],
            [X_DEFAULT - dx, Y_DEFAULT, Z_DEFAULT + dz],
            [X_DEFAULT - dx, Y_DEFAULT, Z_DEFAULT - dz],
            [X_DEFAULT - dx, Y_DEFAULT, Z_DEFAULT - dz],
        ]
    }

    fn move_body_absolute(&self, x: f64, y: f64, z: f64) -> Frame {
        [
            [X_DEFAULT - x, Y_DEFAULT - y, Z_TURN - z],
            [X_DEFAULT + x, Y_DEFAULT - y, Z_TURN - z],
            [X_DEFAULT + x, Y_DEFAULT + y, Z_TURN - z],
            [X_DEFAULT - x, Y_DEFAULT + y, Z_TURN - z],
        ]
    }

    /// Body moved on a 40 mm circle at `deg` degrees, lowered by `z`.
    fn circle(&self, deg: f64, z: f64) -> Frame {
        let r = deg.to_radians();
        self.move_body_absolute(40.0 * r.sin(), 40.0 * r.cos(), z)
    }

    pub fn dance(&mut self) -> Vec<Frame> {
        let mut frames = Vec::new();
        if !self.is_sit() {
            frames.extend(self.sit());
        }
        let z = self.z_current;
        frames.push([[X_DEFAULT, Y_DEFAULT, z]; 4]);
        for i in (0..360).step_by(5) {
            frames.push(self.circle(i as f64, 0.0));
        }
        for i in (5..=360).rev().step_by(5) {
            frames.push(self.circle(i as f64, 0.0));
        }
        frames.push(self.rotate_body_absolute_x(-20.0));
        frames.push(self.rotate_body_absolute_x(20.0));
        frames.push(self.move_body_absolute(0.0, 0.0, 0.0));
        frames.push(self.rotate_body_absolute_y(-20.0));
        frames.push(self.rotate_body_absolute_y(20.0));
        for j in 0..3 {
            for i in (0..360).step_by(3) {
                let i = i as f64;
                frames.push(self.circle(i, (i / 360.0 + j as f64) * 15.0));
            }
        }
        for j in (1..=3).rev() {
            for i in (0..360).step_by(3) {
                let i = i as f64;
                frames.push(self.circle(i, ((360.0 - i) / 360.0 + j as f64 - 1.0) * 15.0));
            }
        }
        frames.push(self.move_body_absolute(0.0, 0.0, 0.0));
        frames
    }
}
