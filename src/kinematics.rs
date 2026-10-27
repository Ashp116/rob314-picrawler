//! Leg inverse/forward kinematics, ported from `Picrawler.coord2polar` / `polar2coord`.

/// Leg link lengths in mm.
pub const A: f64 = 48.0;
pub const B: f64 = 78.0;
pub const C: f64 = 33.0;

/// Leg-tip position `[x, y, z]` in mm.
pub type Coord = [f64; 3];
/// One gait frame: a tip position for each of the 4 legs.
pub type Frame = [Coord; 4];

fn round4(x: f64) -> f64 {
    (x * 10_000.0).round() / 10_000.0
}

/// Leg-tip coordinate -> `[alpha, beta, gamma]` in degrees.
pub fn coord2polar(coord: Coord) -> [f64; 3] {
    let [mut x, mut y, mut z] = coord;

    let mut l = (x * x + y * y + z * z).sqrt();
    if l == 0.0 {
        l = 0.1;
    }
    // Pull unreachable points back onto the reachable shell.
    let scale = if l < C {
        C / l
    } else if l > A + B + C {
        (A + B + C) / l
    } else {
        1.0
    };
    x *= scale;
    y *= scale;
    z *= scale;

    let w = (x * x + y * y).sqrt();
    let v = w - C;
    let u = (z * z + v * v).sqrt().clamp(30.0, 91.58);

    let beta = ((B * B + A * A - u * u) / (2.0 * B * A)).acos();
    let angle1 = z.atan2(v);
    let angle2 = ((A * A + u * u - B * B) / (2.0 * A * u)).acos();
    let alpha = angle2 + angle1;
    let gamma = y.atan2(x);

    [
        round4(90.0 - alpha.to_degrees()),
        round4(beta.to_degrees() - 90.0),
        round4(-(gamma.to_degrees() - 45.0)),
    ]
}

/// `[alpha, beta, gamma]` in degrees -> leg-tip coordinate.
pub fn polar2coord(angles: [f64; 3]) -> Coord {
    let [alpha, beta, gamma] = angles;

    let l1 = (A * A + B * B - 2.0 * A * B * (90.0 + alpha).to_radians().cos()).sqrt();
    let angle = ((A * A + l1 * l1 - B * B) / (2.0 * A * l1)).acos().to_degrees();
    let angle = 90.0 - beta - angle;
    let l = l1 * angle.to_radians().cos() + C;

    [
        round4(l * (45.0 + gamma).to_radians().sin()),
        round4(l * (45.0 + gamma).to_radians().cos()),
        round4(l1 * angle.to_radians().sin()),
    ]
}

/// Clamp one leg's servo angles to their mechanical range. Returns whether any were clamped.
pub fn limit_angle(angles: [f64; 3]) -> (bool, [f64; 3]) {
    const LIMITS: [(f64, f64); 3] = [(-90.0, 90.0), (-10.0, 90.0), (-60.0, 60.0)];
    let mut limited = false;
    let mut out = angles;
    for (a, (lo, hi)) in out.iter_mut().zip(LIMITS) {
        let clamped = a.clamp(lo, hi);
        if clamped != *a {
            *a = clamped;
            limited = true;
        }
    }
    (limited, out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ik_round_trips_for_standing_pose() {
        for coord in [[45.0, 45.0, -50.0], [45.0, 0.0, -50.0], [60.0, 0.0, -30.0]] {
            let [alpha, beta, gamma] = coord2polar(coord);
            // do_step feeds [beta, alpha, gamma] into the servos and polar2coord.
            let back = polar2coord([beta, alpha, gamma]);
            for i in 0..3 {
                assert!((back[i] - coord[i]).abs() < 0.01, "{coord:?} -> {back:?}");
            }
        }
    }
}
