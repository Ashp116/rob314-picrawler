mod camera;
mod control;
mod gaits;
mod hat;
mod kinematics;
mod picrawler;
mod robot;
mod telemetry;

use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

use anyhow::{Result, bail};

use crate::gaits::{ACTIONS, WALKING};
use crate::hat::{DryRun, RobotHat, ServoDriver};
use crate::picrawler::{PIN_LIST, Picrawler, load_offsets};
use crate::telemetry::Telemetry;

const USAGE: &str = "\
Usage: rob314-picrawler [OPTIONS] <ACTION>...
       rob314-picrawler [OPTIONS] demo
       rob314-picrawler --serve [OPTIONS] [ACTION]...
       rob314-picrawler camera [--preset 1080p|4k] [--fps-overlay]   (see `camera --help`)

Runs each action in order, then sits down. Ctrl+C stops and sits.
`demo` loops forward/backward/turns like examples/1_move.py.

Options:
  --steps N     repeat each action N times (default 1)
  --speed N     0-100 (default 100 for walking/turning, 70 otherwise)
  --dry-run     don't touch the hardware; print each frame's servo angles
  --no-sit      don't sit down at the end
  --serve       serve the dashboard (telemetry, camera, joystick control); keeps running
                after the actions until Ctrl+C
  --no-control  with --serve: view-only dashboard, no remote control
  --port N      dashboard port (default 8080)
  -h, --help

Actions (quote names with spaces, or use underscores):";

/// Walking at full speed is bounded by the servos' max rate (~0.7 s per cycle).
const WALK_SPEED: f64 = 100.0;
const POSE_SPEED: f64 = 70.0;
const BATTERY_INTERVAL: Duration = Duration::from_secs(2);

struct Args {
    actions: Vec<String>,
    steps: usize,
    speed: Option<f64>,
    dry_run: bool,
    sit: bool,
    serve: bool,
    control: bool,
    port: u16,
}

impl Args {
    fn speed_for(&self, action: &str) -> f64 {
        self.speed.unwrap_or(if WALKING.contains(&action) { WALK_SPEED } else { POSE_SPEED })
    }
}

fn parse_args() -> Result<Option<Args>> {
    let mut args = Args {
        actions: Vec::new(),
        steps: 1,
        speed: None,
        dry_run: false,
        sit: true,
        serve: false,
        control: true,
        port: 8080,
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "-h" | "--help" => return Ok(None),
            "--steps" => args.steps = it.next().unwrap_or_default().parse()?,
            "--speed" => args.speed = Some(it.next().unwrap_or_default().parse()?),
            "--dry-run" => args.dry_run = true,
            "--no-sit" => args.sit = false,
            "--serve" => args.serve = true,
            "--no-control" => args.control = false,
            "--port" => args.port = it.next().unwrap_or_default().parse()?,
            s if s.starts_with('-') => bail!("unknown option {s}"),
            _ => {
                let name = arg.replace('_', " ");
                if name != "demo" && !ACTIONS.contains(&name.as_str()) {
                    bail!("unknown action {arg:?}");
                }
                args.actions.push(name);
            }
        }
    }
    if args.actions.is_empty() && !args.serve {
        return Ok(None);
    }
    Ok(Some(args))
}

struct Runner<D: ServoDriver> {
    crawler: Picrawler<D>,
    telemetry: Option<telemetry::Shared>,
    control: Option<control::Shared>,
    /// Ctrl+C / SIGTERM: quit.
    stop: Arc<AtomicBool>,
    /// Abort the move in progress (set by Ctrl+C and the dashboard's Stop).
    interrupt: Arc<AtomicBool>,
    last_battery: Option<Instant>,
}

impl<D: ServoDriver> Runner<D> {
    fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }

    fn pause(&self, secs: f64) {
        if self.crawler.robot.realtime {
            sleep(Duration::from_secs_f64(secs));
        }
    }

    fn set_action(&self, action: Option<&str>, cycle: usize, cycles: usize, speed: f64) {
        if let Some(t) = &self.telemetry {
            let mut t = t.lock().unwrap();
            t.action = action.map(str::to_string);
            (t.cycle, t.cycles, t.speed) = (cycle, cycles, speed);
        }
    }

    fn sample_battery(&mut self) {
        let Some(t) = &self.telemetry else { return };
        if self.last_battery.is_some_and(|at| at.elapsed() < BATTERY_INTERVAL) {
            return;
        }
        self.last_battery = Some(Instant::now());
        let v = self.crawler.battery_voltage();
        t.lock().unwrap().battery_v = v;
    }

    /// Run one action `steps` times, a cycle at a time so telemetry can follow along.
    fn act(&mut self, name: &str, steps: usize, speed: f64) -> Result<()> {
        println!("{name}");
        for cycle in 1..=steps {
            if self.stopped() {
                break;
            }
            self.set_action(Some(name), cycle, steps, speed);
            match name {
                "stand" | "sit" => self.crawler.do_named_step(name, speed)?,
                _ => self.crawler.do_action(name, 1, speed)?,
            }
            self.sample_battery();
        }
        self.set_action(None, 0, 0, 0.0);
        Ok(())
    }

    fn run(&mut self, args: &Args) -> Result<()> {
        for name in &args.actions {
            if name == "demo" {
                let sequence = [
                    ("forward", 0.25),
                    ("backward", 0.25),
                    ("turn left", 0.25),
                    ("turn right", 0.25),
                    ("turn left angle", 0.3),
                    ("turn right angle", 1.0),
                ];
                // Loops until Ctrl+C (or once for a dry run without the dashboard).
                while !self.stopped() {
                    for (action, rest) in sequence {
                        self.act(action, args.steps, args.speed_for(action))?;
                        self.pause(rest);
                    }
                    if !self.crawler.robot.realtime {
                        break;
                    }
                }
                continue;
            }
            self.act(name, args.steps, args.speed_for(name))?;
        }
        Ok(())
    }

    fn finish(mut self, args: &Args) -> Result<()> {
        let result = self.run(args);
        if args.sit {
            // Not `act`: this must run even after Ctrl+C.
            println!("sit");
            self.set_action(Some("sit"), 1, 1, 40.0);
            self.crawler.do_named_step("sit", 40.0)?;
            self.set_action(None, 0, 0, 0.0);
        }
        if args.serve && result.is_ok() {
            self.serve_loop(args)?;
        }
        result
    }

    /// Idle with the dashboard up, running whatever the remote control asks for.
    fn serve_loop(&mut self, args: &Args) -> Result<()> {
        let remote = if self.control.is_some() { "; remote control on" } else { "" };
        println!("ready{remote}; Ctrl+C to quit");
        let mut moved = false;
        while !self.stopped() {
            self.sample_battery();
            let Some(cmd) = self.control.as_ref().and_then(|c| c.next()) else {
                sleep(Duration::from_millis(30));
                continue;
            };
            // A Stop pressed while idle shouldn't cancel the next command.
            self.interrupt.store(false, Ordering::Relaxed);
            moved = cmd.action != "sit";
            self.act(&cmd.action, 1, cmd.speed)?;
        }
        if moved && args.sit {
            println!("sit");
            self.crawler.do_named_step("sit", 40.0)?;
        }
        Ok(())
    }
}

fn start<D: ServoDriver>(driver: D, args: &Args, stop: Arc<AtomicBool>, interrupt: Arc<AtomicBool>) -> Result<()> {
    let offset = load_offsets();
    // With the dashboard open, dry runs play in real time so there is something to watch.
    let realtime = !args.dry_run || args.serve;
    let mut crawler = Picrawler::new(driver, offset, realtime)?;
    crawler.stop = Some(interrupt.clone());

    let control = (args.serve && args.control).then(|| control::Control::new(interrupt.clone()));
    let telemetry = if args.serve {
        let shared = Telemetry::new(if args.dry_run { "dry-run" } else { "hardware" }, offset);
        telemetry::serve(shared.clone(), control.clone(), args.port)?;
        let t = shared.clone();
        crawler.on_frame = Some(Box::new(move |f| t.lock().unwrap().record_frame(f)));
        Some(shared)
    } else {
        if args.dry_run {
            crawler.on_frame = Some(Box::new(|f| {
                let t: Vec<String> = f.targets.iter().map(|a| format!("{a:8.3}")).collect();
                println!("  [{}]", t.join(","));
            }));
        }
        None
    };

    Runner { crawler, telemetry, control, stop, interrupt, last_battery: None }.finish(args)
}

fn main() -> ExitCode {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    if argv.first().is_some_and(|a| a == "camera") {
        return camera::main(&argv[1..]);
    }

    let args = match parse_args() {
        Ok(Some(args)) => args,
        Ok(None) => {
            println!("{USAGE}\n  {}", ACTIONS.join(", "));
            return ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("error: {e}\n\n{USAGE}\n  {}", ACTIONS.join(", "));
            return ExitCode::FAILURE;
        }
    };

    let stop = Arc::new(AtomicBool::new(false));
    let interrupt = Arc::new(AtomicBool::new(false));
    let (handler_stop, handler_interrupt) = (stop.clone(), interrupt.clone());
    if let Err(e) = ctrlc::set_handler(move || {
        eprintln!("\nCtrl+C pressed, stopping...");
        handler_stop.store(true, Ordering::Relaxed);
        handler_interrupt.store(true, Ordering::Relaxed);
    }) {
        eprintln!("warning: couldn't install Ctrl+C handler: {e}");
    }

    let result = if args.dry_run {
        start(DryRun, &args, stop, interrupt)
    } else {
        RobotHat::new(&PIN_LIST).and_then(|hat| start(hat, &args, stop, interrupt))
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e:#}");
            ExitCode::FAILURE
        }
    }
}
