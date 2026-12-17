//! A small command-line tool on the host client: ask a robot what it is, read its URDF, watch its
//! joints, and zero or calibrate single drives.
//!
//! ```sh
//! cargo run --example robot -- info
//! cargo run --example robot -- urdf robot.urdf
//! cargo run --example robot -- gravity off
//! cargo run --example robot -- watch
//! cargo run --example robot -- status left 2
//! cargo run --example robot -- zero left 2
//! cargo run --example robot -- calibrate-encoders left 6 --yes
//! cargo run --example robot -- calibrate-motor left 6 --yes
//! cargo run --example robot -- abort left 6
//! cargo run --example robot -- move left 5 20 --yes
//! cargo run --example robot -- move left 6 -10 --scale 0.5 --yes
//! cargo run --example robot -- hold left 60 --scale 0.5 --yes
//! cargo run --example robot -- calibrate-gravity --yes
//! cargo run --example robot -- update host_link.bin --expect 1a2b3c4d
//! ```
//!
//! `--addr <ip>` talks to another robot than `192.168.10.10`. Calibrations move the drive and
//! need `--yes`; make sure the travel is free first. Ctrl+C during a calibration stops the
//! repeats, and the robot aborts it within half a second.
//!
//! `move` energises the arm, holding where it stands, takes one joint the given degrees away
//! from there at [`MOVE_SPEED`] (or `--speed`), holds, takes it back, and returns to Idle.
//! Every joint gets the stiffness scale `--scale` (default 0.3); the robot decides which joints
//! it actually energises. Ctrl+C stops the stream, and the robot's watchdog stops the arm.
//!
//! `calibrate-gravity` runs the robot's own model calibration: the robot takes the arm
//! through its planned poses and motions on its own, fits its gravity (and, where it has
//! them, its friction and inertia) and stores them. It can take half an hour. Ctrl+C stops
//! the stream, the robot's watchdog stops the run, and nothing is stored. `--log f.csv`
//! writes every telemetry frame of the arm `--log-arm` (default left) to `f.csv`: its joint
//! positions, velocities, commanded and measured torques, for a look at the run off the robot.
//!
//! `update` sends a firmware image (the raw bytes, as `objcopy -O binary` makes them) to the
//! robot's controller and starts it, then waits for the robot to answer again and shows the
//! build it runs. With `--expect` it fails unless that is the given `build_id` (hex): the image's
//! own, so that a robot that went back to its old firmware does not pass. Idle only.

use std::process::ExitCode;
use std::time::Duration;

use ruvion_protocol::wire::{self, ServiceAckMsg, ServiceOp};
use ruvion_protocol::{Arm, Robot};

const DEFAULT_ADDR: &str = "192.168.10.10";
/// How fast `move` takes the joint [deg/s], unless `--speed` says otherwise.
const MOVE_SPEED: f32 = 10.0;
/// The fastest `--speed` [deg/s]: well inside what the robot lets a drive's setpoint move.
const MOVE_SPEED_MAX: f32 = 20.0;
/// The largest `move` [deg].
const MOVE_MAX: f32 = 45.0;
/// How long `hold` holds unless told otherwise [s].
const HOLD_SECONDS: f32 = 60.0;
/// The longest `hold` [s].
const HOLD_SECONDS_MAX: f32 = 600.0;
/// The most acceleration `move` asks of a joint [deg/s²]: its speed comes and goes in a
/// half-cosine over `π·v / (2·MOVE_ACCELERATION)`, smooth in acceleration too. Well inside what
/// the robot lets a drive's setpoint do (3 rad/s² at the motor, ~170 deg/s²), so the drive's own
/// limiter never cuts in: a speed that jumped made the joint lag at the start, catch up too fast,
/// and swing past the end by ~0.3°.
const MOVE_ACCELERATION: f32 = 50.0;
/// The most `--repeat` takes.
const MOVE_REPEAT_MAX: u32 = 50;
/// How long `move` holds at either end.
const MOVE_HOLD: Duration = Duration::from_secs(2);
/// The longest a gravity calibration may take before this gives up on it.
const CALIBRATE_TIMEOUT: Duration = Duration::from_secs(60 * 60);

fn usage() -> ExitCode {
    eprintln!(
        "usage: robot [--addr <ip>] <command>\n\
         \n\
         commands:\n\
         \x20 info                               what the robot is and can do\n\
         \x20 urdf [file]                        the URDF the robot runs, to the file or stdout\n\
         \x20 calibration [file]                 what the robot's calibration measured of it; its record to the file\n\
         \x20 gravity <on|off>                   gravity compensation, until the robot restarts (Idle only)\n\
         \x20 arms <left|right|both>             the arms in use, until the robot restarts (Idle only)\n\
         \x20 watch                              joint positions, twice a second\n\
         \x20 status <left|right> <1..7>         a drive and its latest job\n\
         \x20 zero <left|right> <1..7>           store where the drive stands as its zero\n\
         \x20 calibrate-encoders <arm> <drive> --yes   the drive moves\n\
         \x20 calibrate-motor <arm> <drive> --yes      the drive moves, for a free shaft\n\
         \x20 abort <left|right> <1..7>          stop the running job on that drive\n\
         \x20 update-firmware <left|right> <1..8> the robot's firmware for that drive (8: gripper)\n\
         \x20 move <arm> <joint 1..7> <deg> [--scale s] [--speed deg/s] [--repeat n] [--log f.csv] --yes\n\
         \x20                                    energise, move one joint there and back\n\
         \x20 hold <arm> [seconds] [--scale s] --yes\n\
         \x20                                    energise and hold where the arm stands (default 60 s)\n\
         \x20 calibrate-gravity [--log f.csv] [--log-arm <left|right>] --yes\n\
         \x20                                    the robot's model calibration: the arm moves through its range\n\
         \x20 update <image.bin> [--expect <build_id hex>]\n\
         \x20                                    new firmware for the robot's controller (Idle only)"
    );
    ExitCode::from(2)
}

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let mut addr = DEFAULT_ADDR.to_string();
    if let Some(i) = args.iter().position(|a| a == "--addr") {
        if i + 1 >= args.len() {
            return usage();
        }
        addr = args.remove(i + 1);
        args.remove(i);
    }
    let mut log: Option<String> = None;
    if let Some(i) = args.iter().position(|a| a == "--log") {
        let Some(path) = args.get(i + 1).cloned() else {
            return usage();
        };
        log = Some(path);
        args.drain(i..i + 2);
    }
    let mut log_arm = Arm::Left;
    if let Some(i) = args.iter().position(|a| a == "--log-arm") {
        log_arm = match args.get(i + 1).map(String::as_str) {
            Some("left") => Arm::Left,
            Some("right") => Arm::Right,
            _ => return usage(),
        };
        args.drain(i..i + 2);
    }
    let mut scale = 0.3f32;
    if let Some(i) = args.iter().position(|a| a == "--scale") {
        match args.get(i + 1).and_then(|v| v.parse::<f32>().ok()) {
            Some(v) if (0.0..=1.0).contains(&v) => scale = v,
            _ => return usage(),
        }
        args.drain(i..i + 2);
    }
    let mut repeat = 1u32;
    if let Some(i) = args.iter().position(|a| a == "--repeat") {
        match args.get(i + 1).and_then(|v| v.parse::<u32>().ok()) {
            Some(n) if (1..=MOVE_REPEAT_MAX).contains(&n) => repeat = n,
            _ => {
                eprintln!("--repeat: 1 to {MOVE_REPEAT_MAX}");
                return ExitCode::from(2);
            }
        }
        args.drain(i..i + 2);
    }
    let mut speed = MOVE_SPEED;
    if let Some(i) = args.iter().position(|a| a == "--speed") {
        match args.get(i + 1).and_then(|v| v.parse::<f32>().ok()) {
            Some(v) if v > 0.0 && v <= MOVE_SPEED_MAX => speed = v,
            _ => {
                eprintln!("--speed: more than 0, at most {MOVE_SPEED_MAX} deg/s");
                return ExitCode::from(2);
            }
        }
        args.drain(i..i + 2);
    }
    let yes = if let Some(i) = args.iter().position(|a| a == "--yes") {
        args.remove(i);
        true
    } else {
        false
    };
    let Some(command) = args.first().cloned() else {
        return usage();
    };

    // This thread writes the commands of `move`, `hold` and `calibrate-gravity`, every 2 ms: on time.
    if !ruvion_protocol::prefer_periodic_thread(Duration::from_millis(2)) {
        eprintln!("note: the OS did not raise this thread's priority; the stream may be late at times");
    }
    let robot = match Robot::connect(&addr) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("no answer from {addr}: {e}");
            return ExitCode::FAILURE;
        }
    };

    match command.as_str() {
        "info" => info(&robot),
        "urdf" => urdf(&robot, args.get(1).map(String::as_str)),
        "calibration" => calibration(&robot, args.get(1).map(String::as_str)),
        "gravity" => match args.get(1).map(String::as_str) {
            Some("on") => gravity(&robot, true),
            Some("off") => gravity(&robot, false),
            _ => usage(),
        },
        "arms" => match args.get(1).map(String::as_str) {
            Some("left") => select_arms(&robot, wire::ARMS_LEFT),
            Some("right") => select_arms(&robot, wire::ARMS_RIGHT),
            Some("both") => select_arms(&robot, wire::ARMS_BOTH),
            _ => usage(),
        },
        "watch" => watch(&robot),
        "status" | "zero" | "calibrate-encoders" | "calibrate-motor" | "abort" | "update-firmware" => {
            let (Some(arm), Some(drive)) = (
                args.get(1).and_then(|a| arm(a)),
                args.get(2).and_then(|d| d.parse().ok()),
            ) else {
                return usage();
            };
            // 8 is the arm's gripper.
            if !(1..=8).contains(&drive) {
                return usage();
            }
            let op = match command.as_str() {
                "status" => ServiceOp::Status,
                "zero" => ServiceOp::Zero,
                "calibrate-encoders" => ServiceOp::CalibrateEncoders,
                "calibrate-motor" => ServiceOp::CalibrateMotor,
                "update-firmware" => ServiceOp::UpdateFirmware,
                _ => ServiceOp::Abort,
            };
            if op.moves() && !yes {
                eprintln!(
                    "{command} moves the drive: make sure its travel is free, then add --yes"
                );
                return ExitCode::from(2);
            }
            service(&robot, arm, drive, op)
        }
        "move" => {
            let (Some(arm), Some(joint), Some(degrees)) = (
                args.get(1).and_then(|a| arm(a)),
                args.get(2).and_then(|j| j.parse::<usize>().ok()),
                args.get(3).and_then(|d| d.parse::<f32>().ok()),
            ) else {
                return usage();
            };
            if !(1..=7).contains(&joint) || !(degrees.abs() <= MOVE_MAX) {
                eprintln!("move: joint 1..7, at most {MOVE_MAX} degrees");
                return ExitCode::from(2);
            }
            if !yes {
                eprintln!("move energises the arm: make sure the travel is free, then add --yes");
                return ExitCode::from(2);
            }
            move_joint(&robot, arm, joint - 1, degrees, scale, speed, repeat, log.as_deref())
        }
        "hold" => {
            let Some(arm) = args.get(1).and_then(|a| arm(a)) else {
                return usage();
            };
            let seconds = match args.get(2).map(|s| s.parse::<f32>()) {
                None => HOLD_SECONDS,
                Some(Ok(s)) if s > 0.0 && s <= HOLD_SECONDS_MAX => s,
                Some(_) => {
                    eprintln!("hold: more than 0, at most {HOLD_SECONDS_MAX} seconds");
                    return ExitCode::from(2);
                }
            };
            if !yes {
                eprintln!("hold energises the arm: make sure it is free, then add --yes");
                return ExitCode::from(2);
            }
            hold(&robot, arm, seconds, scale)
        }
        "calibrate-gravity" => {
            if !yes {
                eprintln!("the gravity calibration moves the arm through its whole range: make sure it is free, then add --yes");
                return ExitCode::from(2);
            }
            calibrate_gravity(&robot, log.as_deref(), log_arm)
        }
        "update" => {
            let Some(path) = args.get(1) else {
                return usage();
            };
            let expect = match args.iter().position(|a| a == "--expect") {
                None => None,
                Some(i) => match args.get(i + 1).map(|v| u32::from_str_radix(v.trim_start_matches("0x"), 16)) {
                    Some(Ok(id)) => Some(id),
                    _ => return usage(),
                },
            };
            update(&robot, &addr, path, expect)
        }
        _ => usage(),
    }
}

/// How long `update` waits for the robot to answer again after it restarted: a new firmware
/// that does not come up is tried three times, half a minute each, before the old one answers.
const UPDATE_RESTART: Duration = Duration::from_secs(150);

fn update(robot: &Robot, addr: &str, path: &str, expect: Option<u32>) -> ExitCode {
    let image = match std::fs::read(path) {
        Ok(image) => image,
        Err(e) => {
            eprintln!("{path}: {e}");
            return ExitCode::FAILURE;
        }
    };
    let before = match robot.query() {
        Ok(i) => i,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    if before.capabilities & wire::CAP_FIRMWARE_UPDATE == 0 {
        eprintln!("this robot takes no firmware over the link (no CAP_FIRMWARE_UPDATE)");
        return ExitCode::FAILURE;
    }
    println!(
        "robot runs build {:#010x}; sending {} bytes, crc {:#010x}",
        before.build_id,
        image.len(),
        wire::firmware_crc(&image)
    );
    let started = std::time::Instant::now();
    let mut shown = 0;
    let ack = robot.update_firmware(Arm::Left, wire::FIRMWARE_ROBOT, &image, |received, total| {
        let percent = (received as u64 * 100 / total.max(1) as u64) as u32;
        if percent >= shown + 10 || received == total {
            shown = percent;
            println!("  {percent:3} %  {received} of {total} bytes");
        }
    });
    let ack = match ack {
        Ok(ack) => ack,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    if ack.status != wire::FW_APPLYING {
        let why = match (ack.status, ack.reason) {
            (wire::FW_REFUSED, wire::FW_REFUSE_NOT_IDLE) => "refused: the robot is not Idle, or a drive service runs",
            (wire::FW_REFUSED, wire::FW_REFUSE_NO_TARGET) => "refused: no such target",
            (wire::FW_REFUSED, wire::FW_REFUSE_TOO_LARGE) => "refused: larger than the robot has room for",
            (wire::FW_REFUSED, wire::FW_REFUSE_TRIAL) => {
                "refused: the robot's firmware is on trial itself; connect once to confirm it, or wait for it to go back"
            }
            (wire::FW_REFUSED, _) => "refused",
            (wire::FW_FAILED, wire::FW_FAIL_CRC) => "failed: what the robot stored does not match the image's CRC",
            (wire::FW_FAILED, wire::FW_FAIL_FLASH) => "failed: writing the robot's flash",
            (wire::FW_FAILED, wire::FW_FAIL_IMAGE) => "failed: this is not firmware for the robot's controller",
            _ => "not started",
        };
        eprintln!("{why} (status {}, reason {}, {} bytes in)", ack.status, ack.reason, ack.received);
        return ExitCode::FAILURE;
    }
    println!("sent in {:.1} s; the robot restarts into it", started.elapsed().as_secs_f32());
    // The robot is gone while it restarts, and its network port with it: a socket that sent
    // meanwhile may have been routed elsewhere (macOS keeps that route), so the robot is asked
    // through a new one. The new firmware runs on trial until its host confirms it, which
    // connecting does; one that never answers is given up by the robot, and the old one answers.
    std::thread::sleep(Duration::from_millis(500));
    let deadline = std::time::Instant::now() + UPDATE_RESTART;
    let after = loop {
        match Robot::connect(addr).and_then(|robot| robot.query()) {
            Ok(i) => break i,
            Err(_) if std::time::Instant::now() < deadline => {
                std::thread::sleep(Duration::from_millis(200));
                continue;
            }
            Err(e) => {
                eprintln!("the robot does not answer after the update: {e}");
                return ExitCode::FAILURE;
            }
        }
    };
    println!("robot runs build {:#010x} now", after.build_id);
    if after.state_flags & wire::FLAG_TRIAL != 0 {
        eprintln!("it is still on trial: the robot did not take the confirmation");
        return ExitCode::FAILURE;
    }
    match expect {
        Some(id) if id != after.build_id => {
            eprintln!("expected build {id:#010x}: the update did not take");
            ExitCode::FAILURE
        }
        None if after.build_id == before.build_id => {
            println!("(the same build as before: the same firmware again, or it went back to the old one)");
            ExitCode::SUCCESS
        }
        _ => ExitCode::SUCCESS,
    }
}

fn arm(s: &str) -> Option<Arm> {
    match s {
        "left" | "l" | "0" => Some(Arm::Left),
        "right" | "r" | "1" => Some(Arm::Right),
        _ => None,
    }
}

fn info(robot: &Robot) -> ExitCode {
    let i = match robot.query() {
        Ok(i) => i,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    println!("protocol      {}.{}", wire::VERSION, i.protocol_minor);
    let named: Vec<&str> = [
        (wire::CAP_DRIVE_SERVICE, "drive service"),
        (wire::CAP_URDF_READ, "URDF read"),
        (wire::CAP_FIRMWARE_UPDATE, "firmware update"),
        (wire::CAP_DRIVE_FIRMWARE, "drive firmware"),
        (wire::CAP_CALIBRATION_READ, "calibration read"),
        (wire::CAP_ARM_SELECT, "arm selection"),
    ]
        .into_iter()
        .filter(|&(bit, _)| i.capabilities & bit != 0)
        .map(|(_, name)| name)
        .collect();
    println!(
        "capabilities  {:#06x}{}",
        i.capabilities,
        if named.is_empty() { String::new() } else { format!(" ({})", named.join(", ")) }
    );
    println!(
        "state         {} (flags {:#04x}, faults {:#06x})",
        i.state, i.state_flags, i.fault_bits
    );
    println!(
        "build         {:#010x}, model {:#010x}",
        i.build_id, i.model_hash
    );
    println!("arms          {}{}", arms(i.connected), if i.active == i.connected { String::new() } else { format!(" (in use: {})", arms(i.active)) });
    println!("calibrated    {}", arms(i.calib_present));
    println!(
        "stream        {} Hz (divider {}), holds after {} ms, stops after {} ms without a command, gravity comp {}",
        2000 / u32::from(i.stream_divider.max(1)),
        i.stream_divider,
        f32::from(i.hold_ticks) / 2.0,
        f32::from(i.watchdog_ticks) / 2.0,
        if i.gravity_comp != 0 { "on" } else { "off" }
    );
    if i.drive_faults == 0 {
        println!("drive faults  none since the robot started");
    } else {
        println!(
            "drive faults  {} since the robot started; the first: {}",
            i.drive_faults,
            drive_fault(&i.first_drive_fault)
        );
        let recent: Vec<_> = i.recent_drive_faults.iter().filter(|f| f.arm != 0).collect();
        // The first is the only one, or the list starts with it: said once.
        if recent.len() > 1 || recent.first().is_some_and(|f| **f != i.first_drive_fault) {
            println!("              the latest {}, oldest first:", recent.len());
            for f in recent {
                println!("              - {}", drive_fault(f));
            }
        }
    }
    if i.supply_min > 0.0 {
        println!("supply        at least {:.2} V since the robot started (as the drives read it)", i.supply_min);
    }
    let l = i.first_drive_limit;
    let why = limits;
    if i.drive_limits == 0 {
        println!("drive limits  no drive at its power or speed since the robot started");
    } else {
        let arm = match l.arm {
            1 => "left",
            2 => "right",
            _ => "?",
        };
        let drive = if l.drive == 8 { "the gripper".to_string() } else { format!("drive {}", l.drive) };
        println!(
            "drive limits  {} reports of a drive at its power or speed since the robot started; the first: {arm} arm, {drive}, {}, at tick {} ({:.1} s after start)",
            i.drive_limits,
            why(l.code & 0xff),
            l.tick,
            l.tick as f64 / 2000.0
        );
    }
    println!("              any drive reported since the start: {}", why(l.code >> 8));
    if i.cycle_max_us != 0 {
        println!("cycle         computed at most {} us of 500 since the robot started", i.cycle_max_us);
    }
    ExitCode::SUCCESS
}

/// The robot's calibration record (CALIBRATION_READ), as docs/protocol.md lays it out:
/// printed per arm, and its bytes written to `file` if one is given.
fn calibration(robot: &Robot, file: Option<&str>) -> ExitCode {
    let record = match robot.calibration() {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(file) = file {
        if let Err(e) = std::fs::write(file, &record) {
            eprintln!("{file}: {e}");
            return ExitCode::FAILURE;
        }
        println!("{} bytes to {file}", record.len());
    }
    if record.len() < 1232 {
        println!("a record of {} bytes: not the layout this tool prints", record.len());
        return ExitCode::SUCCESS;
    }
    let f = |at: usize| f32::from_le_bytes([record[at], record[at + 1], record[at + 2], record[at + 3]]);
    for (arm, name) in ["left", "right"].into_iter().enumerate() {
        let (g, fr, i) = (arm * 140, 280 + arm * 168, 616 + arm * 308);
        if (0..28).all(|k| f(g + 4 * k) == 0.0) {
            println!("{name} arm: not calibrated");
            continue;
        }
        println!("{name} arm");
        println!("  link  mass [kg]  first moment [kg m]         fit   inertia about the frame origin [kg m2]: xx xy xz yy yz zz");
        for k in 0..7 {
            let m = g + 28 + 12 * k;
            let l = i + 40 * k + 16;
            println!(
                "  {}     {:8.3}   {:7.4} {:7.4} {:7.4}   {:4.2}   {:8.5} {:8.5} {:8.5} {:8.5} {:8.5} {:8.5}",
                k + 1, f(g + 4 * k), f(m), f(m + 4), f(m + 8), f(g + 112 + 4 * k),
                f(l), f(l + 4), f(l + 8), f(l + 12), f(l + 16), f(l + 20)
            );
        }
        println!("  drive  Coulomb +/- [Nm]    viscous +/- [Nm s/rad]  breakaway +/- [Nm]   rotor [kg m2]");
        for k in 0..7 {
            let d = fr + 24 * k;
            println!(
                "  {}      {:7.4} {:7.4}     {:7.4} {:7.4}         {:7.4} {:7.4}      {:9.6}",
                k + 1, f(d), f(d + 4), f(d + 8), f(d + 12), f(d + 16), f(d + 20), f(i + 280 + 4 * k)
            );
        }
    }
    ExitCode::SUCCESS
}

/// Gravity compensation on or off (SESSION_CONFIG). Sticky on the robot until it restarts;
/// only taken while it is Idle. Off, the arm is held by its PD alone, and Operate needs no
/// gravity calibration.
fn gravity(robot: &Robot, on: bool) -> ExitCode {
    let cfg = ruvion_protocol::host::StreamConfig {
        gravity_comp: Some(on),
        ..Default::default()
    };
    match robot.configure(cfg) {
        Ok(ack) => {
            println!("gravity comp {}", if ack.gravity_comp != 0 { "on" } else { "off" });
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

/// The arms in use (SESSION_CONFIG). Sticky on the robot until it restarts; only taken while
/// it is Idle. The arm left out is not energised, and its faults do not stop the other.
fn select_arms(robot: &Robot, mask: u8) -> ExitCode {
    let cfg = ruvion_protocol::host::StreamConfig { arms: Some(mask), ..Default::default() };
    match robot.configure(cfg) {
        Ok(ack) => {
            println!("arms in use   {}", arms(ack.arms));
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

/// The URDF the robot was built from, checked against its hash, to `file` or stdout.
fn urdf(robot: &Robot, file: Option<&str>) -> ExitCode {
    match robot.query() {
        Ok(i) if i.capabilities & wire::CAP_URDF_READ == 0 => {
            eprintln!("this robot does not hand out its URDF (no CAP_URDF_READ)");
            return ExitCode::FAILURE;
        }
        Ok(_) => {}
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    }
    let urdf = match robot.urdf() {
        Ok(u) => u,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    match file {
        Some(path) => {
            if let Err(e) = std::fs::write(path, &urdf) {
                eprintln!("{path}: {e}");
                return ExitCode::FAILURE;
            }
            eprintln!("{} bytes, hash {:#010x}, to {path}", urdf.len(), wire::urdf_hash(urdf.as_bytes()));
        }
        None => print!("{urdf}"),
    }
    ExitCode::SUCCESS
}

fn arms(bits: u8) -> String {
    match bits & 3 {
        0 => "none".into(),
        1 => "left".into(),
        2 => "right".into(),
        _ => "left, right".into(),
    }
}

fn watch(robot: &Robot) -> ExitCode {
    let connected = robot.query().map(|i| i.connected).unwrap_or(3);
    // The lowest and highest each joint has read since the start: push a joint against both of
    // its stops by hand and they are its range.
    let mut low = [[f32::INFINITY; 7]; 2];
    let mut high = [[f32::NEG_INFINITY; 7]; 2];
    let row = |q: &[f32; 7]| -> String {
        q.iter().map(|x| format!("{:7.1}", x.to_degrees())).collect::<Vec<_>>().join(" ")
    };
    loop {
        std::thread::sleep(Duration::from_millis(500));
        let s = match robot.state() {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{e}");
                continue;
            }
        };
        for (i, bit, name, a) in [(0, 1, "left ", &s.left), (1, 2, "right", &s.right)] {
            if connected & bit == 0 {
                continue;
            }
            for k in 0..7 {
                low[i][k] = low[i][k].min(a.position[k]);
                high[i][k] = high[i][k].max(a.position[k]);
            }
            println!("{name} is  [deg] {}", row(&a.position));
            println!("      min [deg] {}", row(&low[i]));
            println!("      max [deg] {}\n", row(&high[i]));
        }
    }
}

fn service(robot: &Robot, arm: Arm, drive: u8, op: ServiceOp) -> ExitCode {
    let mut last = (u8::MAX, u8::MAX);
    let ack = robot.drive_service(
        arm,
        drive,
        op,
        Duration::from_millis(50),
        Duration::from_secs(2),
        |a| {
            if (a.status, a.progress) != last {
                last = (a.status, a.progress);
                println!("{}", describe(a));
            }
        },
    );
    match ack {
        Ok(a)
            if a.status == wire::SVC_DONE
                || op == ServiceOp::Status && a.status != wire::SVC_REFUSED =>
        {
            ExitCode::SUCCESS
        }
        Ok(_) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("{e} (does the robot have the drive service? see `info`)");
            ExitCode::FAILURE
        }
    }
}

/// `LIMIT_*` bits by name.
fn limits(bits: u16) -> String {
    let v: Vec<&str> = [
        (wire::LIMIT_BOARD_HOT, "board hot"),
        (wire::LIMIT_MOTOR_HOT, "motor hot"),
        (wire::LIMIT_POWER, "power/supply"),
        (wire::LIMIT_SPEED, "speed"),
        (wire::LIMIT_TORQUE, "torque asked beyond the drive"),
    ]
    .into_iter()
    .filter(|(b, _)| bits & b != 0)
    .map(|(_, n)| n)
    .collect();
    if v.is_empty() { "none".into() } else { v.join(", ") }
}

/// A drive fault INFO noted, in words: where, the error, what its check found and when.
fn drive_fault(f: &ruvion_protocol::wire::DriveFaultNote) -> String {
    let arm = match f.arm {
        1 => "left",
        2 => "right",
        _ => "?",
    };
    let drive = if f.drive == 8 { "the gripper".to_string() } else { format!("drive {}", f.drive) };
    format!(
        "{arm} arm, {drive}, error {} ({}{}), at tick {} ({:.1} s after start)",
        f.code,
        ruvion_protocol::wire::drive_error_name(f.code),
        ruvion_protocol::wire::drive_error_detail(f.code, f.cause, f.detail).map_or(String::new(), |d| format!(": {d}")),
        f.tick,
        f.tick as f64 / 2000.0
    )
}

fn describe(a: &ServiceAckMsg) -> String {
    let status = match a.status {
        wire::SVC_NONE => "no job".to_string(),
        wire::SVC_RUNNING => format!("running {:3}%", a.progress),
        wire::SVC_DONE => "done".to_string(),
        wire::SVC_FAILED => format!(
            "FAILED: {}",
            match a.reason {
                wire::SVC_FAIL_TIMEOUT => "timeout",
                wire::SVC_FAIL_DRIVE_FAULT => "drive fault",
                wire::SVC_FAIL_NOT_STORED => "not stored",
                wire::SVC_FAIL_HOST_SILENT => "host went silent",
                wire::SVC_FAIL_UNCALIBRATED => "drive is uncalibrated",
                wire::SVC_FAIL_FIRMWARE => "the drive did not take the firmware, or does not run it after its restart",
                _ => "unknown reason",
            }
        ),
        wire::SVC_REFUSED => format!(
            "REFUSED: {}",
            match a.reason {
                wire::SVC_REFUSE_NOT_IDLE => "robot not idle, or a fault is latched",
                wire::SVC_REFUSE_BUSY => "another job is running",
                wire::SVC_REFUSE_NO_DRIVE => "no such drive, or it does not answer",
                wire::SVC_REFUSE_UNSUPPORTED => "this drive cannot be zeroed or calibrated over its bus",
                wire::SVC_REFUSE_FIRMWARE => "the drive runs other firmware than the robot carries for it: update-firmware first",
                _ => "unknown reason",
            }
        ),
        wire::SVC_ABORTED => "aborted".to_string(),
        _ => format!("status {}", a.status),
    };
    let state = match a.drive_state {
        0 => "Check",
        1 => "Uncalibrated",
        2 => "Idle",
        3 => "Run",
        4 => "Calibrate",
        5 => "Calibrated",
        6 => "Fault",
        _ => "no reply",
    };
    let h = &a.health;
    let celsius = |c: Option<f32>| c.map_or("-".to_string(), |c| format!("{c:.0}"));
    let volts = |v: Option<f32>| v.map_or("-".to_string(), |v| format!("{v:.2}"));
    let mut health = String::new();
    if *h != wire::DriveHealth::UNKNOWN {
        health = format!(
            "\n  board {} C, motor NTC {} C, winding {} C | supply {} V, lowest {} V",
            celsius(h.board_celsius),
            celsius(h.ntc_celsius),
            celsius(h.winding_celsius),
            volts(h.supply),
            volts(h.supply_min),
        );
    }
    if let Some(bits) = h.limited.filter(|&b| b != 0) {
        health += &format!(", limited by {}", limits(u16::from(bits)));
    }
    format!(
        "drive {}: {status} | drive {state}, error {} ({}), reads {:.2} deg{health}",
        a.drive,
        a.drive_error,
        ruvion_protocol::wire::drive_error_name(u16::from(a.drive_error)),
        a.position.to_degrees()
    )
}

fn move_joint(
    robot: &Robot,
    arm: Arm,
    k: usize,
    degrees: f32,
    scale: f32,
    speed: f32,
    repeat: u32,
    log: Option<&str>,
) -> ExitCode {
    use std::io::Write as _;
    let mut log = match log.map(std::fs::File::create).transpose() {
        Ok(f) => f.map(std::io::BufWriter::new),
        Err(e) => {
            eprintln!("log: {e}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(f) = log.as_mut() {
        let _ = writeln!(f, "t_s,segment,target_deg,position_deg,velocity_dps,torque_nm,robot_tick");
    }
    let t0 = std::time::Instant::now();
    let mut last_tick = None;
    let side = |s: &ruvion_protocol::RobotState| match arm {
        Arm::Left => s.left,
        Arm::Right => s.right,
    };
    if let Err(e) = robot.operate([scale; 7], Duration::from_secs(5)) {
        eprintln!("could not operate: {e}");
        return ExitCode::FAILURE;
    }
    let start = match robot.state() {
        Ok(s) => side(&s).position,
        Err(e) => {
            eprintln!("{e}");
            let _ = robot.idle(Duration::from_secs(5));
            return ExitCode::FAILURE;
        }
    };
    println!(
        "operating, J{} at {:.1} deg, scale {scale}: {:+.1} deg and back at {speed} deg/s, {repeat}x",
        k + 1,
        start[k].to_degrees(),
        degrees
    );

    // The robot ramps the gains in over its first second; move only once they are all there.
    std::thread::sleep(Duration::from_millis(1200));

    let out = Ramp::new(degrees.to_radians(), speed.to_radians());
    let back = Ramp::new(-degrees.to_radians(), speed.to_radians());
    let still = Ramp::still(MOVE_HOLD);
    let once = [(out, "out"), (still, "hold"), (back, "back"), (still, "hold")];
    let segments = (0..repeat).flat_map(|_| once);
    let mut target = start[k];
    let mut ok = true;
    'run: for (ramp, name) in segments {
        let begin = std::time::Instant::now();
        let from = target;
        let mut next_print = begin;
        let length = ramp.duration();
        loop {
            let elapsed = begin.elapsed().min(length);
            let (offset, velocity) = ramp.at(elapsed.as_secs_f32());
            target = from + offset;
            let mut command = wire::ArmCommand {
                target_position: start,
                target_velocity: [0.0; 7],
                target_acceleration: [0.0; 7],
                stamp_us: 0,
                tau_ff: [0.0; 7],
                scale: [scale; 7],
            };
            command.target_position[k] = target;
            command.target_velocity[k] = velocity;
            robot.set_command(arm, command);
            if let Ok(s) = robot.state() {
                if let Some(f) = log.as_mut().filter(|_| last_tick != Some(s.tick)) {
                    last_tick = Some(s.tick);
                    let a = side(&s);
                    let _ = writeln!(
                        f,
                        "{:.4},{name},{:.3},{:.3},{:.2},{:.4},{}",
                        t0.elapsed().as_secs_f64(),
                        target.to_degrees(),
                        a.position[k].to_degrees(),
                        a.velocity[k].to_degrees(),
                        a.torque_act[k],
                        s.tick
                    );
                }
                if s.fault_latched {
                    eprintln!("the robot latched a fault (bits {:#06x})", s.fault_bits);
                    ok = false;
                    break 'run;
                }
                if std::time::Instant::now() >= next_print {
                    next_print += Duration::from_millis(250);
                    println!(
                        "{name:4}  target {:7.1}  is {:7.1}  [deg]",
                        target.to_degrees(),
                        side(&s).position[k].to_degrees()
                    );
                }
            }
            if elapsed >= length {
                break;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    match robot.idle(Duration::from_secs(5)) {
        Ok(()) => println!("idle"),
        Err(e) => {
            eprintln!("going idle: {e}");
            ok = false;
        }
    }
    if ok { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

/// Energises the arm where it stands and holds it there for `seconds`, printing where the
/// operated joints are twice a second. Ctrl+C ends the stream early; the robot's watchdog then
/// stops the arm.
fn hold(robot: &Robot, arm: Arm, seconds: f32, scale: f32) -> ExitCode {
    let side = |s: &ruvion_protocol::RobotState| match arm {
        Arm::Left => s.left,
        Arm::Right => s.right,
    };
    if let Err(e) = robot.operate([scale; 7], Duration::from_secs(5)) {
        eprintln!("could not operate: {e}");
        return ExitCode::FAILURE;
    }
    let start = match robot.state() {
        Ok(s) => side(&s).position,
        Err(e) => {
            eprintln!("{e}");
            let _ = robot.idle(Duration::from_secs(5));
            return ExitCode::FAILURE;
        }
    };
    let degrees = |q: &[f32; 7]| -> String {
        q.iter().map(|x| format!("{:7.2}", x.to_degrees())).collect::<Vec<_>>().join(" ")
    };
    println!("holding for {seconds} s at scale {scale} (Ctrl+C ends it early)");
    println!("target [deg] {}", degrees(&start));
    let command = wire::ArmCommand {
        target_position: start,
        target_velocity: [0.0; 7],
        target_acceleration: [0.0; 7],
        stamp_us: 0,
        tau_ff: [0.0; 7],
        scale: [scale; 7],
    };
    let end = std::time::Instant::now() + Duration::from_secs_f32(seconds);
    let mut next_print = std::time::Instant::now() + Duration::from_millis(500);
    let mut ok = true;
    // Written every 2 ms like `move`, rather than left to the library's heartbeat alone: a
    // process that only sleeps lets macOS stretch its timers past the robot's 20 ms watchdog.
    while std::time::Instant::now() < end {
        robot.set_command(arm, command);
        if std::time::Instant::now() >= next_print {
            next_print += Duration::from_millis(500);
            match robot.state() {
                Ok(s) if s.fault_latched => {
                    eprintln!("the robot latched a fault (bits {:#06x})", s.fault_bits);
                    ok = false;
                    break;
                }
                Ok(s) => {
                    let (gap, call) = robot.take_send_timing();
                    println!(
                        "is     [deg] {}   (sends at most {:.1} ms apart, send() at most {:.1} ms)",
                        degrees(&side(&s).position),
                        gap.as_secs_f64() * 1e3,
                        call.as_secs_f64() * 1e3
                    )
                }
                Err(e) => eprintln!("{e}"),
            }
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    match robot.idle(Duration::from_secs(5)) {
        Ok(()) => println!("idle"),
        Err(e) => {
            eprintln!("going idle: {e}");
            ok = false;
        }
    }
    if ok { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

fn calibrate_gravity(robot: &Robot, log: Option<&str>, log_arm: Arm) -> ExitCode {
    use std::io::Write as _;
    let mut log = match log.map(std::fs::File::create).transpose() {
        Ok(f) => f.map(std::io::BufWriter::new),
        Err(e) => {
            eprintln!("log: {e}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(f) = log.as_mut() {
        let cols = |name: &str| (1..=7).map(|k| format!("{name}{k}")).collect::<Vec<_>>().join(",");
        let _ = writeln!(
            f,
            "t_s,robot_tick,progress,{},{},{},{}",
            cols("q_rad_"),
            cols("v_rps_"),
            cols("tau_cmd_nm_"),
            cols("tau_act_nm_")
        );
    }
    let mut last_tick = None;
    let started = std::time::Instant::now();
    let begin = match robot.calibrate_begin(started + Duration::from_secs(10)) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("could not start: {e}");
            return ExitCode::FAILURE;
        }
    };
    println!("gravity calibration asked for -- the arm moves through its range (Ctrl+C stops it, nothing is stored)");
    // The robot runs the calibration itself and ignores what is commanded; the command is only
    // written to keep the stream punctual (see `hold`).
    let keep_alive = wire::ArmCommand {
        target_position: [0.0; 7],
        target_velocity: [0.0; 7],
        target_acceleration: [0.0; 7],
        stamp_us: 0,
        tau_ff: [0.0; 7],
        scale: [0.0; 7],
    };
    let mut next_print = started;
    let outcome = loop {
        if let Some(r) = robot.calibrate_poll(begin, Duration::ZERO) {
            break r;
        }
        if started.elapsed() > CALIBRATE_TIMEOUT {
            break Err(ruvion_protocol::HostError::Timeout("the calibration to end"));
        }
        robot.set_command(Arm::Left, keep_alive);
        robot.set_command(Arm::Right, keep_alive);
        if let Some(f) = log.as_mut() {
            if let Ok(s) = robot.state() {
                if last_tick != Some(s.tick) {
                    last_tick = Some(s.tick);
                    let a = match log_arm {
                        Arm::Left => s.left,
                        Arm::Right => s.right,
                    };
                    let j = |v: &[f32; 7], d: usize| v.iter().map(|x| format!("{x:.d$}")).collect::<Vec<_>>().join(",");
                    let _ = writeln!(
                        f,
                        "{:.4},{},{},{},{},{},{}",
                        started.elapsed().as_secs_f64(),
                        s.tick,
                        s.calib_progress,
                        j(&a.position, 5),
                        j(&a.velocity, 4),
                        j(&a.torque_cmd, 4),
                        j(&a.torque_act, 4)
                    );
                }
            }
        }
        if std::time::Instant::now() >= next_print {
            next_print += Duration::from_secs(2);
            let (gap, call) = robot.take_send_timing();
            match robot.state() {
                Ok(s) => println!(
                    "{:5.0} s  {:?}  {:3} %   (sends at most {:.1} ms apart, send() at most {:.1} ms)",
                    started.elapsed().as_secs_f32(),
                    s.mode,
                    s.calib_progress,
                    gap.as_secs_f64() * 1e3,
                    call.as_secs_f64() * 1e3
                ),
                Err(e) => eprintln!("{e}"),
            }
        }
        std::thread::sleep(Duration::from_millis(2));
    };
    robot.calibrate_end();
    if let Some(mut f) = log {
        let _ = f.flush();
    }
    match outcome {
        Ok(()) => {
            println!("{:5.0} s  Idle  100 %", started.elapsed().as_secs_f32());
            println!("done after {:.0} s: the robot stored its gravity calibration", started.elapsed().as_secs_f32());
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("calibration ended without a result: {e}");
            ExitCode::FAILURE
        }
    }
}

/// One move of `distance` at `speed` [rad, rad/s], from rest to rest: the speed rises and falls
/// in a half-cosine at the ends and stays at `speed` in between. Or, with distance 0, standing
/// still for a while.
#[derive(Clone, Copy)]
struct Ramp {
    distance: f32,
    speed: f32,
    /// How long the speed takes to rise, and to fall [s].
    ramp: f32,
    /// How long it stays at `speed` [s].
    cruise: f32,
}

impl Ramp {
    fn new(distance: f32, speed: f32) -> Self {
        let acceleration = MOVE_ACCELERATION.to_radians();
        // The half-cosine's peak acceleration is π·v / (2·t_ramp); the ramps cover v·t_ramp of
        // the way, so a short move gets a lower speed rather than a harder ramp.
        let full = core::f32::consts::FRAC_PI_2 * speed / acceleration;
        let speed = if speed * full <= distance.abs() {
            speed
        } else {
            (distance.abs() * acceleration / core::f32::consts::FRAC_PI_2).sqrt()
        };
        let ramp = core::f32::consts::FRAC_PI_2 * speed / acceleration;
        let cruise = (distance.abs() / speed - ramp).max(0.0);
        Self { distance, speed, ramp, cruise }
    }

    fn still(hold: Duration) -> Self {
        Self { distance: 0.0, speed: 0.0, ramp: 0.0, cruise: hold.as_secs_f32() }
    }

    fn duration(&self) -> Duration {
        Duration::from_secs_f32(2.0 * self.ramp + self.cruise)
    }

    /// (how far along, at what velocity) after `t` [s], signed like the distance.
    fn at(&self, t: f32) -> (f32, f32) {
        if self.distance == 0.0 {
            return (0.0, 0.0);
        }
        let (v, r) = (self.speed, self.ramp);
        let pi = core::f32::consts::PI;
        // Rising: v·(1 − cos(π·t/r))/2, which covers v·r/2 by t = r.
        let rising = |t: f32| (v * (t / 2.0 - r / (2.0 * pi) * (pi * t / r).sin()), v * (1.0 - (pi * t / r).cos()) / 2.0);
        let total = self.distance.abs();
        let (along, velocity) = if t <= 0.0 {
            (0.0, 0.0)
        } else if t < r {
            rising(t)
        } else if t < r + self.cruise {
            (v * r / 2.0 + v * (t - r), v)
        } else if t < 2.0 * r + self.cruise {
            // Falling is rising backwards from the end.
            let (left, velocity) = rising(2.0 * r + self.cruise - t);
            (total - left, velocity)
        } else {
            (total, 0.0)
        };
        (self.distance.signum() * along, self.distance.signum() * velocity)
    }
}
