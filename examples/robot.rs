//! A small command-line tool on the host client: ask a robot what it is, watch its joints, and
//! zero or calibrate single drives.
//!
//! ```sh
//! cargo run --example robot -- info
//! cargo run --example robot -- watch
//! cargo run --example robot -- status left 2
//! cargo run --example robot -- zero left 2
//! cargo run --example robot -- calibrate-encoders left 6 --yes
//! cargo run --example robot -- calibrate-motor left 6 --yes
//! cargo run --example robot -- abort left 6
//! ```
//!
//! `--addr <ip>` talks to another robot than `192.168.10.10`. Calibrations move the drive and
//! need `--yes`; make sure the travel is free first. Ctrl+C during a calibration stops the
//! repeats, and the robot aborts it within half a second.

use std::process::ExitCode;
use std::time::Duration;

use ruvion_protocol::wire::{self, ServiceAckMsg, ServiceOp};
use ruvion_protocol::{Arm, Robot};

const DEFAULT_ADDR: &str = "192.168.10.10";

fn usage() -> ExitCode {
    eprintln!(
        "usage: robot [--addr <ip>] <command>\n\
         \n\
         commands:\n\
         \x20 info                               what the robot is and can do\n\
         \x20 watch                              joint positions, twice a second\n\
         \x20 status <left|right> <1..7>         a drive and its latest job\n\
         \x20 zero <left|right> <1..7>           store where the drive stands as its zero\n\
         \x20 calibrate-encoders <arm> <drive> --yes   the drive moves\n\
         \x20 calibrate-motor <arm> <drive> --yes      the drive moves, for a free shaft\n\
         \x20 abort <left|right> <1..7>          stop the running job on that drive"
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
    let yes = if let Some(i) = args.iter().position(|a| a == "--yes") {
        args.remove(i);
        true
    } else {
        false
    };
    let Some(command) = args.first().cloned() else {
        return usage();
    };

    let robot = match Robot::connect(&addr) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("no answer from {addr}: {e}");
            return ExitCode::FAILURE;
        }
    };

    match command.as_str() {
        "info" => info(&robot),
        "watch" => watch(&robot),
        "status" | "zero" | "calibrate-encoders" | "calibrate-motor" | "abort" => {
            let (Some(arm), Some(drive)) = (
                args.get(1).and_then(|a| arm(a)),
                args.get(2).and_then(|d| d.parse().ok()),
            ) else {
                return usage();
            };
            if !(1..=7).contains(&drive) {
                return usage();
            }
            let op = match command.as_str() {
                "status" => ServiceOp::Status,
                "zero" => ServiceOp::Zero,
                "calibrate-encoders" => ServiceOp::CalibrateEncoders,
                "calibrate-motor" => ServiceOp::CalibrateMotor,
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
        _ => usage(),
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
    println!(
        "capabilities  {:#06x}{}",
        i.capabilities,
        if i.capabilities & wire::CAP_DRIVE_SERVICE != 0 {
            " (drive service)"
        } else {
            ""
        }
    );
    println!(
        "state         {} (flags {:#04x}, faults {:#06x})",
        i.state, i.state_flags, i.fault_bits
    );
    println!(
        "build         {:#010x}, model {:#010x}",
        i.build_id, i.model_hash
    );
    println!("arms          {}", arms(i.connected));
    println!("calibrated    {}", arms(i.calib_present));
    println!(
        "stream        {} Hz (divider {}), watchdog {} ticks, gravity comp {}",
        2000 / u32::from(i.stream_divider.max(1)),
        i.stream_divider,
        i.watchdog_ticks,
        if i.gravity_comp != 0 { "on" } else { "off" }
    );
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
    loop {
        std::thread::sleep(Duration::from_millis(500));
        let s = match robot.state() {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{e}");
                continue;
            }
        };
        for (bit, name, a) in [(1, "left ", &s.left), (2, "right", &s.right)] {
            if connected & bit == 0 {
                continue;
            }
            let q: Vec<String> = a
                .position
                .iter()
                .map(|x| format!("{:7.1}", x.to_degrees()))
                .collect();
            println!("{name} [deg] {}", q.join(" "));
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
                _ => "unknown reason",
            }
        ),
        wire::SVC_REFUSED => format!(
            "REFUSED: {}",
            match a.reason {
                wire::SVC_REFUSE_NOT_IDLE => "robot not idle, or a fault is latched",
                wire::SVC_REFUSE_BUSY => "another job is running",
                wire::SVC_REFUSE_NO_DRIVE => "no such drive, or it does not answer",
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
    format!(
        "drive {}: {status} | drive {state}, error {}, reads {:.2} deg",
        a.drive,
        a.drive_error,
        a.position.to_degrees()
    )
}
