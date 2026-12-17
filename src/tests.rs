//! Tests: wire round-trips + fuzz-safety, the session state machine's
//! transition matrix, the sticky session config, the client core and the drive
//! service desk. The wire tests are the executable form of `docs/protocol.md` §3.

use crate::session::{Action, Mode, Session, SessionParams, TickStatus};
use crate::wire::{self, ArmCommand, ArmTelemetry, CommandMsg, DesiredMode, GripperCommand, GripperTelemetry, HostMsg, RobotMsg};

// The tiro_v1 limit set, as sample INFO content.
const TAU: [f32; 7] = [77.0, 77.0, 46.0, 46.0, 10.4, 10.4, 1.4];
const VMAX: [f32; 7] = [0.94248, 0.94248, 1.3823, 1.3823, 3.45575, 3.45575, 34.5575];
const AMAX: [f32; 7] = [4.71239, 4.71239, 6.9115, 6.9115, 17.27876, 17.27876, 172.7876];
const KP_MAX: [f32; 7] = [3000.0, 3000.0, 2200.0, 2200.0, 400.0, 400.0, 10.0];
const KD_MAX: [f32; 7] = [230.0, 230.0, 120.0, 120.0, 10.0, 10.0, 0.05];

fn approx(a: f32, b: f32, tol: f32) {
    assert!((a - b).abs() < tol, "{a} != {b}");
}

// ---- wire ----------------------------------------------------------------------

fn sample_arm_command(seed: f32) -> ArmCommand {
    ArmCommand {
        target_position: core::array::from_fn(|k| seed + k as f32 * 0.1),
        target_velocity: core::array::from_fn(|k| -seed + k as f32 * 0.01),
        target_acceleration: core::array::from_fn(|k| seed * 2.0 - k as f32),
        tau_ff: core::array::from_fn(|k| seed * (k as f32 - 3.0)),
        scale: core::array::from_fn(|k| k as f32 / 7.0),
        stamp_us: 0x8000_0000 + (seed * 1000.0) as u32,
    }
}

fn sample_command() -> CommandMsg {
    CommandMsg {
        seq: 12345,
        desired: DesiredMode::Operate,
        left: sample_arm_command(0.5),
        right: sample_arm_command(-0.25),
        left_gripper: GripperCommand { force: 12.5 },
        right_gripper: GripperCommand::ZERO,
    }
}

#[test]
fn command_roundtrip() {
    let m = sample_command();
    let mut buf = [0u8; wire::MAX_LEN];
    let n = wire::encode_command(&m, &mut buf).unwrap();
    assert_eq!(n, wire::COMMAND_LEN);
    assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::Command(m)));
}

#[test]
fn query_and_config_roundtrip() {
    let mut buf = [0u8; wire::MAX_LEN];
    let q = wire::QueryMsg { token: 77 };
    let n = wire::encode_query(&q, &mut buf).unwrap();
    assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::Query(q)));

    let c = wire::SessionConfigMsg {
        token: 9,
        gain_derate: 0.5,
        vel_derate: 0.8,
        stream_divider: 4,
        gravity_comp: wire::GRAV_COMP_OFF,
        arms: wire::ARMS_RIGHT,
    };
    let n = wire::encode_session_config(&c, &mut buf).unwrap();
    assert_eq!(n, wire::SESSION_CONFIG_LEN);
    assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::Config(c)));
    // Naming no arms it is the message older firmware takes, and an older host's reads.
    let c = wire::SessionConfigMsg { arms: 0, ..c };
    let n = wire::encode_session_config(&c, &mut buf).unwrap();
    assert_eq!(n, wire::SESSION_CONFIG_LEN_ALPHA7);
    assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::Config(c)));
}

#[test]
fn urdf_read_roundtrip() {
    let mut buf = [0u8; wire::MAX_LEN];
    let m = wire::UrdfReadMsg { token: 0x5552_4446, offset: 3072 };
    let n = wire::encode_urdf_read(&m, &mut buf).unwrap();
    assert_eq!(n, wire::URDF_READ_LEN);
    assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::UrdfRead(m)));

    let m = wire::CalibrationReadMsg { token: 0x4341_4C49, offset: 1024 };
    let n = wire::encode_calibration_read(&m, &mut buf).unwrap();
    assert_eq!(n, wire::CALIBRATION_READ_LEN);
    assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::CalibrationRead(m)));
    // A record longer than one chunk: the second chunk carries the rest, a third none.
    let record: std::vec::Vec<u8> = (0..1232u32).map(|i| (i * 7) as u8).collect();
    let hash = wire::urdf_hash(&record);
    for (offset, carried) in [(0u32, 1024usize), (1024, 208), (1232, 0)] {
        let n = wire::encode_calibration_chunk(9, offset, &record, hash, &mut buf).unwrap();
        let (c, data) = wire::parse_calibration_chunk(&buf[..n]).unwrap();
        assert_eq!(c, wire::CalibrationChunkMsg { token: 9, total_len: 1232, offset, hash });
        assert_eq!(data, &record[offset as usize..offset as usize + carried]);
        assert_eq!(wire::parse_urdf_chunk(&buf[..n]), None);
    }
    // Exact length, like every fixed datagram.
    assert_eq!(wire::parse_host(&buf[..n - 1]), None);
    // 0x04 stays retired: the same bytes under the old type are dropped.
    buf[3] = 0x04;
    assert_eq!(wire::parse_host(&buf[..n]), None);
}

#[test]
fn urdf_chunks_reassemble_the_whole_urdf() {
    // Not a multiple of the chunk size, so the last chunk is a short one.
    let urdf: Vec<u8> = (0..2 * wire::URDF_CHUNK_MAX + 300).map(|i| (i * 7 % 251) as u8).collect();
    let hash = wire::urdf_hash(&urdf);
    let mut buf = [0u8; wire::MAX_LEN];
    let mut got = Vec::new();
    let mut chunks = 0;
    loop {
        let n = wire::encode_urdf_chunk(9, got.len() as u32, &urdf, hash, &mut buf).unwrap();
        let (m, data) = wire::parse_urdf_chunk(&buf[..n]).unwrap();
        assert_eq!((m.token, m.total_len, m.offset, m.urdf_hash), (9, urdf.len() as u32, got.len() as u32, hash));
        if data.is_empty() {
            break;
        }
        assert!(data.len() <= wire::URDF_CHUNK_MAX);
        got.extend_from_slice(data);
        chunks += 1;
    }
    assert_eq!(chunks, 3);
    assert_eq!(got, urdf);
    assert_eq!(wire::urdf_hash(&got), hash);
}

#[test]
fn urdf_chunk_past_the_end_is_empty_and_bad_chunks_are_dropped() {
    let urdf = b"<robot name=\"x\"/>";
    let hash = wire::urdf_hash(urdf);
    let mut buf = [0u8; wire::MAX_LEN];
    let n = wire::encode_urdf_chunk(1, 1_000_000, urdf, hash, &mut buf).unwrap();
    assert_eq!(n, wire::URDF_CHUNK_HEADER_LEN);
    let (m, data) = wire::parse_urdf_chunk(&buf[..n]).unwrap();
    assert_eq!((m.total_len, m.offset, data.len()), (urdf.len() as u32, 1_000_000, 0));

    let n = wire::encode_urdf_chunk(1, 0, urdf, hash, &mut buf).unwrap();
    // Claims more bytes than the URDF it says it is from.
    let mut bad = buf;
    bad[8..12].copy_from_slice(&3u32.to_le_bytes());
    assert_eq!(wire::parse_urdf_chunk(&bad[..n]), None);
    // Too short for its own header, or not a chunk at all.
    assert_eq!(wire::parse_urdf_chunk(&buf[..wire::URDF_CHUNK_HEADER_LEN - 1]), None);
    let mut other = buf;
    other[3] = wire::MSG_INFO;
    assert_eq!(wire::parse_urdf_chunk(&other[..n]), None);
    // A chunk is a robot→host datagram; neither parser of fixed datagrams takes it.
    assert_eq!(wire::parse_host(&buf[..n]), None);
    assert_eq!(wire::parse_robot(&buf[..n]), None);
}

#[test]
fn urdf_hash_is_fnv1a() {
    // The published FNV-1a test vectors, so a host's own copy can be checked against them.
    assert_eq!(wire::urdf_hash(b""), 0x811c_9dc5);
    assert_eq!(wire::urdf_hash(b"a"), 0xe40c_292c);
    assert_eq!(wire::urdf_hash(b"foobar"), 0xbf9c_f968);
}

#[test]
fn firmware_crc_is_zlibs() {
    // The CRC-32 check value, and the same over pieces, as a robot reading flash back computes it.
    assert_eq!(wire::firmware_crc(b"123456789"), 0xCBF4_3926);
    let pieces = [b"1234".as_slice(), b"5", b"6789"];
    assert_eq!(!pieces.iter().fold(!0, |crc, p| wire::firmware_crc_update(crc, p)), 0xCBF4_3926);
}

#[test]
fn firmware_write_apply_ack_roundtrip() {
    let mut buf = [0u8; wire::MAX_LEN];
    let image: Vec<u8> = (0..1500).map(|i| (i * 13 % 251) as u8).collect();
    let w = wire::FirmwareWriteMsg {
        token: 41,
        arm: crate::Arm::Right,
        drive: wire::FIRMWARE_ROBOT,
        total_len: image.len() as u32,
        image_crc: wire::firmware_crc(&image),
        offset: 1024,
    };
    let n = wire::encode_firmware_write(&w, &image[1024..], &mut buf).unwrap();
    assert_eq!(n, wire::FIRMWARE_WRITE_HEADER_LEN + 476);
    assert_eq!(wire::parse_firmware_write(&buf[..n]), Some((w, &image[1024..])));
    // Not a HostMsg: it carries borrowed bytes.
    assert_eq!(wire::parse_host(&buf[..n]), None);
    // A full piece is the longest datagram there is.
    assert_eq!(
        wire::encode_firmware_write(&wire::FirmwareWriteMsg { offset: 0, ..w }, &image[..1024], &mut buf),
        Some(wire::MAX_LEN)
    );

    let a = wire::FirmwareApplyMsg { token: 42, arm: crate::Arm::Left, drive: 0, total_len: 1500, image_crc: w.image_crc };
    let n = wire::encode_firmware_apply(&a, &mut buf).unwrap();
    assert_eq!(n, wire::FIRMWARE_APPLY_LEN);
    assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::FirmwareApply(a)));

    let c = wire::FirmwareConfirmMsg { token: 43, arm: crate::Arm::Left, drive: 0, build_id: 0xac56_b374 };
    let n = wire::encode_firmware_confirm(&c, &mut buf).unwrap();
    assert_eq!(n, wire::FIRMWARE_CONFIRM_LEN);
    assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::FirmwareConfirm(c)));

    let k = wire::FirmwareAckMsg {
        token: 42,
        arm: crate::Arm::Left,
        drive: 0,
        status: wire::FW_REFUSED,
        reason: wire::FW_REFUSE_OUT_OF_ORDER,
        received: 1024,
        total_len: 1500,
        image_crc: w.image_crc,
    };
    let n = wire::encode_firmware_ack(&k, &mut buf).unwrap();
    assert_eq!(n, wire::FIRMWARE_ACK_LEN);
    assert_eq!(wire::parse_robot(&buf[..n]), Some(RobotMsg::FirmwareAck(k)));
}

#[test]
fn a_firmware_write_that_does_not_hold_together_is_dropped() {
    let mut buf = [0u8; wire::MAX_LEN + 1];
    let w = wire::FirmwareWriteMsg {
        token: 1,
        arm: crate::Arm::Left,
        drive: 0,
        total_len: 2000,
        image_crc: 0,
        offset: 1500,
    };
    // Past the end of the image it claims to be from.
    let n = wire::encode_firmware_write(&w, &[0; 600], &mut buf).unwrap();
    assert_eq!(wire::parse_firmware_write(&buf[..n]), None);
    // No bytes, or more than a piece.
    assert_eq!(wire::encode_firmware_write(&w, &[], &mut buf), None);
    let n = wire::encode_firmware_write(&wire::FirmwareWriteMsg { offset: 0, ..w }, &[0; 1024], &mut buf).unwrap();
    buf[n] = 0;
    assert_eq!(wire::parse_firmware_write(&buf[..n + 1]), None);
    // A target past the gripper.
    let n = wire::encode_firmware_write(&wire::FirmwareWriteMsg { offset: 0, drive: 9, ..w }, &[0; 10], &mut buf).unwrap();
    assert_eq!(wire::parse_firmware_write(&buf[..n]), None);
}

#[test]
fn command_reserved_bytes_stay_zero() {
    // Bytes 8..12 carried the connection nonce before the connection model was
    // retired. They are reserved now: encode must zero them (a client that still
    // sets them is simply ignored). The length: 16 + 2 arm blocks of 144
    // (angles, rates, accelerations, feedforward, scale, the stamp) + 2
    // gripper blocks of 24 (the same, for one axis).
    let mut buf = [0u8; wire::MAX_LEN];
    let n = wire::encode_command(&sample_command(), &mut buf).unwrap();
    assert_eq!(n, 352);
    assert_eq!(&buf[8..12], &[0, 0, 0, 0]);
    // A stale client's leftover nonce bytes parse to the SAME command.
    let mut legacy = buf;
    legacy[8..12].copy_from_slice(&0xDEAD_BEEFu32.to_le_bytes());
    assert_eq!(wire::parse_host(&legacy[..n]), wire::parse_host(&buf[..n]));
}

#[test]
fn telemetry_info_ack_roundtrip() {
    let mut buf = [0u8; wire::MAX_LEN];
    let t = wire::TelemetryMsg {
        tick: 999,
        state: 1,
        state_flags: wire::FLAG_BUS_HEALTHY | wire::FLAG_CALIB_PRESENT,
        fault_bits: 0,
        last_cmd_seq: 12344,
        cmd_age_ticks: 3,
        evt_seq: 2,
        evt_code: wire::EVT_OPERATE_REJECTED,
        evt_detail: wire::REJ_NO_CALIB,
        left: ArmTelemetry::ZERO,
        right: ArmTelemetry {
            position: [0.1; 7],
            velocity: [-0.2; 7],
            torque_cmd: [1.5; 7],
            torque_act: [1.4; 7],
        },
        calib_progress: 42,
        left_gripper: GripperTelemetry { present: true, opening: 0.031, velocity: -0.05, force_cmd: 20.0, force_act: 18.5 },
        right_gripper: GripperTelemetry::NONE,
    };
    let n = wire::encode_telemetry(&t, &mut buf).unwrap();
    assert_eq!(n, wire::TELEMETRY_LEN);
    assert_eq!(wire::parse_robot(&buf[..n]), Some(RobotMsg::Telemetry(t)));

    let i = wire::InfoMsg {
        token: 5,
        protocol_minor: crate::PROTOCOL_MINOR,
        capabilities: wire::CAP_DRIVE_SERVICE,
        state: 0,
        state_flags: 0,
        fault_bits: wire::FAULT_DRIVE_DROPOUT,
        build_id: 0xABCD_1234,
        model_hash: 0x5555_AAAA,
        connected: 0b10,
        calib_present: 0b10,
        active: 0b10,
        tau_limit: TAU,
        v_max: VMAX,
        a_max: AMAX,
        kp_max: KP_MAX,
        kd_max: KD_MAX,
        pos_lo: [-1.0; 7],
        pos_hi: [1.0; 7],
        gain_derate: 1.0,
        vel_derate: 1.0,
        stream_divider: 8,
        watchdog_ticks: 40,
        hold_ticks: 40,
        gravity_comp: 0,
        first_drive_fault: wire::DriveFaultNote { arm: 1, drive: 6, code: 17, tick: 0x0102_0304, cause: 2, detail: 0x0020_0201 },
        drive_faults: 3,
        cycle_max_us: 412,
        supply_min: 22.5,
        first_drive_limit: wire::DriveFaultNote { arm: 1, drive: 2, code: wire::LIMIT_POWER, tick: 0x0506_0708, cause: 0, detail: 0 },
        drive_limits: 17,
        recent_drive_faults: {
            let mut recent = [wire::DriveFaultNote::NONE; wire::RECENT_DRIVE_FAULTS];
            recent[0] = wire::DriveFaultNote { arm: 1, drive: 6, code: 17, tick: 0x0102_0304, cause: 2, detail: 0x0020_0201 };
            recent[1] = wire::DriveFaultNote { arm: 2, drive: 8, code: 25, tick: 0x0102_0400, cause: 0, detail: -3 };
            recent[7] = wire::DriveFaultNote { arm: 1, drive: 1, code: 5, tick: u32::MAX, cause: 1, detail: 32_100 };
            recent
        },
    };
    let n = wire::encode_info(&i, &mut buf).unwrap();
    assert_eq!(n, wire::INFO_LEN);
    assert_eq!(wire::parse_robot(&buf[..n]), Some(RobotMsg::Info(i)));
    // An INFO of firmware before alpha.6 reads too, without its drive faults.
    let none = [wire::DriveFaultNote::NONE; wire::RECENT_DRIVE_FAULTS];
    let old = wire::InfoMsg { first_drive_fault: wire::DriveFaultNote::NONE, drive_faults: 0, cycle_max_us: 0, supply_min: 0.0, first_drive_limit: wire::DriveFaultNote::NONE, drive_limits: 0, recent_drive_faults: none, ..i };
    assert_eq!(wire::parse_robot(&buf[..wire::INFO_LEN_ALPHA5]), Some(RobotMsg::Info(old)));
    // One of alpha.6 to .9 too, without the first fault's detail.
    let alpha9 = wire::InfoMsg { first_drive_fault: wire::DriveFaultNote { cause: 0, detail: 0, ..i.first_drive_fault }, recent_drive_faults: none, ..i };
    assert_eq!(wire::parse_robot(&buf[..wire::INFO_LEN_ALPHA9]), Some(RobotMsg::Info(alpha9)));
    // One of alpha.10: the detail as an i16, no cause, none recent.
    let alpha10 = wire::InfoMsg { first_drive_fault: wire::DriveFaultNote { cause: 0, detail: i32::from(i16::MAX), ..i.first_drive_fault }, ..alpha9 };
    assert_eq!(wire::parse_robot(&buf[..wire::INFO_LEN_ALPHA10]), Some(RobotMsg::Info(alpha10)));
    let small = wire::InfoMsg { first_drive_fault: wire::DriveFaultNote { detail: -4321, ..i.first_drive_fault }, ..i };
    let n = wire::encode_info(&small, &mut buf).unwrap();
    let alpha10 = wire::InfoMsg { first_drive_fault: wire::DriveFaultNote { cause: 0, ..small.first_drive_fault }, ..alpha9 };
    assert_eq!(wire::parse_robot(&buf[..wire::INFO_LEN_ALPHA10]), Some(RobotMsg::Info(alpha10)));
    assert_eq!(wire::parse_robot(&buf[..n]), Some(RobotMsg::Info(small)));

    // One that does not say which arms are in use: all it has.
    let both = wire::InfoMsg { connected: 0b11, active: 0, ..i };
    let n = wire::encode_info(&both, &mut buf).unwrap();
    assert_eq!(wire::parse_robot(&buf[..n]), Some(RobotMsg::Info(wire::InfoMsg { active: 0b11, ..both })));

    let a = wire::ConfigAckMsg {
        token: 5,
        status: wire::CONFIG_OK,
        gain_derate: 0.5,
        vel_derate: 1.0,
        stream_divider: 2,
        gravity_comp: 1,
        arms: wire::ARMS_LEFT,
    };
    let n = wire::encode_config_ack(&a, &mut buf).unwrap();
    assert_eq!(n, wire::CONFIG_ACK_LEN);
    assert_eq!(wire::parse_robot(&buf[..n]), Some(RobotMsg::ConfigAck(a)));
}

#[test]
fn parser_drops_malformed_datagrams() {
    let mut buf = [0u8; wire::MAX_LEN];
    let n = wire::encode_command(&sample_command(), &mut buf).unwrap();

    assert!(wire::parse_host(&buf[..n - 1]).is_none(), "short datagram");
    assert!(wire::parse_host(&[]).is_none(), "empty");

    let mut bad = buf;
    bad[0] = b'X';
    assert!(wire::parse_host(&bad[..n]).is_none(), "bad magic");

    let mut bad = buf;
    bad[2] = 99;
    assert!(wire::parse_host(&bad[..n]).is_none(), "bad version");

    let mut bad = buf;
    bad[3] = 0x7F;
    assert!(wire::parse_host(&bad[..n]).is_none(), "unknown type");

    let mut bad = buf;
    bad[12] = 3;
    assert!(wire::parse_host(&bad[..n]).is_none(), "desired_mode out of range");

    let mut bad = buf;
    bad[16..20].copy_from_slice(&f32::NAN.to_bits().to_le_bytes());
    assert!(wire::parse_host(&bad[..n]).is_none(), "NaN float rejected");

    let mut bad = buf;
    bad[16..20].copy_from_slice(&f32::INFINITY.to_bits().to_le_bytes());
    assert!(wire::parse_host(&bad[..n]).is_none(), "Inf float rejected");
}

// ---- session --------------------------------------------------------------------

const P: SessionParams = SessionParams {
    watchdog_steps: 4,
    liveness_steps: 12,
    stable_steps: 10,
    stop_timeout_steps: 20,
    stop_velocity: 0.05,
};

fn cmd(seq: u32, desired: DesiredMode) -> CommandMsg {
    CommandMsg {
        seq,
        desired,
        left: ArmCommand::ZERO,
        right: ArmCommand::ZERO,
        left_gripper: GripperCommand::ZERO,
        right_gripper: GripperCommand::ZERO,
    }
}

/// Feed one command + one tick (the nominal 1:1 cadence of the tests).
fn feed(s: &mut Session, seq: &mut u32, desired: DesiredMode, st: &TickStatus) -> Action {
    *seq += 1;
    assert!(s.on_command(&cmd(*seq, desired)));
    s.tick(st)
}

/// Arm the idle-first doorway the way every real client does: stream
/// `desired = Idle` once before asking for anything else. Without this a fresh
/// session refuses to leave Idle at all — that is the anti-zombie rule.
fn arm(s: &mut Session, seq: &mut u32) {
    assert_eq!(feed(s, seq, DesiredMode::Idle, &TickStatus::NOMINAL), Action::None);
}

/// Drive a fresh session into OPERATING; returns (session, seq counter).
fn operating() -> (Session, u32) {
    let mut s = Session::new(P);
    let mut seq = 0;
    arm(&mut s, &mut seq);
    let mut enable_at = None;
    for i in 0..P.stable_steps + 2 {
        if feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL) == Action::Enable {
            enable_at = Some(i);
            break;
        }
    }
    // The doorway opens on the tick the stream reaches stable_steps, not later —
    // the arming Idle tick above already counted as one stable step.
    assert_eq!(enable_at, Some(P.stable_steps - 2));
    assert_eq!(s.mode(), Mode::Operating);
    (s, seq)
}

#[test]
fn boots_idle_and_tolerates_silence_forever() {
    let mut s = Session::new(P);
    assert_eq!(s.mode(), Mode::Idle);
    assert!(s.config_allowed());
    for _ in 0..1000 {
        assert_eq!(s.tick(&TickStatus::NOMINAL), Action::None);
    }
    assert_eq!(s.mode(), Mode::Idle);
    assert!(!s.fault_latched());
}

#[test]
fn operate_needs_the_full_doorway() {
    let (s, _) = operating(); // armed through Idle + stable stream + bus + calib → Enable
    assert!(!s.config_allowed(), "config must be rejected outside IDLE");
}

#[test]
fn idle_first_doorway_blocks_a_pre_reboot_operate_stream() {
    // The anti-zombie rule. A host that was mid-Operate when the robot rebooted
    // keeps streaming desired=Operate into a FRESH session: perfectly stable, bus
    // healthy, calibrated — and it must STILL not energise, because it has never
    // armed through Idle since this boot.
    let mut s = Session::new(P);
    let mut seq = 0;
    for _ in 0..20 * P.stable_steps {
        assert_eq!(
            feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL),
            Action::None,
            "a stream that never said Idle can never energise"
        );
    }
    assert_eq!(s.mode(), Mode::Idle);
    // Silence is NOT arming either: the stale fallback forces desired=Idle
    // internally, but only a real host command counts.
    for _ in 0..4 * P.watchdog_steps {
        assert_eq!(s.tick(&TickStatus::NOMINAL), Action::None);
    }
    for _ in 0..2 * P.stable_steps {
        assert_eq!(feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL), Action::None);
    }
    assert_eq!(s.mode(), Mode::Idle, "a stall does not self-arm the doorway");

    // The host arms explicitly (what every real client does on connect) — now the
    // very same Operate stream is honoured.
    arm(&mut s, &mut seq);
    let mut act = Action::None;
    for _ in 0..P.stable_steps + 2 {
        act = feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL);
        if act == Action::Enable {
            break;
        }
    }
    assert_eq!(act, Action::Enable);
    assert_eq!(s.mode(), Mode::Operating);
}

#[test]
fn operate_rejected_reports_reason_once() {
    // Missing calibration WITH gravity comp armed → one OPERATE_REJECTED per
    // qualified attempt, not per tick. (gravity_comp is explicit here: it is what
    // makes the calibration required at all — see `no_calib_operates_in_pure_torque`.)
    let mut s = Session::new(P);
    let mut seq = 0;
    arm(&mut s, &mut seq);
    let st = TickStatus { calib_present: false, gravity_comp: true, ..TickStatus::NOMINAL };
    let mut events = 0;
    for _ in 0..50 {
        feed(&mut s, &mut seq, DesiredMode::Operate, &st);
        let (es, code, detail) = s.event();
        if code == wire::EVT_OPERATE_REJECTED && es > events {
            events = es;
            assert_eq!(detail, wire::REJ_NO_CALIB);
        }
    }
    assert_eq!(s.mode(), Mode::Idle);
    assert_eq!(events, 1, "one rejection event per attempt, not per tick");
}

#[test]
fn no_calib_operates_in_pure_torque() {
    // The mirror of the test above: same missing calibration, but gravity comp OFF.
    // Nothing reads the fit in pure torque mode, so the door opens — and stays a
    // door: it still rejects the moment gravity comp is armed (which, config being
    // IDLE-only, is the only way back through here).
    let mut s = Session::new(P);
    let mut seq = 0;
    arm(&mut s, &mut seq);
    let pure = TickStatus { calib_present: false, gravity_comp: false, ..TickStatus::NOMINAL };
    let mut act = Action::None;
    for _ in 0..(P.stable_steps + 5) {
        act = feed(&mut s, &mut seq, DesiredMode::Operate, &pure);
        if act == Action::Enable {
            break;
        }
    }
    assert_eq!(act, Action::Enable, "pure torque mode needs no calibration");
    assert_eq!(s.mode(), Mode::Operating);
    assert_ne!(s.event().1, wire::EVT_OPERATE_REJECTED);
}

#[test]
fn unstable_stream_never_energises() {
    // A stream that keeps dropping out (gap ≥ watchdog) never reaches the
    // stability requirement, no matter how long it tries. Armed, so this tests
    // the STABILITY gate and not the idle-first one.
    let mut s = Session::new(P);
    let mut seq = 0;
    arm(&mut s, &mut seq);
    for _ in 0..40 {
        // 3 fresh ticks, then a 5-tick gap (stale at 4) — stability resets.
        for _ in 0..3 {
            assert_eq!(feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL), Action::None);
        }
        for _ in 0..5 {
            assert_eq!(s.tick(&TickStatus::NOMINAL), Action::None);
        }
    }
    assert_eq!(s.mode(), Mode::Idle);
}

#[test]
fn a_gap_in_the_stream_holds_and_the_stream_carries_on() {
    // Operating, the host stutters: a gap past the stale threshold but short of
    // the liveness. The arm holds (no quick-stop, no fault, the mode stays), the
    // flag says so, and the next command carries on — no re-qualification.
    let (mut s, mut seq) = operating();
    for gap in [P.watchdog_steps, P.liveness_steps - 2] {
        for _ in 0..gap {
            assert_eq!(s.tick(&TickStatus::NOMINAL), Action::None);
        }
        assert_eq!(s.mode(), Mode::Operating);
        assert!(s.holding(), "gap of {gap}: holding");
        assert_ne!(s.state_flags(true, true) & wire::FLAG_HOLDING, 0);
        assert!(!s.fault_latched());
        assert_eq!(feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL), Action::None);
        assert_eq!(s.mode(), Mode::Operating);
        assert!(!s.holding(), "a command ends the hold");
        assert_eq!(s.state_flags(true, true) & wire::FLAG_HOLDING, 0);
    }
}

#[test]
fn watchdog_trips_to_quickstop_and_latches_like_a_fault() {
    let (mut s, _) = operating();
    // Silence: the command age (1 after the entering feed) reaches the liveness
    // threshold on the (liveness-1)th silent tick → exactly ONE QuickStop edge.
    let mut actions = [Action::None; 16];
    for a in actions.iter_mut() {
        *a = s.tick(&TickStatus::NOMINAL);
    }
    assert_eq!(actions[P.liveness_steps as usize - 2], Action::QuickStop, "trip at the liveness boundary");
    assert_eq!(actions.iter().filter(|a| **a == Action::QuickStop).count(), 1);
    assert_eq!(s.mode(), Mode::Idle);
    let (_, code, _) = s.event();
    assert_eq!(code, wire::EVT_WATCHDOG_TRIPPED);
    // A trip LATCHES (2026-07-17). The arm was stopped without the host asking —
    // exactly like a fault — so the host must look and acknowledge.
    assert!(s.fault_latched(), "a watchdog trip latches like any other fault");
    assert_eq!(s.fault_bits(), wire::FAULT_WATCHDOG);

    // THE REGRESSION: the same stream, still asking for Operate, must NOT talk
    // its way back in. Before this, it re-qualified after ~100 ms all by itself,
    // which turns a stuttering stream into an enable→trip→enable cycle at several
    // Hz — a juddering arm on hardware.
    let mut seq = 0; // restarted host, still streaming Operate
    for _ in 0..10 * P.stable_steps {
        assert_ne!(
            feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL),
            Action::Enable,
            "a latched watchdog must not re-enable on its own"
        );
    }
    assert_eq!(s.mode(), Mode::Idle);
    // ...and it is told WHY — loudly, not by silence.
    let (_, code, detail) = s.event();
    assert_eq!((code, detail), (wire::EVT_OPERATE_REJECTED, wire::REJ_FAULT_LATCHED));

    // Recovery is the ordinary fault ack: stream Idle (the cause — the stall — is
    // gone by now), then operate again.
    for _ in 0..5 {
        feed(&mut s, &mut seq, DesiredMode::Idle, &TickStatus::NOMINAL);
    }
    assert!(!s.fault_latched(), "streaming Idle acknowledges and clears it");
    assert_eq!(s.fault_bits(), 0);
    let mut act = Action::None;
    for _ in 0..P.stable_steps + 2 {
        act = feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL);
        if act == Action::Enable {
            break;
        }
    }
    assert_eq!(act, Action::Enable, "after the ack the host may re-enter");
}

#[test]
fn controlled_stop_is_one_way_and_bounded() {
    let (mut s, mut seq) = operating();
    assert_eq!(feed(&mut s, &mut seq, DesiredMode::Idle, &TickStatus::NOMINAL), Action::None);
    assert!(s.stopping(), "desired=Idle starts the controlled stop");

    // Flipping back to Operate mid-stop does NOT abort it (one-way by design).
    assert_eq!(feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL), Action::None);
    assert!(s.stopping());

    // The arm comes to rest → quick-stop, IDLE.
    let stopped = TickStatus { arm_stopped: true, ..TickStatus::NOMINAL };
    assert_eq!(feed(&mut s, &mut seq, DesiredMode::Idle, &stopped), Action::QuickStop);
    assert_eq!(s.mode(), Mode::Idle);

    // And if it never rests (e.g. dangling under payload), the timeout fires.
    let (mut s, mut seq) = operating();
    let mut got = false;
    for _ in 0..P.stop_timeout_steps + 2 {
        if feed(&mut s, &mut seq, DesiredMode::Idle, &TickStatus::NOMINAL) == Action::QuickStop {
            got = true;
            break;
        }
    }
    assert!(got, "controlled stop must be bounded by the timeout");
}

#[test]
fn fault_latches_and_clears_on_idle_ack() {
    let (mut s, mut seq) = operating();
    let fault = TickStatus {
        new_fault_bits: wire::FAULT_DRIVE_FAULT,
        fault_present: true,
        ..TickStatus::NOMINAL
    };
    assert_eq!(feed(&mut s, &mut seq, DesiredMode::Operate, &fault), Action::QuickStop);
    assert_eq!(s.mode(), Mode::Idle);
    assert!(s.fault_latched());

    // Streaming Operate: rejected while latched — even after the cause is gone
    // (no Idle acknowledgement yet).
    for _ in 0..2 * P.stable_steps {
        feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL);
    }
    assert!(s.fault_latched());
    let (_, code, detail) = s.event();
    assert_eq!(code, wire::EVT_OPERATE_REJECTED);
    assert_eq!(detail, wire::REJ_FAULT_LATCHED);

    // desired=Idle while the cause persists: latch must HOLD.
    let still = TickStatus { fault_present: true, ..TickStatus::NOMINAL };
    for _ in 0..5 {
        feed(&mut s, &mut seq, DesiredMode::Idle, &still);
    }
    assert!(s.fault_latched());

    // desired=Idle with the cause gone: latch clears, Operate can re-enter.
    for _ in 0..5 {
        feed(&mut s, &mut seq, DesiredMode::Idle, &TickStatus::NOMINAL);
    }
    assert!(!s.fault_latched());
    let (_, code, _) = s.event();
    assert_eq!(code, wire::EVT_FAULT_CLEARED);
    let mut act = Action::None;
    for _ in 0..P.stable_steps + 2 {
        act = feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL);
        if act == Action::Enable {
            break;
        }
    }
    assert_eq!(act, Action::Enable);
}

#[test]
fn calibration_runs_completes_and_aborts() {
    // Completion: BeginCalibration → firmware reports Ok → quick-stop + event.
    let mut s = Session::new(P);
    let mut seq = 0;
    arm(&mut s, &mut seq);
    let no_calib = TickStatus { calib_present: false, ..TickStatus::NOMINAL }; // bootstrap: no calib needed
    let mut began = false;
    for _ in 0..P.stable_steps + 2 {
        if feed(&mut s, &mut seq, DesiredMode::Calibrate, &no_calib) == Action::BeginCalibration {
            began = true;
            break;
        }
    }
    assert!(began, "calibration must start without a present calibration (bootstrap)");
    assert_eq!(s.mode(), Mode::Calibrating);
    let done = TickStatus { calib_result: Some(Ok(())), ..no_calib };
    assert_eq!(feed(&mut s, &mut seq, DesiredMode::Calibrate, &done), Action::QuickStop);
    assert_eq!(s.mode(), Mode::Idle);
    let (_, code, _) = s.event();
    assert_eq!(code, wire::EVT_CALIB_DONE);
    // The host has not seen the event yet and keeps streaming Calibrate: nothing
    // starts again, and CALIB_DONE stays the latest event until it streams Idle.
    for _ in 0..P.stable_steps * 3 {
        assert_eq!(feed(&mut s, &mut seq, DesiredMode::Calibrate, &no_calib), Action::None);
    }
    assert_eq!((s.mode(), s.event().1), (Mode::Idle, wire::EVT_CALIB_DONE));
    // Through Idle, a new run can be asked for.
    arm(&mut s, &mut seq);
    let mut again = false;
    for _ in 0..P.stable_steps + 2 {
        if feed(&mut s, &mut seq, DesiredMode::Calibrate, &no_calib) == Action::BeginCalibration {
            again = true;
            break;
        }
    }
    assert!(again, "after Idle a calibration can be asked for again");

    // Stream abort: silence during CALIBRATING → quick-stop + CALIB_FAILED(stream).
    let mut s = Session::new(P);
    let mut seq = 0;
    arm(&mut s, &mut seq);
    for _ in 0..P.stable_steps + 2 {
        feed(&mut s, &mut seq, DesiredMode::Calibrate, &no_calib);
    }
    assert_eq!(s.mode(), Mode::Calibrating);
    // A gap shorter than the liveness changes nothing: the robot runs it on its own.
    for _ in 0..P.liveness_steps - 2 {
        assert_eq!(s.tick(&no_calib), Action::None);
    }
    assert_eq!(s.mode(), Mode::Calibrating);
    let mut tripped = false;
    for _ in 0..P.liveness_steps + 1 {
        if s.tick(&no_calib) == Action::QuickStop {
            tripped = true;
        }
    }
    assert!(tripped);
    assert_eq!(s.mode(), Mode::Idle);
    let (_, code, detail) = s.event();
    assert_eq!((code, detail), (wire::EVT_CALIB_FAILED, wire::CALIB_FAIL_STREAM));
    // A stream that comes back still asking for Calibrate does not restart the run.
    for _ in 0..P.stable_steps * 3 {
        assert_eq!(feed(&mut s, &mut seq, DesiredMode::Calibrate, &no_calib), Action::None);
    }
    assert_eq!(s.mode(), Mode::Idle);
}

#[test]
fn seq_latest_wins_with_wrap_and_restart() {
    let mut s = Session::new(P);
    assert!(s.on_command(&cmd(5, DesiredMode::Idle)));
    assert!(!s.on_command(&cmd(5, DesiredMode::Idle)), "duplicate");
    assert!(!s.on_command(&cmd(4, DesiredMode::Idle)), "reordered");
    assert!(s.on_command(&cmd(6, DesiredMode::Idle)));

    // Wrap-around: u32::MAX → 2 is "newer" under the wrapping compare.
    let mut s = Session::new(P);
    assert!(s.on_command(&cmd(u32::MAX - 1, DesiredMode::Idle)));
    assert!(s.on_command(&cmd(2, DesiredMode::Idle)));

    // Restart: once the host counts as gone the tracking resets, seq 0 locks in.
    let mut s = Session::new(P);
    assert!(s.on_command(&cmd(1_000_000, DesiredMode::Idle)));
    for _ in 0..P.liveness_steps + 1 {
        s.tick(&TickStatus::NOMINAL);
    }
    assert!(s.on_command(&cmd(0, DesiredMode::Idle)));
}

// ---- sticky session config ---------------------------------------------------

#[test]
fn config_merge_validates_and_keeps() {
    use crate::config::SessionConfig;
    use super::wire::{SessionConfigMsg, GRAV_COMP_KEEP, GRAV_COMP_OFF};
    let base = SessionConfig::DEFAULT;
    assert!(base.gravity_comp, "gravity comp is ON by default — torque mode is opt-in");
    let msg = |g, v, div, grav| SessionConfigMsg {
        token: 0,
        gain_derate: g,
        vel_derate: v,
        stream_divider: div,
        gravity_comp: grav,
        arms: 0,
    };
    // Everything named at once.
    let m = base.merge(&msg(0.5, 0.5, 20, GRAV_COMP_OFF)).unwrap();
    assert_eq!(
        m,
        SessionConfig {
            gain_derate: 0.5,
            vel_derate: 0.5,
            stream_divider: 20,
            gravity_comp: false,
            arms: wire::ARMS_BOTH,
        }
    );
    // 0 / KEEP keeps the current value — for EVERY field, derates included.
    let cur = SessionConfig {
        gain_derate: 0.5,
        vel_derate: 0.6,
        stream_divider: 20,
        gravity_comp: false,
        arms: wire::ARMS_LEFT,
    };
    let m = cur.merge(&msg(0.0, 0.0, 0, GRAV_COMP_KEEP)).unwrap();
    assert_eq!(m, cur, "an all-keep config is a no-op");

    // THE REGRESSION THIS ENCODES: flipping gravity alone must not touch the
    // derates. They used to be absolute, so a partial call silently restored the
    // FULL stiffness envelope (confirmed on hardware before the fix).
    let m = cur.merge(&msg(0.0, 0.0, 0, super::wire::GRAV_COMP_ON)).unwrap();
    assert_eq!((m.gain_derate, m.vel_derate), (0.5, 0.6), "gravity flip must not move the derates");
    assert!(m.gravity_comp);
    // ...and naming only the derate must not touch the rate/gravity.
    let m = cur.merge(&msg(0.4, 0.0, 0, GRAV_COMP_KEEP)).unwrap();
    assert_eq!((m.gain_derate, m.vel_derate, m.stream_divider), (0.4, 0.6, 20));
    assert!(!m.gravity_comp);

    // Out of range → None (→ CONFIG_OUT_OF_RANGE).
    assert!(base.merge(&msg(0.05, 1.0, 8, GRAV_COMP_KEEP)).is_none(), "gain_derate < 0.1");
    assert!(base.merge(&msg(1.0, 0.1, 8, GRAV_COMP_KEEP)).is_none(), "vel_derate < 0.2");
    assert!(base.merge(&msg(1.0, 1.0, 1, GRAV_COMP_KEEP)).is_none(), "divider < 2");
    assert!(base.merge(&msg(1.0, 1.0, 2, GRAV_COMP_KEEP)).is_some(), "divider 2 = 1 kHz, the fastest and (at 50 MHz SPI) the best");
    // The watchdog is NOT in this message any more: it is a promise the robot
    // makes, not a knob the streamer may relax. The number itself lives in the
    // firmware (legatus-controller `host_link`), not in this shared crate.
    // Non-finite is never == 0.0, so it reaches the range check and dies there.
    assert!(base.merge(&msg(f32::NAN, 1.0, 8, GRAV_COMP_KEEP)).is_none(), "NaN gain_derate");
    assert!(base.merge(&msg(1.0, f32::INFINITY, 8, GRAV_COMP_KEEP)).is_none(), "Inf vel_derate");
}

// ---- client core (host side) -------------------------------------------------

use crate::client::{CalibFail, ClientCore, Event};

fn telem_with_event(evt_seq: u32, evt_code: u8, evt_detail: u16) -> wire::TelemetryMsg {
    wire::TelemetryMsg {
        tick: 0,
        state: 0,
        state_flags: 0,
        fault_bits: 0,
        last_cmd_seq: 0,
        cmd_age_ticks: 0,
        evt_seq,
        evt_code,
        evt_detail,
        left: ArmTelemetry::ZERO,
        right: ArmTelemetry::ZERO,
        calib_progress: 0,
        left_gripper: GripperTelemetry::NONE,
        right_gripper: GripperTelemetry::NONE,
    }
}

#[test]
fn client_swallows_first_contact_event_as_history() {
    // The event channel is latest-only: whatever rides the FIRST telemetry
    // happened before we connected. It must set the dedup baseline silently.
    let mut c = ClientCore::new(0);
    assert_eq!(c.on_telemetry(&telem_with_event(7, wire::EVT_CALIB_DONE, 0)), None);
    // Same event again: still nothing (deduplicated).
    assert_eq!(c.on_telemetry(&telem_with_event(7, wire::EVT_CALIB_DONE, 0)), None);
    // A NEW event after first contact is delivered exactly once.
    let t = telem_with_event(8, wire::EVT_CALIB_FAILED, wire::CALIB_FAIL_ONCE_PER_BOOT);
    assert_eq!(c.on_telemetry(&t), Some(Event::CalibFailed(CalibFail::OncePerBoot)));
    assert_eq!(c.on_telemetry(&t), None);
    for (seq, detail, why) in [
        (9, wire::CALIB_FAIL_ARM_NOT_IN_USE, CalibFail::ArmNotInUse),
        (10, wire::CALIB_FAIL_OTHER_ARM_NOT_HOME, CalibFail::OtherArmNotHome),
        (11, 99, CalibFail::Other(99)),
    ] {
        let t = telem_with_event(seq, wire::EVT_CALIB_FAILED, detail);
        assert_eq!(c.on_telemetry(&t), Some(Event::CalibFailed(why)));
    }
}

#[test]
fn client_reports_the_fault_latch_once() {
    // There is no nonce to invalidate any more: a fault latch is simply an event
    // the client surfaces once. Recovery is streaming Idle (the explicit ack),
    // which the robot's own latch-clear rule enforces — nothing to re-acquire.
    let mut c = ClientCore::new(0);
    c.on_telemetry(&telem_with_event(1, wire::EVT_NONE, 0)); // first contact = baseline
    let t = telem_with_event(2, wire::EVT_FAULT_LATCHED, 0b11);
    assert_eq!(c.on_telemetry(&t), Some(Event::FaultLatched(0b11)));
    assert_eq!(c.on_telemetry(&t), None, "deduplicated");
    // The stream keeps flowing straight through a latch — the client does not have
    // to re-establish anything before it can command Idle to clear.
    c.set_desired(DesiredMode::Idle);
    assert_eq!(c.command().desired, DesiredMode::Idle);
}

#[test]
fn client_commands_count_up_and_carry_the_latest_targets() {
    let mut c = ClientCore::new(0);
    let first = c.command();
    let second = c.command();
    assert_eq!(second.seq, first.seq.wrapping_add(1));
    assert_eq!(first.desired, DesiredMode::Idle);
    let mut arm = ArmCommand::ZERO;
    arm.target_position[3] = 0.5;
    c.set_right(arm);
    c.set_desired(DesiredMode::Operate);
    let third = c.command();
    assert_eq!(third.desired, DesiredMode::Operate);
    approx(third.right.target_position[3], 0.5, 1e-9);
    // Tokens roll and never repeat back-to-back.
    let (a, b) = (c.next_token(), c.next_token());
    assert_ne!(a, b);
}

// ---- drive service (zero / calibration of one drive) -------------------------

mod drive_service {
    use crate::service::{Conditions, Order, Outcome, ServiceDesk};
    use crate::session::{Action, Session, TickStatus};
    use crate::wire::{self, DesiredMode, DriveServiceMsg, HostMsg, RobotMsg, ServiceAckMsg, ServiceOp};
    use super::{arm, feed, P};

    const OK: Conditions = Conditions { quiet: true, drive_present: true, offered: true };
    const SILENCE: u32 = 100;

    fn req(token: u32, drive: u8, op: ServiceOp) -> DriveServiceMsg {
        DriveServiceMsg { token, arm: crate::Arm::Left, drive, op }
    }

    #[test]
    fn wire_roundtrip_and_fuzz_gates() {
        let m = DriveServiceMsg { token: 0xDEAD_BEEF, arm: crate::Arm::Right, drive: 7, op: ServiceOp::CalibrateEncoders };
        let mut buf = [0u8; wire::MAX_LEN];
        let n = wire::encode_drive_service(&m, &mut buf).unwrap();
        assert_eq!(n, wire::DRIVE_SERVICE_LEN);
        assert_eq!(wire::parse_host(&buf[..n]), Some(HostMsg::DriveService(m)));
        // UPDATE_FIRMWARE is op 5.
        let mut update = [0u8; wire::MAX_LEN];
        let k = wire::encode_drive_service(&DriveServiceMsg { op: ServiceOp::UpdateFirmware, ..m }, &mut update).unwrap();
        assert_eq!(update[10], 5);
        assert!(matches!(wire::parse_host(&update[..k]), Some(HostMsg::DriveService(d)) if d.op == ServiceOp::UpdateFirmware));
        assert!(!ServiceOp::UpdateFirmware.moves());
        // Wrong length, arm, drive or op: dropped whole.
        assert_eq!(wire::parse_host(&buf[..n - 1]), None);
        for (at, bad) in [(8, 2u8), (9, 0), (9, 9), (10, 6)] {
            let mut b = buf;
            b[at] = bad;
            assert_eq!(wire::parse_host(&b[..n]), None, "byte {at} = {bad}");
        }

        let a = ServiceAckMsg {
            token: 7,
            arm: crate::Arm::Left,
            drive: 6,
            op: ServiceOp::Zero,
            status: wire::SVC_FAILED,
            reason: wire::SVC_FAIL_NOT_STORED,
            progress: 0,
            drive_state: 2,
            drive_error: 16,
            position: -0.25,
            health: wire::DriveHealth {
                board_celsius: Some(31.0),
                ntc_celsius: None,
                winding_celsius: Some(-12.0),
                supply: Some(23.65),
                supply_min: Some(21.82),
                limited: Some(wire::LIMIT_POWER as u8),
            },
        };
        let n = wire::encode_service_ack(&a, &mut buf).unwrap();
        assert_eq!(n, wire::SERVICE_ACK_LEN);
        assert_eq!(wire::parse_robot(&buf[..n]), Some(RobotMsg::ServiceAck(a)));
        // As firmware before alpha.7 sends it: the same, the drive's health unknown.
        assert_eq!(
            wire::parse_robot(&buf[..wire::SERVICE_ACK_LEN_ALPHA6]),
            Some(RobotMsg::ServiceAck(ServiceAckMsg { health: wire::DriveHealth::UNKNOWN, ..a }))
        );
        // A NaN position rejects the datagram, like every other float.
        buf[16..20].copy_from_slice(&f32::NAN.to_bits().to_le_bytes());
        assert_eq!(wire::parse_robot(&buf[..n]), None);
    }

    #[test]
    fn a_job_starts_once_and_repeats_report_its_state() {
        let mut d = ServiceDesk::new(SILENCE);
        let (r, o) = d.on_request(&req(1, 2, ServiceOp::Zero), OK, 0);
        assert_eq!(r.status, wire::SVC_RUNNING);
        let Order::Start(job) = o else { panic!("expected a start, got {o:?}") };
        assert_eq!((job.drive, job.op), (2, ServiceOp::Zero));
        assert!(d.busy());

        // A repeat starts nothing.
        let (r, o) = d.on_request(&req(1, 2, ServiceOp::Zero), OK, 5);
        assert_eq!((r.status, o), (wire::SVC_RUNNING, Order::None));

        d.progress(40);
        assert_eq!(d.on_request(&req(1, 2, ServiceOp::Zero), OK, 6).0.progress, 40);
        d.finish(Outcome::Done);
        assert!(!d.busy());
        // After the end, the same token keeps answering DONE — and does not redo it.
        let (r, o) = d.on_request(&req(1, 2, ServiceOp::Zero), OK, 7);
        assert_eq!((r.status, o), (wire::SVC_DONE, Order::None));
        // A new token is a new job.
        let (r, o) = d.on_request(&req(2, 2, ServiceOp::Zero), OK, 8);
        assert_eq!(r.status, wire::SVC_RUNNING);
        assert!(matches!(o, Order::Start(_)));
    }

    #[test]
    fn one_drive_at_a_time_and_only_from_a_quiet_robot() {
        let mut d = ServiceDesk::new(SILENCE);
        let (r, _) = d.on_request(&req(1, 6, ServiceOp::Zero), Conditions { quiet: false, ..OK }, 0);
        assert_eq!((r.status, r.reason), (wire::SVC_REFUSED, wire::SVC_REFUSE_NOT_IDLE));
        let (r, _) = d.on_request(&req(1, 6, ServiceOp::Zero), Conditions { drive_present: false, ..OK }, 0);
        assert_eq!((r.status, r.reason), (wire::SVC_REFUSED, wire::SVC_REFUSE_NO_DRIVE));
        let (r, _) = d.on_request(&req(1, 6, ServiceOp::Zero), Conditions { offered: false, ..OK }, 0);
        assert_eq!((r.status, r.reason), (wire::SVC_REFUSED, wire::SVC_REFUSE_UNSUPPORTED));
        assert!(!d.busy(), "a refusal starts nothing");

        assert!(matches!(d.on_request(&req(2, 6, ServiceOp::CalibrateEncoders), OK, 0).1, Order::Start(_)));
        // The coupled wrist motor, or any other drive, or any other op: BUSY.
        for (drive, op) in [(7, ServiceOp::CalibrateEncoders), (7, ServiceOp::Zero), (1, ServiceOp::Zero)] {
            let (r, o) = d.on_request(&req(3, drive, op), OK, 1);
            assert_eq!((r.status, r.reason, o), (wire::SVC_REFUSED, wire::SVC_REFUSE_BUSY, Order::None));
        }
    }

    #[test]
    fn status_and_abort_name_the_drive() {
        let mut d = ServiceDesk::new(SILENCE);
        assert_eq!(d.on_request(&req(9, 5, ServiceOp::Status), OK, 0).0.status, wire::SVC_NONE);
        let Order::Start(job) = d.on_request(&req(1, 5, ServiceOp::CalibrateEncoders), OK, 0).1 else {
            panic!()
        };
        // Any token may ask, and abort.
        assert_eq!(d.on_request(&req(9, 5, ServiceOp::Status), OK, 1).0.status, wire::SVC_RUNNING);
        assert_eq!(d.on_request(&req(9, 4, ServiceOp::Status), OK, 1).0.status, wire::SVC_NONE);
        assert_eq!(d.on_request(&req(9, 4, ServiceOp::Abort), OK, 1).1, Order::None, "other drive");
        let (r, o) = d.on_request(&req(9, 5, ServiceOp::Abort), OK, 2);
        assert_eq!((r.status, o), (wire::SVC_ABORTED, Order::Abort(job)));
        assert!(!d.busy());
        // The firmware's late report does not overwrite the abort.
        d.finish(Outcome::Done);
        assert_eq!(d.on_request(&req(1, 5, ServiceOp::CalibrateEncoders), OK, 3).0.status, wire::SVC_ABORTED);
    }

    #[test]
    fn a_silent_host_aborts_a_calibration_but_not_a_zero() {
        let mut d = ServiceDesk::new(SILENCE);
        let Order::Start(job) = d.on_request(&req(1, 3, ServiceOp::CalibrateEncoders), OK, 0).1 else {
            panic!()
        };
        // Repeats keep it alive.
        for t in (0..300).step_by(50) {
            d.on_request(&req(1, 3, ServiceOp::CalibrateEncoders), OK, t);
            assert_eq!(d.tick(t + 1), None);
        }
        assert_eq!(d.tick(250 + SILENCE), None);
        assert_eq!(d.tick(250 + SILENCE + 1), Some(job));
        let (r, _) = d.on_request(&req(1, 3, ServiceOp::CalibrateEncoders), OK, 400);
        assert_eq!((r.status, r.reason), (wire::SVC_FAILED, wire::SVC_FAIL_HOST_SILENT));

        let mut d = ServiceDesk::new(SILENCE);
        d.on_request(&req(2, 3, ServiceOp::Zero), OK, 0);
        assert_eq!(d.tick(10 * SILENCE), None, "a zero does not move; nothing to watch");
        assert!(d.busy());
    }

    #[test]
    fn the_session_does_not_energise_a_drive_on_other_firmware() {
        let mut s = Session::new(P);
        let mut seq = 0;
        arm(&mut s, &mut seq);
        let stale = TickStatus { drive_firmware_ok: false, ..TickStatus::NOMINAL };
        for _ in 0..P.stable_steps + 5 {
            assert_ne!(feed(&mut s, &mut seq, DesiredMode::Operate, &stale), Action::Enable);
        }
        let (_, code, detail) = s.event();
        assert_eq!(code, wire::EVT_OPERATE_REJECTED);
        assert!(detail & wire::REJ_DRIVE_FIRMWARE != 0);
        let enabled = (0..3).any(|_| feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL) == Action::Enable);
        assert!(enabled, "updated, the next attempt passes");
    }

    #[test]
    fn the_session_does_not_energise_while_a_service_runs() {
        let mut s = Session::new(P);
        let mut seq = 0;
        arm(&mut s, &mut seq);
        let busy = TickStatus { service_running: true, ..TickStatus::NOMINAL };
        for _ in 0..P.stable_steps + 5 {
            assert_ne!(feed(&mut s, &mut seq, DesiredMode::Operate, &busy), Action::Enable);
        }
        let (_, code, detail) = s.event();
        assert_eq!(code, wire::EVT_OPERATE_REJECTED);
        assert!(detail & wire::REJ_SERVICE != 0);
        // Job over: the next attempt passes.
        let mut enabled = false;
        for _ in 0..3 {
            if feed(&mut s, &mut seq, DesiredMode::Operate, &TickStatus::NOMINAL) == Action::Enable {
                enabled = true;
            }
        }
        assert!(enabled);
    }
}

#[test]
fn config_names_the_arms_in_use() {
    use crate::config::SessionConfig;
    let msg = |arms| wire::SessionConfigMsg {
        token: 0,
        gain_derate: 0.0,
        vel_derate: 0.0,
        stream_divider: 0,
        gravity_comp: wire::GRAV_COMP_KEEP,
        arms,
    };
    assert_eq!(SessionConfig::DEFAULT.arms, wire::ARMS_BOTH, "a restart has both again");
    let one = SessionConfig::DEFAULT.merge(&msg(wire::ARMS_LEFT)).unwrap();
    assert_eq!(one, SessionConfig { arms: wire::ARMS_LEFT, ..SessionConfig::DEFAULT });
    assert_eq!(one.merge(&msg(0)), Some(one));
    assert_eq!(one.merge(&msg(wire::ARMS_BOTH)), Some(SessionConfig::DEFAULT));
    assert_eq!(one.merge(&msg(0b100)), None);
}

/// The drive error codes, and which check found one and what it measured, read as words.
#[test]
fn drive_errors_read_as_words() {
    use wire::{drive_error_detail, drive_error_name, DriveErrorDetail};
    assert_eq!(drive_error_name(14), "encoder signal weak");
    assert_eq!(drive_error_name(24), "encoder frozen");
    assert_eq!(drive_error_name(25), "encoder speed");
    assert_eq!(drive_error_name(26), "unknown");
    let text = |code, cause, value| drive_error_detail(code, cause, value).map(|d| d.to_string());
    assert_eq!(drive_error_detail(14, 0, 1210), Some(DriveErrorDetail { code: 14, cause: 0, value: 1210 }));
    assert_eq!(text(14, 0, 1210).unwrap(), "coil amplitude 1210 (normal about 3250, limit 1400)");
    // An alpha.10 drive sent the frozen position as an i16.
    assert_eq!(text(24, 0, -4321).unwrap(), "the encoder kept sending position 61215");
    assert_eq!(text(24, 0, 61215).unwrap(), "the encoder kept sending position 61215");
    assert_eq!(text(25, 0, 3).unwrap(), "the motor's voltage gave 3 % of the encoder's speed");
    assert_eq!(text(25, 0, i32::from(i16::MAX)).unwrap(), "the motor turned while the encoder stood");
    assert_eq!(drive_error_detail(25, 0, 0), None);
    assert_eq!(drive_error_detail(1, 0, 7), None);
    assert_eq!(drive_error_detail(26, 1, 7), None);
    // The gate driver: VDS overcurrent on phase B's low side while running, the summary bits
    // left out where a specific one says more.
    assert_eq!(
        text(17, 2, 1 << 10 | 1 << 9 | 1 << 2).unwrap(),
        "while running: VDS overcurrent low side B (status 0x000604)"
    );
    assert_eq!(text(17, 1, 1 << 10 | 1 << 17).unwrap(), "at the start: charge pump undervoltage (status 0x020400)");
    assert_eq!(text(17, 2, 1 << 10).unwrap(), "while running: fault (status 0x000400)");
    assert_eq!(text(18, 2, 3 << 16 | 0x3FF).unwrap(), "register 3 read back 0x03ff");
    assert_eq!(text(4, 1, 17_840).unwrap(), "below the limit for 15 ms at 17.84 V");
    assert_eq!(text(5, 2, 26_610).unwrap(), "the supply too high when the drive started, 26.61 V");
    assert_eq!(text(9, 5, 4095).unwrap(), "phase B at the ADC's end (4095 counts)");
    assert_eq!(text(9, 1, -36_200).unwrap(), "phase A at -36200 mA");
    assert_eq!(text(7, 0, 853).unwrap(), "85.3 °C");
    assert_eq!(text(13, 3, 4).unwrap(), "the magnet sensor not set up at the start: MA600 filter not taken");
    assert_eq!(text(20, 11, 812).unwrap(), "a phase's resistance out of range: 812 mΩ");
    assert_eq!(text(20, 2, 0).unwrap(), "the flash was not written");
}
