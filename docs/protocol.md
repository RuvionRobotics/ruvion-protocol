# Ruvion Host Protocol

**Version 1.0** — draft. Frozen with the first release tag `v1.0.0` of this
repository.

The protocol between a **host** (an AI policy, a tool, a gamepad bridge) and a
Ruvion **robot** controller. The host streams joint-space targets and reads the
robot's state; it can also query the robot, configure the session and, on robots
that support it, zero and calibrate single drives.

The protocol is only a *source of commands*. Everything that keeps the arm safe —
joint and collision limits, the runaway guard, torque clamps, the drives' own
dead man — sits behind it in the robot, works on the measured state, and does not
depend on anything the host says.

This document is normative. The Rust crate in this repository implements it, and
its tests are the executable form of the layouts below.

## 1. Versioning

The protocol version is `MAJOR.MINOR`.

- **MAJOR** is the version byte in the header of every datagram (§3). It changes
  when an existing message changes: its layout, length or meaning. A receiver
  drops every datagram of another major version.
- **MINOR** counts additions that break nobody: new message types, new values in
  existing fields, new capability bits. A receiver drops what it does not know,
  so an older peer answers an unknown request with silence, never with a wrong
  answer. Existing messages are never lengthened.
- A robot reports its MINOR and its **capabilities** in INFO (§3). A host asks once
  and uses an optional feature only if its capability bit is set.
- The crate version follows the protocol: `ruvion-protocol 1.0.x` implements
  protocol 1.0; the patch number is for fixes that change nothing on the wire.
  Releases are git tags `vMAJOR.MINOR.PATCH`.

| Version | Content |
|---|---|
| 1.0 | COMMAND, TELEMETRY, QUERY → INFO, SESSION_CONFIG → CONFIG_ACK; optional DRIVE_SERVICE → SERVICE_ACK (`CAP_DRIVE_SERVICE`), URDF_READ → URDF_CHUNK (`CAP_URDF_READ`), FIRMWARE_WRITE, FIRMWARE_APPLY, FIRMWARE_CONFIRM → FIRMWARE_ACK (`CAP_FIRMWARE_UPDATE`), DRIVE_SERVICE op 5 UPDATE_FIRMWARE (`CAP_DRIVE_FIRMWARE`), CALIBRATION_READ → CALIBRATION_CHUNK (`CAP_CALIBRATION_READ`), SESSION_CONFIG `arms` (`CAP_ARM_SELECT`) |

## 2. Transport

- **UDP only, one socket**, robot port **47700**. Every message has a fixed length
  per type (URDF_CHUNK and FIRMWARE_WRITE alone vary, see §3), all fields little-endian. No TCP, no reliability layer, no connection.
- **Two kinds of exchange:**
  - **Stream** — COMMAND (host → robot) and TELEMETRY (robot → host), both
    periodic and *latest wins*: a lost datagram is replaced by the next one.
    Mode changes ride in every COMMAND as `desired_mode`, events ride in every
    TELEMETRY, so nothing depends on a single datagram arriving.
  - **Request / response** — QUERY → INFO, SESSION_CONFIG → CONFIG_ACK,
    DRIVE_SERVICE → SERVICE_ACK, URDF_READ → URDF_CHUNK, FIRMWARE_WRITE,
    FIRMWARE_APPLY and FIRMWARE_CONFIRM → FIRMWARE_ACK. Each request carries a `token` that the answer
    echoes. Requests are idempotent: the **host repeats** a request until the
    answer arrives (suggested: every 50 ms). The robot answers to the sender.
- **Rate.** The stream period is set by SESSION_CONFIG as `stream_divider`, in
  ticks of a 2 kHz base clock: rate = 2000 / divider Hz, divider 2..200
  (1000 Hz .. 10 Hz), default 8 (250 Hz). It applies to the COMMAND rate the
  robot expects and to the TELEMETRY rate it sends. A host may update its targets
  more slowly than it streams; it repeats the last target.
- **Telemetry** goes to the sender of the last valid datagram and stops 5 s after
  the last datagram received; any valid datagram restarts it.
- **Parsing is strict.** A datagram is dropped unless it has the exact length for
  its type, the right magic and major version, enum values in range and every
  float finite.
- **Addressing** is product configuration (for example a static address on a
  direct cable), not part of the protocol. The link is assumed to be trusted:
  there is no authentication or encryption. One host at a time is intended but
  not enforced; if two stream, the latest datagram wins.

## 3. Messages

Common header, 4 bytes: `magic[2] = "LG"`, `version u8` (= MAJOR = 1),
`type u8`.

| Type | Direction | Length |
|---|---|---|
| 0x01 COMMAND | host → robot | 352 |
| 0x02 QUERY | host → robot | 8 |
| 0x03 SESSION_CONFIG | host → robot | 19 |
| 0x05 DRIVE_SERVICE | host → robot | 12 |
| 0x06 URDF_READ | host → robot | 12 |
| 0x07 FIRMWARE_WRITE | host → robot | 25 .. 1048 |
| 0x08 FIRMWARE_APPLY | host → robot | 20 |
| 0x09 FIRMWARE_CONFIRM | host → robot | 16 |
| 0x0A CALIBRATION_READ | host → robot | 12 |
| 0x81 TELEMETRY | robot → host | 287 |
| 0x82 INFO | robot → host | 372 (263 in alpha.10) |
| 0x83 CONFIG_ACK | robot → host | 23 |
| 0x85 SERVICE_ACK | robot → host | 28 (20 before alpha.7) |
| 0x86 URDF_CHUNK | robot → host | 20 .. 1044 |
| 0x87 FIRMWARE_ACK | robot → host | 24 |
| 0x8A CALIBRATION_CHUNK | robot → host | 20 .. 1044 |

0x04 / 0x84 are retired and not reassigned. Reserved bytes are sent as zero and
ignored on receipt. Units: positions rad, velocities rad/s, torques Nm, all on
the joint (output) side. Each arm has joints J1..J7; arm 0 is left, arm 1 right.

### COMMAND (0x01, 352 B)

| Offset | Field | Type |
|---|---|---|
| 4 | seq | u32 |
| 8 | reserved | 4 B |
| 12 | desired_mode | u8: 0 Idle, 1 Operate, 2 Calibrate |
| 13 | reserved | 3 B |
| 16 | left arm | 144 B, see below |
| 160 | right arm | 144 B |
| 304 | left gripper | 24 B, see below |
| 328 | right gripper | 24 B |

Each arm:

| Offset | Field | Type |
|---|---|---|
| 0 | target_position[7] | f32 |
| 28 | target_velocity[7] | f32 |
| 56 | target_acceleration[7] | f32 |
| 84 | tau_ff[7] | f32 |
| 112 | scale[7] | f32 |
| 140 | stamp_us | u32 |

- `seq` must increase (wrapping compare); an older or repeated `seq` is ignored.
  After the stream has gone stale (§4) the robot accepts any `seq` again, so a
  restarted host may start from 0.
- `scale[k] ∈ [0, 1]` is joint k's stiffness: the robot maps it to PD gains within
  its envelope, `kp = scale · kp_max`, `kd = √scale · kd_max` (kp_max, kd_max from
  INFO). `scale = 0` leaves the joint position-free.
- `tau_ff` is a feed-forward torque, held until the next COMMAND and clamped to
  ±`tau_limit`. With gravity compensation off and `scale = 0` it is the only
  torque path, and the host closes the loop itself.
- An arm the robot does not have is ignored.
- `stamp_us` is the host time the arm's target motion (position, velocity,
  acceleration) is valid at: µs on the host's monotonic clock, wrapping. 0 means
  unstamped. A host stamps each target when it computes it, and keeps that stamp
  when it sends the same command again.
  - **Stamped**, the robot reads the host clock from the stamps: the least
    *arrival − stamp* over the last second is the clocks' offset plus the
    fastest delivery, whatever the jitter, and it follows the clocks drifting
    apart. It carries the newest target on to its own now (with the target's
    acceleration and the jerk between the last two targets, by their stamps)
    and its reference rides that target exactly while it keeps within the
    robot's limits and continues the reference; otherwise it follows the target
    within its limits. A stamp more than 1 s older or 10 s newer than the
    newest one starts the clock over (a new host). A target is carried on for at
    most 60 ms; then it stands.
  - **Unstamped**, the target is taken as of its arrival and carried on along
    its velocity, and the robot follows it within its limits. A stream as hard
    as those limits then overshoots where it turns: stamp it.

Each gripper (an arm's parallel gripper, if its URDF gives it one):

| Offset | Field | Type |
|---|---|---|
| 0 | force | f32, the closing force at the jaws [N], 0 or more |
| 4 | reserved | 20 B, sent zero |

The force is the gripper's one command; it has no position target. The robot
pulls the jaws open with a spring of its own that grows as they close (its
URDF's `<spring>`): with no force the gripper opens and rests at its open stop
without torque; in free air a force is an opening (the spring's rate tells
which); on an object the grip is the force less the spring where the jaws
stand. The robot takes the force up at a limited rate, keeps the jaws' speed
within a limit, brakes them only while they move, and clamps what its drive is
asked for. The force at the jaws becomes the drive's torque through the
gripper's linkage, so it presses alike over the whole stroke. A gap in
the stream leaves it its force, as the arm holds where it is; when the host
counts as gone (`watchdog_ticks`) it is stopped with the arm and no longer
presses. It is energised with its arm; `operate` starts it with no force. A gripper the arm does not have is
ignored.

### TELEMETRY (0x81, 287 B)

| Offset | Field | Type |
|---|---|---|
| 4 | tick | u32, the robot's 2 kHz clock |
| 8 | state | u8: 0 Idle, 1 Operating, 2 Calibrating |
| 9 | state_flags | u8: b0 stopping, b1 fault latched, b2 calibration present, b3 bus healthy, b4 holding (a gap in the stream, see the motion watchdog), b5 the firmware runs on trial (see FIRMWARE_CONFIRM) |
| 10 | fault_bits | u16, see §5 |
| 12 | last_cmd_seq | u32, the last accepted COMMAND (the host measures its round trip from it) |
| 16 | cmd_age_ticks | u16, ticks since that COMMAND |
| 18 | reserved | 2 B |
| 20 | evt_seq | u32 |
| 24 | evt_code | u8, see §5 |
| 25 | reserved | 1 B |
| 26 | evt_detail | u16 |
| 28 | left arm | 112 B |
| 140 | right arm | 112 B |
| 252 | calib_progress | u8, percent while Calibrating, else 0 |
| 253 | left gripper | 17 B |
| 270 | right gripper | 17 B |

Each arm: `position[7]`, `velocity[7]`, `torque_cmd[7]` (commanded), `torque_act[7]`
(measured), all f32.

Each gripper: `present` (u8: 1 if the arm has a gripper and its drive answers,
else 0 and the rest zero), then f32 `opening` (between the jaws [m]), `velocity`
[m/s], `force_cmd` (the closing force commanded, as the robot has taken it up)
and `force_act` (the closing force its drive gives at the jaws, from its
measured torque: on an object, the grip) [N].

**Events** are latest-only: an event rides in every TELEMETRY until the next one
replaces it, and the host deduplicates by `evt_seq`. Lasting conditions are also
in `state_flags` / `fault_bits`.

### QUERY (0x02, 8 B) → INFO (0x82, 372 B)

QUERY: `token u32` at offset 4. Read-only; the robot answers at any time, also
with its drives off, and commits nothing.

INFO:

| Offset | Field | Type |
|---|---|---|
| 4 | token | u32, echoed |
| 8 | protocol_minor | u8 (MAJOR is the header byte) |
| 9 | active | u8: the connected arms in use, b0 left, b1 right (SESSION_CONFIG `arms`); 0: the robot does not say, all that are connected |
| 10 | capabilities | u16: b0 `CAP_DRIVE_SERVICE`, b1 `CAP_URDF_READ`, b2 `CAP_FIRMWARE_UPDATE`, b3 `CAP_DRIVE_FIRMWARE`, b4 `CAP_CALIBRATION_READ`, b5 `CAP_ARM_SELECT` |
| 12 | state, state_flags | u8, u8 (as in TELEMETRY) |
| 14 | fault_bits | u16 |
| 16 | build_id | u32, firmware build |
| 20 | model_hash | u32, hash of the robot model (lets a host check it has the right one) |
| 24 | connected | u8: b0 left, b1 right |
| 25 | calib_present | u8: b0 left, b1 right |
| 26 | hold_ticks | u16, 2 kHz ticks without a COMMAND after which the arm holds |
| 28 | tau_limit[7] | f32 |
| 56 | v_max[7] | f32, session-effective |
| 84 | a_max[7] | f32 |
| 112 | kp_max[7] | f32, session-effective |
| 140 | kd_max[7] | f32, session-effective |
| 168 | pos_lo[7] | f32 |
| 196 | pos_hi[7] | f32 |
| 224 | gain_derate | f32 |
| 228 | vel_derate | f32 |
| 232 | stream_divider | u16 |
| 234 | watchdog_ticks | u16, 2 kHz ticks without a COMMAND after which the arm is stopped (the motion watchdog) |
| 236 | gravity_comp | u8: 1 on, 0 off |
| 237 | first_drive_fault.arm | u8: 0 none, 1 left, 2 right — the first drive that went into fault since the robot started |
| 238 | first_drive_fault.drive | u8: 1..7 the joint's drive, 8 the gripper |
| 239 | first_drive_fault.code | u16: the drive's error code then (0 where the bus carries none, as on EtherCAT) |
| 241 | first_drive_fault.tick | u32: the robot's tick then (as TELEMETRY's) |
| 245 | drive_faults | u16: how often a drive went into fault since the robot started (saturating) |
| 247 | cycle_max_us | u16: the longest the control cycle has computed since the robot started [µs], of its 500 µs at 2 kHz; 0 not measured. Near 500 the cycle runs out of time |
| 249 | supply_min | u16: the lowest supply voltage a drive reported since the robot started [10 mV]; 0 none reported (EtherCAT drives do not) |
| 251 | first_drive_limit.arm | u8: 0 none, 1 left, 2 right — the first drive that gave less torque than asked at its power (the supply) or its speed since the robot started |
| 252 | first_drive_limit.drive | u8: 1..7 the joint's drive, 8 the gripper |
| 253 | first_drive_limit.code | u16: low byte why it gave way then, high byte every bit any drive reported since the robot started (also with arm 0); one bit each: 1 board hot, 2 motor hot, 4 power (the supply sagging, or the drive at its power), 8 speed, 16 more torque asked than the drive gives |
| 255 | first_drive_limit.tick | u32: the robot's tick then |
| 259 | drive_limits | u16: how many drive reports said power or speed since the robot started (saturating; a CAN FD drive reports about every 4 ms) |
| 261 | first_drive_fault.detail (alpha.10) | i16: the detail at 264, saturated: what a host of alpha.10 reads |
| 263 | first_drive_fault.cause | u8: which of the drive's checks behind `first_drive_fault.code` found it; 0 for a code with one check and where the drive does not send it |
| 264 | first_drive_fault.detail | i32: what that check measured, in the unit its code and cause give (below); 0 where it measures nothing |
| 268 | recent_drive_faults | 8 × 13 bytes, oldest first: the latest drive faults since the robot started, each `arm u8, drive u8, code u16, tick u32, cause u8, detail i32` as `first_drive_fault`; unused ones all zero. `drive_faults` says how many there were in all |

The drive error codes (`first_drive_fault.code`, DRIVE_SERVICE's `drive_error`) of the ruvion CAN FD drives: 0 none, 1 command timeout, 2 CAN bus off, 3 watchdog reset, 4 undervoltage, 5 overvoltage, 6 3V3 supply, 7 board overtemperature, 8 NTC defective, 9 overcurrent, 10 current offset, 11 current sum, 12 phase open, 13 encoder communication (the encoder does not answer), 14 encoder signal weak, 15 encoder jump, 16 encoder mismatch, 17 gate driver, 18 gate driver config, 19 overspeed, 20 calibration, 21 control overrun, 22 winding overtemperature, 23 motor overtemperature, 24 encoder frozen, 25 encoder speed. Drives before alpha.10's time sent 14 for what 24 and 25 now say. `wire::drive_error_name` and `wire::drive_error_detail` read them.

The causes and details (cause / detail; the drive's manual has them in full):

| Code | Cause | Detail |
|---|---|---|
| 4 undervoltage | 1 below the limit for 15 ms, 2 the supply gone | bus [mV] |
| 5 overvoltage | 1 one sample at the 32 V trip, 2 too high already when the drive's check ended | bus [mV] |
| 6 3V3 supply | 1 at the check, 2 while running | analog supply [mV] |
| 7, 22, 23 overtemperature | 0 | [0.1 °C] |
| 8 NTC defective | 1 the board's out of range; 2 the motor's reads nothing at the check; 3 the motor's missed readings | 1: ADC counts; 2: share of the supply [0.1 %]; 3: readings missed in a row |
| 9 overcurrent | 1..3 phase A..C over the limit; 4..6 phase A..C at the ADC's end | 1..3: [mA]; 4..6: ADC counts |
| 10 current offset | 1..3 phase A..C | counts off the ADC's middle |
| 11 current sum | 0 | [mA] |
| 13 encoder communication | 1 commutation encoder unanswered while running; 2 AS5048A unanswered while homing; 3 magnet sensor not set up at the start; 4 an encoder unanswered while calibrating | 1: reads failed in a row; 2: which reading; 3: 1 AS5048A error flag or no answer, 2 MA600 no answer, 3 MA600 filter register invalid, 4 MA600 filter not taken |
| 14 encoder signal weak | 0 | the weakest coil amplitude (of 4096; normal about 3250, the limit 1400) |
| 16 encoder mismatch | 1 by the motor's voltage, 2 by the RAA2P3200's coils | [electrical degrees] |
| 17 gate driver | 1 at the check, 2 while running, 3 with the winding shorted, 4 while calibrating | the DRV8323's FAULT_STATUS_1 in bits 0..10, VGS_STATUS_2 in bits 11..21 |
| 18 gate driver config | 1 SPI failed, 2 a register read back wrong, 3 a read failed, 4 the status read all ones | 2: the register's address in bits 16.., what it read below; 4: as 17 |
| 19 overspeed | 0 | [milli turns/s] |
| 20 calibration | the step that refused (`wire::calibration_cause`) | in that step's unit |
| 21 control overrun | 0 | how long the loop stood still [µs] |
| 24 encoder frozen | 0 | the position the encoder kept sending (its counts) |
| 25 encoder speed | 0 | the motor's induced voltage in percent of what the encoder's speed makes (about 0: the motor stood while the encoder said it turned; 32767: it turned while the encoder stood) |

Drives before 2026-12-17 send no cause, and a detail only for 14, 24 and 25.

An INFO of 263 bytes (alpha.10) has the detail as an i16, no cause and no recent faults; one of 261 bytes (before alpha.10) no detail either. They read as 0 and none.

The limits are per joint of one arm (both arms of a robot share them).

### SESSION_CONFIG (0x03, 20 B) → CONFIG_ACK (0x83, 23 B)

SESSION_CONFIG:

| Offset | Field | Type | Valid |
|---|---|---|---|
| 4 | token | u32 | |
| 8 | gain_derate | f32 | 0.1 .. 1 |
| 12 | vel_derate | f32 | 0.2 .. 1 |
| 16 | stream_divider | u16 | 2 .. 200 |
| 18 | gravity_comp | u8 | 1 on, 2 off |
| 19 | arms | u8 | the arms in use: 1 left, 2 right, 3 both. Only robots with `CAP_ARM_SELECT` |

- **Partial update:** `0` in any field keeps its current value, so naming one field
  never moves another, and repeating a request changes nothing.
- Applied **only while the arm is not energised** (Idle, no fault latched).
- The config is **sticky robot state**: it holds across hosts coming and going
  until it is changed or the robot reboots. A reboot restores the defaults
  (1.0, 1.0, 8, gravity compensation on, both arms), so a session without gravity
  compensation never outlives the one that asked for it.
- The derates only ever narrow the robot's envelope: `kp_max`, `kd_max` scale with
  `gain_derate`, `v_max` with `vel_derate`. `a_max` (the braking capability) does
  not derate.
- **One arm alone.** An arm not in `arms` is not energised, its gripper neither: it
  hangs, its drives stopped as in Idle. Its faults, its bus and a missing
  calibration of it do not keep the other from operating and do not stop it. Its
  share of a COMMAND is ignored; TELEMETRY goes on reporting what its drives say,
  if they answer. The other arm still keeps clear of it, where it was last read (an
  arm never read since the start: hanging at its zero). The choice takes effect in
  Idle. Naming only arms the robot does not have is out of range.
- A request that names no arms (`arms = 0`) is sent without the field, 19 B, which
  is the whole message before alpha.8: older firmware takes it. A robot reads both.
- `gravity_comp = off` removes the robot's gravity feed-forward (pure torque
  mode). The failure path is unchanged: a stop still ends in the drives' brake.

CONFIG_ACK:

| Offset | Field | Type |
|---|---|---|
| 4 | token | u32, echoed |
| 8 | status | u8: 0 applied, 1 not Idle, 2 out of range |
| 9 | arms | u8, in force: b0 left, b1 right; 0: the robot does not say |
| 10 | reserved | 2 B |
| 12 | gain_derate | f32, in force |
| 16 | vel_derate | f32, in force |
| 20 | stream_divider | u16, in force |
| 22 | gravity_comp | u8, in force: 1 on, 0 off |

The ack always reports the values in force, whatever the status.

### DRIVE_SERVICE (0x05, 12 B) → SERVICE_ACK (0x85, 28 B)

Optional: only robots with `CAP_DRIVE_SERVICE`. Maintenance of **one drive** of
one arm — setting its zero or calibrating it — for robots whose drives can do
that themselves.

DRIVE_SERVICE:

| Offset | Field | Type |
|---|---|---|
| 4 | token | u32 |
| 8 | arm | u8: 0 left, 1 right |
| 9 | drive | u8: 1..7, 8 = the arm's gripper |
| 10 | op | u8, see below |
| 11 | reserved | 1 B |

`drive` names a **drive, not a joint**: where two drives move one pair of joints
(a differential wrist), each is addressed on its own.

| op | Name | Effect |
|---|---|---|
| 0 | STATUS | Reports the drive and its latest job. Starts nothing. |
| 1 | ZERO | Stores where the drive's output stands now as its zero, restarts the drive and checks it then reads ~0. **Nothing moves.** |
| 2 | CALIBRATE_ENCODERS | Calibrates the encoders, keeping the stored motor parameters — what an assembled joint can do. **The drive moves**: a direct drive into both of its end stops, a geared drive at least one motor revolution each way. |
| 3 | CALIBRATE_MOTOR | Full calibration, motor parameters included. **The drive moves**, further and faster; meant for a free shaft. |
| 4 | ABORT | Stops the running job on this drive at once (the drive is restarted). |
| 5 | UPDATE_FIRMWARE | Puts the firmware the robot carries for this drive on it, unless it runs it already, and checks the drive runs it after its restart. Only on robots with `CAP_DRIVE_FIRMWARE`. **Nothing moves**; the drive restarts. |

The protocol cannot know whether the travel a calibration needs is free. Making
sure of that is up to whoever starts it.

SERVICE_ACK:

| Offset | Field | Type |
|---|---|---|
| 4 | token | u32, echoed |
| 8 | arm, drive, op | u8 ×3, echoed |
| 11 | status | u8: 0 none, 1 running, 2 done, 3 failed, 4 refused, 5 aborted |
| 12 | reason | u8, see below |
| 13 | progress | u8, percent while running |
| 14 | drive_state | u8, the drive's own state code; 0xFF = no reply |
| 15 | drive_error | u8, the drive's own error code; 0 = none |
| 16 | position | f32, the drive's reading (rad, output side, within half a turn of its zero) |
| 20 | board, NTC, winding | i8 ×3, °C: the drive's board, the motor's NTC, the motor's winding (from its resistance); -128 = not known |
| 23 | limited | u8, what limits the drive now (the `LIMIT_*` bits of INFO); 0xFF = not known |
| 24 | supply | u16, V × 100, at the drive now; 0 = not known |
| 26 | supply_min | u16, V × 100, the lowest the drive reported since the robot started; 0 = not known |

Firmware before alpha.7 sends the first 20 bytes only; a host reads them, the rest
not known. The health fields come from the slow part of the drive's replies, which
each drive sends in turn: they are a few cycles old.

`reason` for *refused*: 1 robot not Idle or a fault is latched, 2 busy (another job
is running), 3 no such drive or it does not answer, 4 the drive cannot be zeroed or
calibrated over its bus (a robot may offer the services for some drives only, e.g.
one arm's), 5 the drive runs other firmware than the robot carries for it (ZERO and
the calibrations wait for UPDATE_FIRMWARE). For *failed*: 1 timeout,
2 drive fault (code in `drive_error`), 3 not stored (after ZERO the drive does not
read ~0; after a calibration the drive rejected it on its re-check), 4 the host
went silent, 5 the drive is uncalibrated (ZERO needs a calibrated drive), 6 the drive
did not take the firmware, or does not run it after its restart.

A robot with `CAP_DRIVE_FIRMWARE` carries the firmware for each of its drives and
checks what every drive runs when it finds it. A drive that runs another firmware
keeps the robot from energising (OPERATE_REJECTED bit 32) until UPDATE_FIRMWARE has
put the right one on it; the robot does not update a drive on its own.

Rules:

- **One job at a time, robot-wide.** Any further request is refused *busy*, for
  whichever drive. (A calibration moves its drive, and on coupled joints the other
  drive is part of that motion.)
- **Only from Idle without a latched fault.** While a job runs, the robot refuses
  to energise (OPERATE_REJECTED with detail 16).
- **Idempotent by token.** A new token starts a job and is answered *running*. The
  host repeats the same datagram — same token — every 50–100 ms; each repeat is
  answered with the job's current state and starts nothing, also after the job
  ended. A new token is a new job.
- **The repeats are the dead man of a moving job.** If they stop for longer than
  0.5 s, the robot aborts the calibration (*failed*, reason 4). ZERO moves nothing
  and is not watched.
- **ABORT** names the drive, not the token: any host can stop a job.
- STATUS answers *none* for a drive that has no job.

### URDF_READ (0x06, 12 B) → URDF_CHUNK (0x86, 20 + n B)

Optional: only robots with `CAP_URDF_READ`. The robot hands out the URDF it was
built from, byte for byte, so a host gets exactly the model the robot runs.
Read-only and stateless like QUERY: answered in any mode, commits nothing.

URDF_READ:

| Offset | Field | Type |
|---|---|---|
| 4 | token | u32 |
| 8 | offset | u32, where in the URDF to start |

URDF_CHUNK:

| Offset | Field | Type |
|---|---|---|
| 4 | token | u32, echoed |
| 8 | total_len | u32, length of the whole URDF |
| 12 | offset | u32, echoed |
| 16 | urdf_hash | u32, FNV-1a (32 bit) of the whole URDF |
| 20 | data | up to 1024 bytes of the URDF from `offset` |

URDF_CHUNK's length varies: 20 bytes plus the data.
An `offset` at or past the end is answered with no data. The host asks from
offset 0, then from where the data so far ends, until a chunk comes back empty,
and checks the result against `urdf_hash`. If `total_len` or `urdf_hash` differ
between chunks the URDF changed during the read, and the host starts over. A
lost chunk is asked for again; `urdf_hash` also lets a host keep a cached copy
until the robot's URDF changes.

### CALIBRATION_READ (0x0A, 12 B) → CALIBRATION_CHUNK (0x8A, 20 + n B)

Optional: only robots with `CAP_CALIBRATION_READ`. The robot hands out what its
calibration measured of this one unit: per arm the links' masses, centres of
mass and inertia, and the drives' friction and rotor inertia. With the URDF
(geometry, joint axes, limits) that is the unit's dynamic model, for a digital
twin or a host-side simulation. Read-only and stateless like URDF_READ, and
read the same way: answered in any mode, the same two layouts with 0x0A / 0x8A
as the type, `total_len` the record's length and the hash the FNV-1a (32 bit)
of the whole record. The record changes when a calibration is stored; a host
that caches it keeps the hash.

The record, little-endian, every value an f32. A robot may hand out a longer
record than this one: a host reads what it knows and ignores the rest. An arm
that was never calibrated reads as zeros (its fit values as 1).

| Offset | Length | Content |
|---|---|---|
| 0 | 140 | left arm: masses and centres of mass |
| 140 | 140 | right arm: the same |
| 280 | 168 | left arm: friction of drives 1..7 |
| 448 | 168 | right arm: the same |
| 616 | 308 | left arm: inertia |
| 924 | 308 | right arm: the same |

Masses and centres of mass (140 B):

| Offset | Field | Type |
|---|---|---|
| 0 | mass of links 1..7 [kg] | f32[7] |
| 28 | first moment `m·c` of links 1..7 [kg m], x y z each | f32[7][3] |
| 112 | fit of joints 1..7, 0..1: how much of the joint's holding torque the model explains | f32[7] |

Friction of one drive (24 B), at the drive's output, magnitudes ≥ 0, `+` for a
positive and `−` for a negative velocity. Moving, the drive loses
`Fc + Fv·|v|`; `Fs` is what it takes to get it moving from rest (0 = not
measured).

| Offset | Field | Type |
|---|---|---|
| 0 | Coulomb `Fc` +, − [Nm] | f32[2] |
| 8 | viscous `Fv` +, − [Nm s/rad] | f32[2] |
| 16 | breakaway `Fs` +, − [Nm] | f32[2] |

Inertia (308 B):

| Offset | Field | Type |
|---|---|---|
| 0 | links 1..7, ten values each: `m` [kg], `m·cx, m·cy, m·cz` [kg m], `Ixx, Ixy, Ixz, Iyy, Iyz, Izz` [kg m²] | f32[7][10] |
| 280 | rotor inertia of drives 1..7 [kg m², at the drive's output] | f32[7] |

A link's values are in the frame the robot's model gives it, which is not the
URDF's link frame. Its origin is the centre its joint turns about: where the
axes of joints 1..3 meet (the shoulder) for links 1..3, joint 4 (the elbow) for
link 4, where the axes of joints 5..7 meet (the wrist) for links 5..7. With
every joint at zero its x is `base_link`'s x and its y and z are opposite to
`base_link`'s, so z points down a hanging arm; both arms use the same axes. The
inertia tensor is about that origin, not about the centre of mass. The mass and
first moments of the inertia block are those of the first block when both were
measured. The gripper counts to link 7. A drive is not a joint where two drives
turn two joints together (a differential wrist): friction and rotor inertia are
per drive.

The values are a fit to measured torques. Together they reproduce what the
arm's drives have to give for a motion; one value alone need not be the
physical one. What no torque depends on stays zero (the mass of links 1..3,
which sit at the shoulder), what two values share is split between them (a
link's inertia about its joint and that drive's rotor), and a single link's
tensor or a rotor can come out negative. A simulator that wants a physical
`<inertial>` per link cannot take them as they are.

### FIRMWARE_WRITE (0x07, 25 .. 1048 B), FIRMWARE_APPLY (0x08, 20 B), FIRMWARE_CONFIRM (0x09, 16 B) → FIRMWARE_ACK (0x87, 24 B)

Optional: only robots with `CAP_FIRMWARE_UPDATE`. A new firmware
for the robot's controller, sent in pieces and then started. `drive` 0 names
the controller (`arm` is then ignored); 1..8 are kept for an arm's drives and
its gripper, which a robot refuses (*no target*) until it can update them.

FIRMWARE_WRITE:

| Offset | Field | Type |
|---|---|---|
| 4 | token | u32 |
| 8 | arm | u8 |
| 9 | drive | u8: 0 the controller |
| 10 | reserved | 2 B |
| 12 | total_len | u32, the whole image in bytes |
| 16 | image_crc | u32, CRC-32 (IEEE, as zlib) of the whole image |
| 20 | offset | u32, where in the image the bytes sit |
| 24 | data | 1 .. 1024 bytes of the image from `offset` |

FIRMWARE_APPLY: `token u32` @4, `arm u8` @8, `drive u8` @9, reserved 2 B,
`total_len u32` @12, `image_crc u32` @16 — the image to start.

FIRMWARE_CONFIRM: `token u32` @4, `arm u8` @8, `drive u8` @9 (0, the
controller), reserved 2 B, `build_id u32` @12 — the build the robot is to keep,
as its INFO reports it.

FIRMWARE_ACK, the answer to all three:

| Offset | Field | Type |
|---|---|---|
| 4 | token | u32, echoed |
| 8 | arm, drive | u8 ×2, echoed |
| 10 | status | u8: 0 none, 1 receiving, 2 complete, 3 applying, 4 refused, 5 failed, 6 confirmed |
| 11 | reason | u8, see below |
| 12 | received | u32, bytes of the image that have arrived, all from its start |
| 16 | total_len | u32, the image being received (0 with none) |
| 20 | image_crc | u32 |

`reason` for *refused*: 1 the robot is not Idle (or a drive service runs), 2 no
such target, 3 larger than the target has room for, 4 out of order (a piece past
`received`, a piece other than the last shorter than 1024 bytes, or a new image
that does not start at offset 0), 5 FIRMWARE_APPLY for an image that has not
arrived whole, 6 FIRMWARE_CONFIRM names another build than the one that runs, 7
the firmware that runs is on trial itself and takes no other image yet. For
*failed*: 1 the CRC of what was stored is not `image_crc`, 2 writing the flash
failed, 3 what arrived is not firmware for this target. A failed image is sent
again from offset 0.

Rules:

- `total_len` and `image_crc` name the image. A piece of another image starts it
  over, and has to be at offset 0.
- The host sends the pieces in order, 1024 bytes each but the last, each at the
  `received` of the last answer, and repeats a piece (fresh token) until its
  answer comes. The robot takes a piece only where the image so far ends, so a
  repeat changes nothing. A robot may take a few seconds to answer the first
  piece while it makes room.
- When the last byte is in, the robot checks what it stored: its CRC, and that
  it is firmware for the target at all (a CRC only says the bytes arrived). It
  answers *complete* or *failed*.
- FIRMWARE_APPLY starts a complete image: the robot answers *applying*, then
  restarts into it. Only from Idle. The robot keeps the firmware before.
- The new firmware runs **on trial**: INFO and TELEMETRY say so in `state_flags`
  b5. It stays once the host, having read its INFO, sends FIRMWARE_CONFIRM with
  the `build_id` it read, and the robot answers *confirmed*. So a firmware stays
  only when it hears its host and is heard by it. A firmware not on trial
  answers *confirmed* too and changes nothing. The reference host client
  confirms whenever it connects to a robot that reports b5.
- A firmware that is not confirmed is given up: the robot restarts it a few
  times, then goes back to the firmware before (the reference controller after
  three starts of 30 s each, whether the new firmware hung or ran unconfirmed,
  and across a power cut too). Whether the new one runs, INFO's `build_id` tells
  once the robot answers again.
- On trial a robot takes no other image (*refused*, reason 7): that would
  overwrite the firmware it could still go back to.

## 4. Session

The robot runs one session state machine, ticked at 2 kHz.

```
IDLE ──────► OPERATING      desired = Operate and the doorway is open
  │              │ desired = Idle   → controlled stop → IDLE
  │              │ stream stale     → immediate stop  → IDLE + fault latched
  │              │ fault            → immediate stop  → IDLE + fault latched
  │
  └────────► CALIBRATING    desired = Calibrate and the doorway is open
                 │ done / failed / desired = Idle / stale / fault → IDLE
```

**IDLE** is the only unsupervised state: the drives brake (quick stop). Every
failure path ends here. Silence is fine in IDLE for as long as it lasts.

**The doorway** to OPERATING or CALIBRATING opens when all of these hold:

1. **Idle first.** Since the robot booted, the host has streamed `desired = Idle`
   at least once. A host that was operating before the robot rebooted and keeps
   streaming Operate therefore cannot re-energise the arm without arming again.
   Only a reboot resets this. While unarmed, the doorway waits silently.
2. **Stable stream.** COMMANDs have arrived without a gap for 100 ms.
3. **Hardware ready.** The drive bus is healthy.
4. **No fault latched.**
5. **No drive service running.**
6. **Calibration present** — required for Operate only while gravity compensation
   is on (that is the only thing that reads it).

If the stream is stable and armed but a condition fails, the robot posts one
OPERATE_REJECTED event with the reasons (§5) and keeps waiting.

**Entering OPERATING** enables the drives; the gains ramp up from zero.

**Controlled stop.** `desired = Idle` while operating brakes the targets until
every joint is below 0.05 rad/s, or for at most 2 s, then quick-stops to IDLE.
It is one-way: switching back to Operate does not cancel it; the host comes back
through the doorway.

**Gaps and the motion watchdog.** Two stages, both the robot's, both in INFO:

- A gap longer than `hold_ticks` (5 stream periods: 20 ms at 250 Hz): the arm
  stops following. Its references brake to a standstill within their limits, any
  τ_ff fades out, and it holds there with the commanded gains and gravity
  compensation (`state_flags` b4). A gripper keeps its force. Nothing is latched and the mode stays: the
  next COMMAND carries on from the held pose. A host that stutters makes the arm
  pause, nothing more.
- No COMMAND for `watchdog_ticks` (300 ms on the Legatus, whatever the rate): the
  host counts as gone. The arm is stopped at once and a fault is **latched**
  (`FAULT_WATCHDOG`); the stream falls back to Idle and must come back through
  the doorway.

While CALIBRATING the robot runs on its own, so only the second stage applies.

**Fault latch.** Set by a bus, drive, sensor or flash fault and by the watchdog.
While latched, nothing energises. It clears when the cause is gone **and** the host
streams `desired = Idle` — the host's acknowledgement that it saw the fault.

**CALIBRATING** runs the robot's own model calibration (gravity, and where the
robot has them friction and inertia, fitted as one model) and applies the result
(CALIB_DONE). `calib_progress` covers the whole run; it is not linear in time. A successful run happens once per power cycle;
another attempt is refused with CALIB_FAILED(6). An aborted run can be retried.
However a run ends (done, failed, the stream lost), the robot leaves Idle again
only after the host has streamed `desired = Idle`: a host that is still asking
for Calibrate when the run ends — it learns of the end from the event — does not
start another run, and CALIB_DONE / CALIB_FAILED stays the latest event.
This is unrelated to DRIVE_SERVICE, which calibrates a drive's encoders.

## 5. Codes

**fault_bits** (TELEMETRY, INFO): b0 bus dead, b1 drive fault, b2 drive dropout,
b3 sensor, b4 calibration flash, b5 watchdog.

**Events** (`evt_code`, `evt_detail`):

| Code | Event | Detail |
|---|---|---|
| 1 | WATCHDOG_TRIPPED | |
| 2 | FAULT_LATCHED | fault_bits |
| 3 | FAULT_CLEARED | |
| 4 | CALIB_DONE | |
| 5 | CALIB_FAILED | 1 stream lost, 2 fit rejected, 3 flash, 4 aborted by the host, 6 already calibrated this power cycle, 7 the arm the robot calibrates is not in use, 8 the other arm does not hang at home, at rest |
| 6 | OPERATE_REJECTED | bits: 1 no calibration, 2 bus, 8 fault latched, 16 drive service running, 32 a drive runs other firmware than the robot carries for it |
| 7 | CONFIG_APPLIED | |
| 8 | CONFIG_REJECTED | |

## 6. Guarantees

- The protocol only produces commands. All safety sits behind it, on the measured
  state, and reads no protocol state.
- Limits never change while the arm is energised.
- A host can only narrow the robot's envelope (derates ≤ 1), never widen it.
- No command can prevent a quick stop: the watchdog and faults lead there
  unconditionally, and the drives' own dead man lies below that.
- Drive services run only from Idle, one at a time, and keep the arm from
  energising while they run.
