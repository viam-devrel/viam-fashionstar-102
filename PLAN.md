# Plan: Viam arm module for the Fashion Star "Star Arm 102"

Date: 2026-09-16. Host: this laptop (robot-Racoon), arm on /dev/ttyUSB0 (CH340, 1a86:7523).

## What we know

Hardware
- Star Arm 102 = 6 revolute joints + 1 gripper/handle joint, 420 mm span, 12-bit magnetic encoders.
- No controller board. Servos are daisy-chained on one half-duplex TTL bus that ends in the UC-01 USB adapter (CH340).
  The host speaks raw Fashion Star servo protocol. Servo IDs 0-5 = joints 1-6, ID 6 = gripper/handle. (102-HD adds a lock button board at ID 7.)
- Bus baud: 1,000,000 8N1 (arm servos are pre-configured to 1 Mbps; bare servos default to 115200).
- Three variants share kinematics and limits: 102-LD (leader, handle, 12V 2A), 102-HD (hover leader, 12V 10A), 102-FL (follower with gripper, 12V 10A). Which one we have is unconfirmed.
- Spec joint ranges (deg): J1 +-110, J2 0..180, J3 0..270, J4 +-90, J5 +-65, J6 +-150, gripper 0..90. The official URDF uses different limits; verify on hardware.
- Official URDF: Star-Arm-102/ROS2_HUMBLE/src/stararm102_description/urdf/stararm102_description.urdf (servo 0 deg == URDF zero per official driver).
- Official driver home pose: all servos 0.0 deg, gripper servo 50.0 deg. Startup: stop_on_control_mode(0xFF, 0x10, 0) then reset_multi_turn_angle(0xFF).

Protocol (confirmed from official SDK v1.3.12 and wiki)
- Request `12 4C cmd len params cksum`, response `05 1C cmd len params cksum`; cksum = sum of all preceding bytes mod 256; little-endian; angles in 0.1 deg; 0xFF broadcast.
- Commands the module needs: 1 PING, 3/4 READ/WRITE_DATA, 14 SET_ANGLE_MTURN_BY_INTERVAL (`<BiIHHH id,angle,interval_ms,t_acc,t_dec,power_mW`),
  16 QUERY_ANGLE_MTURN (`<B` -> `<Bih`), 17 RESET_MULTI_TURN_ANGLE, 22 QUERY_SERVO_MONITOR (`<B` -> `<BHHHHBih` voltage,current,power,temp_adc,status,angle,turns),
  24 STOP_ON_CONTROL_MODE (`<BBH id,mode,power`; 0x10 torque off, 0x11 hold, 0x12 damping), 25 SYNC_COMMAND (sub 14 for motion, sub 22 for reading all joints in one exchange).
- Status bits (addr 5 / monitor): b0 executing, b1 cmd error, b2 stall, b3 overvolt, b4 undervolt, b5 overcurrent, b6 overpower, b7 overtemp.
- Data table: 34 servo ID, 36 baud code, 46 power-on torque, 48 angle-limit switch, 51/52 angle limits.

Bench state (2026-09-16, arm powered at 12 V)
- Port is free, user is in `dialout`. Unpowered, the bus is silent at every baud; powering the arm re-enumerated the CH340 (port briefly disappeared).
- Powered: PING at 1,000,000 baud answers on IDs 0-6. No ID 7. **Variant confirmed by owner: 102-LD** (leader arm with finger-ring handle, RA8-U01H-M x4 / RA8-U02H-M / RA8-U03H-M x2, 12 V 2 A).
- Monitor readings at rest: 11.8-12.0 V, 30 mA, ~26 C per servo, status 0x00. Resting angles (deg): id0 -97.1, id1 +30.4, id2 -1.6, id3 +11.4, id4 -6.8, id5 +99.1, id6 +0.5.
- Data table: baud code 36 = 8 (confirms 8 == 1 Mbps), power-on torque 46 = 0 (torque off at boot), angle-limit switch 48 = 1, limits 51/52 read as +-180.0 deg (servo-side limits are wide open; the module must enforce joint limits itself).

Toolchain / account
- Python 3.14 + uv, viam CLI 1.6.0 (1.8.0 available), viam-server binary present, not running as a service. No Go, no Docker.
- Logged in as alejandro.mijares@viam.com. Org "Alejandro's Org" (id 3d9d6b50-5eef-4aec-a2a3-fb56f93ce80b) has machines inverse3-pi and mac, no public namespace set, no machine for this laptop.
- No existing Viam module for Fashion Star servos or this arm in the registry or on GitHub.

## Decision: Go module, modeled on viam-devrel/so-101

Why Go: rdk gives us kinematics parsing, forward kinematics for EndPosition, joint-limit checking, and motion-service delegation for MoveToPosition for free. Every Viam hobby-arm module (so-101, roarm, dofbot, trossen, ufactory) is Go. The Python SDK's Arm interface just had a breaking abstract-method change (PR #1250) that is not yet in a PyPI release, and Python 3.14 wheels are a risk.
The protocol layer is small (about 10 commands) and easy to port from the official Python SDK.

Alternative if speed of first motion matters more: Python with the PyPI `fashionstar-uart-sdk`, joint-only, `support_cartesian_commands=false`, wrapped with `rdk:builtin:wrapper_arm` for Cartesian moves.

Model triplet: `<namespace>:fashionstar:stararm102` (arm), `<namespace>:fashionstar:stararm102-gripper` (gripper). Namespace must be the org's public namespace (to be set).

## Phases

### Phase 0 - Bring-up and identify the arm (bench, no code)
1. Plug in the 12 V supply to the UC-01 (DC5521 on LD, XT30 on HD/FL). Confirm the UC-01 TTL voltage switch is on the servos' setting.
2. Re-run the ping sweep at 1,000,000 baud (scratch script `ping_sweep.py`). Expect IDs 0-6 (+7 on HD).
3. Read monitor data for each servo (voltage, temperature, angle) and note the resting angles.
4. Identify the variant from servo labels and ID 7 presence. Record servo models per joint (torque and power caps depend on it).
5. With torque off, hand-move each joint to its mechanical limits and record encoder angles. Reconcile with the spec table and the URDF.
6. Read data-table params 36 (baud), 46 (power-on torque), 48/51/52 (limits) for the record. Do not write anything yet.

### Phase 1 - Scaffold and accounts  (DONE 2026-09-16; machine "framework" id 12903e32-34c4-4adb-9405-1daf90bbc456, part 8a81a3b1-a1a0-4987-a569-ad12cf7fb592)
1. Install Go (>= version required by current rdk) and update the viam CLI to 1.8.0.
2. Set a public namespace on "Alejandro's Org" in app.viam.com (or pick another org that already has one).
3. `viam module generate --language go --resource-subtype arm --name fashionstar --model-name stararm102 --public-namespace <ns> --register`.
4. Create a machine for this laptop in app.viam.com, install viam-server as a systemd service, record the part id.
5. `git init`, MIT license (matches upstream), README skeleton, CI file from the generator.

### Phase 2 - Protocol layer (`internal/uservo`)  (DONE 2026-09-16; sync read of 7 servos = 4.3 ms)
1. Frame encode/decode with checksum; byte-exact unit tests using frames recorded in Phase 0 (e.g. PING id 0 = `12 4C 01 01 00 60`).
2. Port handling: one goroutine-safe `Bus` with a mutex, per-command timeout, input flush before each request, 5-10 ms inter-command spacing.
3. Commands: Ping, ReadData/WriteData, QueryAngleMTurn, QueryMonitor, SetAngleMTurnByInterval, SyncSetAngleMTurnByInterval, SyncMonitor, StopOnControlMode, ResetMultiTurnAngle.
4. A small `cmd/busscan` tool that lists servos, voltage, temperature, angle. Useful for support later.

### Phase 3 - Kinematics  (DONE 2026-09-16 except hardware zero check; SVA JSON generated from URDF via rdk, bbox geometry)
1. Convert the official URDF to Viam SVA JSON (mm, degrees; 6 revolute joints; gripper links omitted, flange frame at joint6 output). Keep the URDF in the repo too since GetKinematics can serve either format.
2. Validate with the built-in `fake` arm using `model-path`, check the 3D SCENE tab, and run `viam machines part motion print-config`.
3. On hardware, confirm servo zero == URDF zero (official driver assumes this). Add per-joint `offsets_deg` and `invert` config for calibration drift.
4. Add collision geometry (capsules per link) from URDF link dimensions.

### Phase 4 - Arm component  (CODE DONE 2026-09-16; read paths verified live via viam-server, motion paths untested on hardware)
Config attributes: `serial_path` (default by-id path), `baud_rate` (1000000), `servo_ids` ([0..5]), `default_speed_deg_s`, `max_power_mw`, `accel_ms`, `joint_offsets_deg`, `joint_limits_deg` override, `torque_on_close` (bool), `motion_service` (optional dep name).
1. `Validate`: path required, ids length 6, declare motion service dependency.
2. `JointPositions`: SyncMonitor over the 6 IDs, apply offsets, return radians as Inputs.
3. `MoveToJointPositions`: clamp to limits (rdk `CheckDesiredJointPositions`), compute interval from max joint delta / speed, one SyncCommand sub-14 frame, then poll until status bit0 clears or position within tolerance.
4. `MoveThroughJointPositions`: sequential waypoints honoring `MoveOptions` velocity/acceleration; cancellable via ctx.
5. `IsMoving`: monitor status bit0 across joints. `Stop`: StopOnControlMode 0x11 (hold) for all joints.
6. `EndPosition`: FK via the parsed model. `MoveToPosition`: delegate to motion service (so-101 pattern). `Kinematics`, `Geometries`, `Properties` (cartesian true, manual mode false).
7. `DoCommand`: `torque_off`, `torque_on`, `home`, `read_monitor` (voltage/current/temp/status per joint), `set_zero` (guarded).
8. `Close`: hold or release torque per `torque_on_close`.
9. Fault handling: overtemp/stall bits surface as errors and logs; reconnect on serial errors.

### Phase 5 - Handle (LD) and future variants  (handle sensor DONE and verified live)
- 102-LD (ours): servo 6 is the handle joint. Expose it read-only as a `sensor` model (`stararm102-handle`, degrees + monitor data), torque off. Also expose the whole arm's monitor data through the arm's DoCommand.
- Leader use case: a `torque_off` / `damping` mode so the arm can be moved by hand while JointPositions streams at ~50-100 Hz (LeRobot teleop pattern).
- Later, for FL: `rdk:component:gripper` on servo 6. For HD: lock board at ID 7 as a `switch`.

### Phase 6 - Hardware test and dev loop
1. Dev loop: `viam module reload-local --part-id <id>` after each build.
2. First motion: single joint, 5 deg, low `max_power_mw`, hand on the power switch. Then full home pose.
3. Verify JointPositions round-trip, limits, Stop mid-move, IsMoving.
4. Motion service test: `Move` to a pose 20 mm from current, check planner uses the kinematics, then a small pick-and-place style sequence.
5. Soak: 10 min of monitor polling at 20 Hz, check for CH340 dropouts at 1 Mbps.

### Phase 7 - Package and publish
1. `meta.json` (linux/amd64, linux/arm64 for Raspberry Pi), README with config example and a wiring/power section, CHANGELOG.
2. GitHub Actions with `viamrobotics/build-action@v1`, tag `v0.1.0`, publish as `public_unlisted` first.
3. Optional follow-ups: leader/follower teleop (LD -> FL), LeRobot data export.

## Risks and open questions
- LD servos are light leader-arm servos (RA8-U01H/U02H/U03H); keep power caps conservative and treat torque-on positioning as low-load only.
- URDF limits disagree with the spec sheet (J3, J4). Hardware measurement in Phase 0 decides.
- URDF zero == servo zero is assumed by the official driver; calibration offsets are the fallback.
- CH340 at 1 Mbps on a Raspberry Pi is untested here.
- No official DH table; SVA conversion from URDF needs a validation pass in the 3D scene.
- Upstream repos claim MIT in README but ship no LICENSE file.

## Finding 2026-09-16: the 102-LD cannot be driven
Motion tests (cmd 14 multi-turn, cmd 11 single-turn, sync, stop-hold 0x11 at 0 and 4000 mW) all leave the servo at
357 mW / 30 mA with no angle change; the servo sets status bit0 "executing" and never clears it on its own.
Fashion Star's product page lists the LD as "Collection only, handheld drag", hover/lock "No, drops when released".
=> LD servos are position sensors for teleop data collection. Module gained `read_only: true` and a "move did not
start" diagnosis. All motion code paths remain UNTESTED on motorized hardware (FL / HD).
Lesson: never send stop-hold (0x11) with power to an idle servo; it holds the stale last target.

## Immediate next actions
1. Set `read_only: true` on the arm config of machine "framework".
2. Hand-measure joint ranges and servo zero vs URDF zero on the LD (torque-free, so easy); set joint_limits_deg / offsets.
3. Build the leader use case: stream JointPositions + handle at 50-100 Hz (this is what the LD is for).
4. Get access to a 102-FL or HD to exercise MoveToJointPositions, Stop, manual mode, motion-service moves.
5. Commit, push to GitHub, set meta.json url, tag v0.1.0.
