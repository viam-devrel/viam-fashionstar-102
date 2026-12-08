# Viam module: Fashion Star Star Arm 102

`devrel:fashionstar` drives the [Fashion Star Star Arm 102](https://fashionstar.com.hk/wiki/robot-arm/star-arm-102/), a 6-DoF arm whose RA8/RP8/RX8 UART bus servos hang off one half-duplex TTL bus behind the UC-01 USB adapter (a CH340). There is no controller board: the module speaks the servo protocol directly at 1,000,000 baud.

Developed and tested on the **102-LD** (leader arm with a finger-ring handle). **The LD is a passive data-collection arm**: Fashion Star lists it as "collection only, handheld drag" with no hold or hover capability, and on the bench its servos accept position commands, flag them as executing, but never draw motor power or move. Configure it with `read_only: true` and use it as a teleop leader, a joint and handle source, and a frame-system source. The motion paths in this module (moves, trajectories, Cartesian moves through the motion service, hold) are implemented but **have not been exercised on motorized hardware** (102-FL / 102-HD). See [Variants](#variants).

## Models

| Model | API | Purpose |
|---|---|---|
| `devrel:fashionstar:stararm102` | `rdk:component:arm` | The six joints: joint reads, joint moves, waypoint and streamed trajectories, forward kinematics, Cartesian moves through the motion service, manual (released) mode, telemetry |
| `devrel:fashionstar:stararm102-gripper` | `rdk:component:gripper` | The handle servo as a read-only gripper: PercentOpen tracks the handle, plus raw monitor data |

## Wiring and power

You need:

- **A 12 V DC supply.** The 102-LD takes it through a DC5521 barrel jack (5.5 × 2.1 mm) and needs at least 2 A. The motorized 102-HD and 102-FL take it through an XT30 connector and need about 10 A. An undersized supply browns out under load, and the brownout reads as a servo fault. Check the UC-01's label or Fashion Star's wiki for the barrel polarity before you plug it in.
- **The UC-01 adapter** that ships with the arm. It is a CH340 USB-serial chip with the servo bus on one side. The servos are already daisy-chained to it, so there is no other wiring.
- **A USB-C cable** from the UC-01 to the host.

Steps:

1. Set the UC-01's TTL voltage switch to match the servos.
2. Connect the 12 V supply **before** you start viam-server. Without power, the USB link still comes up but no servo answers. Plugging power in can also make the adapter reconnect under a new device name.
3. Connect USB and find the port:
   - **Linux:** `/dev/ttyUSB*`. Use a stable path in `serial_path`. With one adapter, `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` works. CH340 chips have no serial number, though, so two of them (say a leader and a follower) get the **same** by-id path. In that case use `/dev/serial/by-path/...` instead, which is tied to the physical USB port. The viam-server user needs access to the port: on Debian/Ubuntu, add it to the `dialout` group.
   - **macOS:** run `ls /dev/cu.usbserial-*` and use that path. Recent macOS includes a CH340 driver. If no port appears, install WCH's CH34x driver.
4. Check the bus. Once the arm is configured, `{"command": "ping"}` on the arm should list servos 0 through 6, and the startup log prints each servo's voltage, which should be about 12 V. From a source checkout you can also check without Viam: `go run ./cmd/busscan -port <serial_path>`.

### Troubleshooting

| Message | Cause and fix |
|---|---|
| `open <path> at 1000000 baud: ...` | Wrong `serial_path`, the port is in use by another program, or (on Linux) the viam-server user is not in `dialout` |
| `servo(s) [...] did not answer at 1000000 baud; check the 12 V supply and the bus cable` | No 12 V, the UC-01 voltage switch is set wrong, or the adapter reconnected under a new name after power was applied. Restart the module once power is on |
| `sync monitor: N of 6 servos answered` while running | Loose bus cable, or a brownout from an undersized supply |
| `joint N is at ... deg, outside its limits` (warning at startup) | The joint really is past the URDF limit, or it needs `joint_offsets_deg` / `joint_directions` / `joint_limits_deg` |
| `move did not start: ...` | A 102-LD was driven without `read_only: true`. Its servos cannot move. Set `read_only: true` |

## Arm

### Configuration

```json
{
  "serial_path": "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
}
```

All attributes:

| Name | Type | Default | Description |
|---|---|---|---|
| `serial_path` | string | required | UC-01 serial device |
| `baud_rate` | int | `1000000` | Bus speed. Arm servos ship at 1 Mbps; bare servos default to 115200 |
| `servo_ids` | int[6] | `[0,1,2,3,4,5]` | Joint servos, base to wrist |
| `handle_servo_id` | int | `6` | Handle/gripper servo; `-1` if none |
| `speed_deg_per_sec` | float | `45` | Default joint speed for moves (1-360) |
| `accel_ms` | int | `200` | Servo acceleration and deceleration ramp per move |
| `max_power_mw` | int | `4000` | Per-servo power cap while moving or holding; `-1` removes the cap |
| `joint_offsets_deg` | float[6] | zeros | `servo = joint * direction + offset` |
| `joint_directions` | (1\|-1)[6] | ones | Sign per joint |
| `joint_limits_deg` | [min,max][6] | URDF limits, zero edges widened | Overrides the model's joint limits, exactly as given |
| `position_tolerance_deg` | float | `1` | A move is done when every joint is this close and idle |
| `hold_on_start` | bool | `false` | Engage the servos where they are when the module starts. Leave false for a leader arm |
| `release_on_close` | bool | `true` | Turn torque off when the resource closes |
| `reset_multi_turn_on_start` | bool | `true` | Re-base any servo reporting more than half a turn from zero |
| `timeout_ms` | int | `50` | Bus response timeout |
| `motion` | string | `builtin` | Motion service used for `MoveToPosition` |
| `read_only` | bool | `false` | Set for the 102-LD: motion methods, manual mode and the `release`, `hold`, `damping` and `reset_multi_turn` commands fail fast with a clear error, `GetProperties` reports no Cartesian or manual-mode support, `Stop` does nothing, `IsMoving` is always false, reads keep working. Multi-turn angles are still re-based at startup |

### Behaviour

- **Joint positions** come from one synchronized monitor read of all six servos (about 200 Hz on the bench). Joint `i` is servo `servo_ids[i]`; servo zero is the URDF zero, matching Fashion Star's ROS 2 driver.
- **MoveToJointPositions** clamps to the joint limits, sends one synchronized move whose duration comes from the largest joint travel divided by the speed, and blocks until every joint is within tolerance. Pass `extra: {"wait": false}` to return immediately or `extra: {"speed_deg_per_sec": 20}` to override the speed.
- **MoveThroughJointPositions / GoToInputs** pace waypoints so the next command goes out when the arm is within a small lookahead of the current one, giving one continuous motion. `MoveOptions` velocity caps are honoured.
- **MoveThroughJointPositionsStreamed** writes each timed point when it is due; the servo interpolates over the gap to the previous point.
- **MoveToPosition** delegates to the motion service, which plans with the model returned by `GetKinematics`.
- **Stop** cancels the running move and holds every joint. **Manual mode** on releases the joints so the arm can be guided by hand; off holds them. Any motion command leaves manual mode. The arm starts in manual mode unless `hold_on_start` is set.
- Servo faults (stall, over-temperature, over-current, over-power) abort a move and put the joints into hold.
- **Hold never uses the servo's "stop and hold" mode on an idle servo.** That mode holds the servo's last *target*, which after power-on or hand-guiding is stale (typically 0), so it can snap the arm. Hold and Stop instead command a short move to the current angle.
- A move whose servos never draw motor power or change angle fails with a "move did not start" error that names the read-only cause.

### Kinematics

`internal/kinematics/stararm102.json` is generated from a 6-DoF cut of Fashion Star's official URDF by `go run ./cmd/genkinematics`: rdk's URDF converter builds the SVA tree and each link gets an axis-aligned bounding box from its STL mesh as collision geometry. The end-effector frame `tool` sits at the handle pivot. Frames: `base_link`, `link1` to `link6`, `tool`; joints `joint1` to `joint6`.

The default joint limits (degrees) are the URDF's, with the two zero edges widened by 5° because a folded arm rests a degree or two past them: joint1 ±130, joint2 -5..180, joint3 -180..5, joint4 -90..126, joint5 ±69, joint6 ±180. Without the margin, viam-server's motion planner rejects the resting pose and teleop fails with "zero IK solutions". Fashion Star's spec sheet quotes different ranges for some joints; measure your arm and set `joint_limits_deg` if needed. The servos' own angle-limit registers ship wide open, so the module is the only thing enforcing limits.

### DoCommand

| Command | Arguments | Effect |
|---|---|---|
| `{"command": "monitor"}` | | Voltage, current, power, temperature, status and angle per joint, plus the handle |
| `{"command": "handle"}` | | The handle servo's monitor data |
| `{"command": "release"}` | | Torque off on all joints (manual mode on) |
| `{"command": "hold"}` | | Hold all joints where they are (manual mode off) |
| `{"command": "damping", "power_mw": 500}` | optional power | Joints resist but can be pushed |
| `{"command": "home", "speed_deg_per_sec": 30}` | optional speed | Move every joint to 0 |
| `{"command": "ping"}` | | Which configured servos answer |
| `{"command": "reset_multi_turn"}` | | Re-base multi-turn angles; joints must be released |
| `{"command": "read_register", "id": 0, "addr": 36}` | servo id, data-table address | Raw register read (36 = baud code, 46 = power-on torque, 51/52 = angle limits) |

## Gripper

```json
{
  "arm": "arm",
  "closed_deg": 0,
  "open_deg": 55
}
```

| Name | Type | Default | Description |
|---|---|---|---|
| `arm` | string | required | The `stararm102` arm whose bus carries the handle servo |
| `closed_deg` | float | `0` | Handle angle that reads as fully closed (0.0) |
| `open_deg` | float | `55` | Handle angle that reads as fully open (1.0). Swap with `closed_deg` to invert |

The defaults were measured on one 102-LD (about 0° shut, 54.6° fully open, 9° at rest). Handles vary, so check yours: squeeze the handle shut, run the gripper's `{"command": "monitor"}` and note `angle_deg`, then do the same fully open.

`PercentOpen` returns the handle's opening from 0.0 to 1.0, clamped. The handle is a passive input, so `SetPercentOpen`, `Open` and `Grab` return an error. `Stop` does nothing and `IsMoving` is always false.

DoCommand:

| Command | Effect |
|---|---|
| `{"command": "get_position"}` | `{"position_percentage": 0-100}`, the leader-gripper contract the teleop services read today |
| `{"command": "monitor"}` | The handle servo's angle, voltage, current, power, temperature and status |

When the gripper runs in the same module process as the arm, it reads the bus directly. Otherwise it goes through the arm's `{"command": "handle"}`.

## Teleop

The 102-LD leads [`viam:teleop:leader-follower`](https://github.com/viam-modules/teleop), mirroring its pose onto any arm. Its servos cannot hold, so use `leader_hold: "none"` and `align_on_start: false`. Add the follower arm, its gripper and the `viam:teleop` module as usual.

```json
{
  "components": [
    {
      "name": "leader-arm",
      "api": "rdk:component:arm",
      "model": "devrel:fashionstar:stararm102",
      "attributes": { "serial_path": "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0", "read_only": true },
      "frame": { "parent": "world", "translation": { "x": 0, "y": 0, "z": 0 } }
    },
    {
      "name": "leader-handle",
      "api": "rdk:component:gripper",
      "model": "devrel:fashionstar:stararm102-gripper",
      "attributes": { "arm": "leader-arm" }
    }
  ],
  "services": [
    {
      "name": "teleop",
      "api": "rdk:service:generic",
      "model": "viam:teleop:leader-follower",
      "attributes": {
        "leader_arm": "leader-arm",
        "follower_component": "follower-gripper",
        "leader_hold": "none",
        "align_on_start": false,
        "leader_gripper": "leader-handle",
        "follower_gripper": "follower-gripper",
        "leader_gripper_read_command": { "command": "get_position" },
        "leader_gripper_read_key": "position_percentage"
      }
    }
  ]
}
```

Joint-state teleop (copying joint angles rather than the pose) to a reBot B601 needs a per-joint sign and offset mapping in the teleop service: for example, joint2 runs 0..180° here and -180..0° on the B601.

## Variants

| Variant | Servo 6 | Notes |
|---|---|---|
| 102-LD (tested) | handle with finger rings | Passive: servos report position only. Use `read_only: true` |
| 102-FL | rotating gripper | Motorized; the module's motion paths target it but are untested there. The gripper model reads it but does not drive it yet. Consider `hold_on_start: true` |
| 102-HD | handle plus a lock board at servo id 7 | Lock board is not driven by this module yet |

## Development

```sh
go test ./...                                   # unit tests (no hardware)
go run ./cmd/busscan                            # read-only bus check against the arm
viam module reload-local --part-id <part-id>    # build and hot-reload onto a local viam-server
go run ./cmd/genkinematics                      # regenerate stararm102.json after editing the URDF
```

Protocol reference: Fashion Star [UART servo protocol](https://fashionstar.com.hk/wiki/protocols/servo/uart-rs485/) and the `fashionstar-uart-sdk` Python package. Kinematics: [Star-Arm-102](https://github.com/servodevelop/Star-Arm-102) `ROS2_HUMBLE/src/stararm102_description`.

## License

MIT. The URDF and meshes under `internal/kinematics` derive from Fashion Star's Star-Arm-102 repository (MIT).
