# Teleop-ready Star Arm 102 module: design

Date: 2026-12-07. Status: approved; spec review passed.

## Goal

Make this module usable as the **leader** in Viam teleoperation with the Star Arm 102-LD:

- `viam:teleop:leader-follower` (pose mirroring onto any 6-DoF follower), including the handle
  mirrored onto the follower's gripper.
- A joint-state teleop service driving reBot B601 arms (the joint mapping itself is out of scope,
  see below; this module only has to be a correct joint and gripper source).

And publish it as `devrel:fashionstar` v0.1.0 alongside `devrel:so101-arm` and `devrel:rebot-b601`.

## Decisions

| Topic | Decision |
|---|---|
| RDK version | Pin `go.viam.com/rdk v1.19.0-rc0` (first release with gripper `SetPercentOpen` / `PercentOpen` / `Properties`). Bump to v1.19.0 final when it ships; do not tag the registry release before then, or tag it `-rc`. |
| Gripper drive | Read-only. Driving the 102-FL gripper is deferred until an FL is on the bench. |
| Teleop compat | Gripper answers `{"command":"get_position"}` with `{"position_percentage": 0..100}`, the contract both teleop services use today. Remove once they call `PercentOpen`. |
| Namespace | `devrel`. Module `devrel:fashionstar`; models `devrel:fashionstar:stararm102` and `devrel:fashionstar:stararm102-gripper`. `alejandro-dev:fashionstar` is already in the registry (one machine uses it); `devrel:fashionstar` is published as a new module and the old one is left untouched, so that machine keeps working until its config is moved to the new triplets. |

## 1. Dependencies

- `go get go.viam.com/rdk@v1.19.0-rc0`, take the `go.viam.com/api` version it requires, `go mod tidy`.
- Fix compile breaks. The arm interface methods are unchanged in shape between v1.8 and v1.19-rc0;
  expect only incidental API drift (helper renames, `Status`/`resource` changes).

## 2. Gripper model `devrel:fashionstar:stararm102-gripper`

Replaces the `stararm102-handle` sensor. `handle.go` is deleted; `gripper.go` takes its place.
API `rdk:component:gripper`.

### Bus access

Unchanged pattern from the handle sensor: the gripper depends on the arm (`arm` attribute,
declared in `Validate`). If the resolved arm is a `*stararm102` in this process it calls
`arm.handleMonitor(ctx)` directly; otherwise it calls the arm's
`DoCommand({"command":"handle"})`. Both return the monitor map containing `angle_deg`. The serial
port has one owner (the arm); the gripper never opens it.

### Config

| Name | Type | Default | Description |
|---|---|---|---|
| `arm` | string | required | The `stararm102` arm whose bus carries the handle servo |
| `closed_deg` | float | `0` | Handle servo angle that reads as 0.0 (closed) |
| `open_deg` | float | `90` | Handle servo angle that reads as 1.0 (open) |

Validation: `arm` non-empty; `open_deg != closed_deg`; both finite. Swapping the two values inverts
the scale, so there is no separate direction flag. Defaults come from the spec sheet's 0..90°
gripper range and must be confirmed on the bench (see Testing); the README says so.

`closed_deg` / `open_deg` both unset means defaults. Use pointer fields (`*float64`) so an explicit
`0` is distinguishable from unset.

### Methods

| Method | Behaviour |
|---|---|
| `PercentOpen` | Read `angle_deg`; return `clamp((angle - closed) / (open - closed), 0, 1)` |
| `Properties` | `{PercentOpenSupported: true}`: reading works. RDK documents the flag as covering both methods; keep `true` so clients that gate reading on it still read, and say so in a one-line code comment. A `false` would only make the server fall back to `Grab`/`Open`, which fail the same way |
| `SetPercentOpen`, `Open`, `Grab` | Return `errGripperReadOnly`: "the Star Arm 102 handle is a passive input and cannot be driven" |
| `Stop` | `nil`, no bus traffic |
| `IsMoving` | `false` |
| `IsHoldingSomething` | `HoldingStatus{IsHoldingSomething: false}` |
| `Kinematics` | 0-DoF static model named after the resource (`referenceframe.NewSimpleModel(name)`); the arm's `tool` frame already sits at the handle pivot |
| `CurrentInputs` | empty slice |
| `GoToInputs` | `nil` (nothing to move) |
| `Geometries` | `nil` |
| `DoCommand` | `get_position` → `{"position_percentage": PercentOpen*100}`; `monitor` → the raw handle monitor map (what the sensor's `Readings` returned); anything else → error naming the two commands |
| `Close` | `nil` |

Status: `{"arm": <name>, "direct_bus_access": bool}` as today.

## 3. Arm fixes (read-only)

On `read_only: true`:

- `Stop` returns `nil` and sends nothing. Today it commands a hold move, after which LD servos set
  the executing bit permanently.
- `IsMoving` returns `false` without reading the bus, so a stale executing bit can never report
  motion.

Nothing else in the arm changes behaviour.

## 4. Cuts

| Remove | Reason |
|---|---|
| `debug_move`, `debug_stop`, `debug_wheel`, `debug_registers` in `docommand.go`, plus `debugMove` and `putU16`/`putI16`/`putU32`/`putI32` | Bring-up tools for motors the LD lacks; `debug_wheel` spins servo 0 when `id` is missing |
| `Bus.SendRaw` | Only used by the debug commands |
| `tools/busscan.py` | Duplicates `cmd/busscan` |
| `PLAN.md` | Bench diary with personal account details; its durable lessons are in the README |
| `errUnimplemented`, `Bus.Move`, `kinematics.Model`, `readState2` (inline its one call) | Dead or one-line wrappers |
| Unused protocol constants: `CmdResetUserData`, `CmdSetDamping`, `CmdQueryAngle`, `CmdSetOriginPoint`, `CmdSetAngle`, `CmdSetAngleByInterval`, `CmdSetAngleMTurn`, and `Addr*` entries no code reads | Dead after the debug cut (verify each with grep before deleting; keep any a test or `cmd/busscan` uses) |
| `meshFS` embed, `Generate`, `stlBounds`, `round3`, `roundVec`, the `URDF` embed in `internal/kinematics` | ~5 MB of STLs compiled into the module binary only to regenerate the JSON |

`Generate` and its helpers move into the existing `cmd/genkinematics/main.go`, which today calls
`kinematics.Generate()` and takes the output path as `os.Args[1]`. Replace that positional
argument with a `-dir` flag (default `internal/kinematics`, so `go run ./cmd/genkinematics` from
the repo root still works): the command reads `stararm102.urdf` and `meshes/*.stl` from it and
writes `stararm102.json` there. `TestGeneratedJSONIsUpToDate` moves into `cmd/genkinematics` and
points at `../../internal/kinematics`. `TestModel` switches from `Model("")` to
`ModelWithLimits("", nil)`. `internal/kinematics` keeps only the
embedded JSON, `ModelWithLimits`, `DoF`, `ModelName`, `LinkNames`, `JointNames`.

## 5. Packaging and docs

- `meta.json`: `module_id` `devrel:fashionstar`; model triplets as above; the sensor entry becomes
  the gripper entry (`rdk:component:gripper`, `README.md#gripper`); add `darwin/arm64` to
  `build.arch`.
- `arm.go`, `gripper.go`: `resource.NewModel("devrel", "fashionstar", ...)`.
- `cmd/module/main.go`: register `gripper.API` / `Stararm102Gripper` instead of the sensor.
- README:
  - Models table and the "Handle sensor" section become "Gripper", documenting config, methods
    and the `get_position` shim.
  - DoCommand table loses the `debug_*` row.
  - New "Teleop" section with a complete LD leader config: arm with `read_only: true`, a `frame`
    block for the arm, the gripper, and a `viam:teleop:leader-follower` service using
    `leader_hold: "none"`, `align_on_start: false`, `leader_gripper` +
    `leader_gripper_read_command: {"command":"get_position"}` +
    `leader_gripper_read_key: "position_percentage"`.
  - One line noting joint-state teleop to a B601 needs a per-joint sign/offset mapping in the
    teleop service (joint2 is 0..180° here, -180..0° on the B601).

## 6. Testing

Automated (no hardware):

- `TestPercentOpen` (table): mid-range value; clamping below closed and above open; inverted
  calibration (`closed_deg > open_deg`). Tests the pure mapping function.
- `TestGripperConfigValidate`: missing `arm`; `open_deg == closed_deg`.
- `TestReadOnlyStopSendsNothing`: build a `stararm102` struct literal directly (not through
  `NewStararm102`, which opens a real port) with `cfg.readOnly = true` and
  `bus = uservo.NewBus(rec, ...)`, where `rec` is a ~10-line write-counting `uservo.Transport`
  defined in the test file; `Stop` returns nil and `rec` saw zero writes; `IsMoving` returns false.
  The read-only guard in `Stop` comes before `opMgr`/`exitManual`, so the literal needs no other
  fields.
- Existing tests keep passing; `GOOS=linux GOARCH=arm64` and `CGO_ENABLED=0 GOOS=darwin
  GOARCH=arm64` builds succeed.

Bench (LD, manual):

1. Fully close and fully open the handle; read `monitor` on the gripper; set `closed_deg` /
   `open_deg` defaults in code and README to the measured values if they differ from 0 / 90.
2. `PercentOpen` tracks the handle 0 → 1.
3. With `viam:teleop:leader-follower` and a follower arm, `start` mirrors the pose and the
   follower gripper follows the handle.

## Out of scope

- Per-joint mapping for joint-state teleop to the B601 (belongs in the teleop service).
- Driving the 102-FL gripper; the 102-HD lock board.
- A discovery service.
- Serving visual meshes from `Get3DModels`.
