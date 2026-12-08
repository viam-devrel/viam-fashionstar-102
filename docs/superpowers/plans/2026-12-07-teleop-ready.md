# Teleop-ready Star Arm 102 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the Star Arm 102-LD usable as a teleop leader: upgrade to rdk v1.19.0-rc0, replace the handle sensor with a read-only gripper that implements `PercentOpen`, stop read-only arms from touching the bus on `Stop`/`IsMoving`, cut dead code, and publish as `devrel:fashionstar`.

**Architecture:** The arm component owns the serial bus. The new gripper component depends on the arm and reads servo 6 through it (directly when in-process, via the arm's `handle` DoCommand otherwise), maps the angle to 0..1 with a configurable closed/open calibration, and refuses every drive method. Kinematics generation moves out of the runtime package into `cmd/genkinematics` so the module binary stops embedding 5 MB of STLs.

**Tech Stack:** Go 1.26, `go.viam.com/rdk v1.19.0-rc0`, `go.bug.st/serial`.

**Spec:** `docs/superpowers/specs/2026-12-07-teleop-ready-design.md`

**Repo facts the tasks rely on:**
- Package `fashionstar` at the repo root: `arm.go`, `config.go`, `motion.go`, `frame.go`, `docommand.go`, `handle.go`.
- `internal/uservo`: serial protocol (`bus.go`, `protocol.go`); `uservo.Transport` is `io.ReadWriteCloser` + `ResetInputBuffer() error`; `uservo.NewBus(t, timeout)` wraps one.
- `internal/kinematics`: embedded `stararm102.json`, URDF, meshes, generator.
- Work on branch `teleop-ready` (already checked out).
- Run every `go` command from the repo root.

---

### Task 1: Upgrade rdk to v1.19.0-rc0

A dry run on a scratch copy built and passed all tests with no source changes.

**Files:**
- Modify: `go.mod`, `go.sum`

- [ ] **Step 1: Upgrade**

```bash
go get go.viam.com/rdk@v1.19.0-rc0 && go mod tidy
```

- [ ] **Step 2: Verify**

```bash
grep -E "go.viam.com/(rdk|api) " go.mod
go build ./... && go vet ./... && go test ./...
```

Expected: `go.viam.com/rdk v1.19.0-rc0`, `go.viam.com/api v0.1.611`; build and vet clean; all tests pass. If anything fails to compile, fix the call site to the v1.19 API (sources are in `$(go env GOMODCACHE)/go.viam.com/rdk@v1.19.0-rc0`) and note the change in the commit message.

- [ ] **Step 3: Commit**

```bash
git add go.mod go.sum
git commit -m "Upgrade rdk to v1.19.0-rc0 for gripper percent-open API"
```

---

### Task 2: Rename namespace to devrel

**Files:**
- Modify: `arm.go:26`, `handle.go:16`, `meta.json`, `README.md`, `.viam-gen-info`

- [ ] **Step 1: Find every occurrence**

```bash
grep -rn "alejandro-dev" --exclude-dir=.git --exclude-dir=docs .
```

- [ ] **Step 2: Replace**

In each hit, replace `alejandro-dev` with `devrel` (model triplets become `devrel:fashionstar:...`, module id `devrel:fashionstar`). `PLAN.md` is deleted in Task 6; skip it. In `.viam-gen-info`, change only the namespace field.

- [ ] **Step 3: Verify**

```bash
grep -rn "alejandro-dev" --exclude-dir=.git --exclude-dir=docs . | grep -v PLAN.md
go build ./... && go test ./...
```

Expected: no matches; build and tests pass.

- [ ] **Step 4: Commit**

```bash
git add -A
git commit -m "Publish under the devrel namespace

alejandro-dev:fashionstar stays in the registry for the one machine using it."
```

---

### Task 3: Read-only arm never touches the bus on Stop / IsMoving

On the 102-LD, any motion command (including the hold move `Stop` sends) makes the servos latch their "executing" status bit, so `IsMoving` reports true forever.

**Files:**
- Create: `arm_test.go`
- Modify: `motion.go` (`Stop` at ~line 449, `IsMoving` at ~line 459)

- [ ] **Step 1: Write the failing test**

Create `arm_test.go`:

```go
package fashionstar

import (
	"context"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"

	"fashionstar/internal/uservo"
)

// countingPort is a uservo.Transport that never answers and counts writes.
type countingPort struct{ writes int }

func (p *countingPort) Read(b []byte) (int, error) { time.Sleep(time.Millisecond); return 0, nil }
func (p *countingPort) Write(b []byte) (int, error) { p.writes++; return len(b), nil }
func (p *countingPort) Close() error                { return nil }
func (p *countingPort) ResetInputBuffer() error     { return nil }

func TestReadOnlyStopSendsNothing(t *testing.T) {
	port := &countingPort{}
	s := &stararm102{
		logger: logging.NewTestLogger(t),
		cfg:    settings{readOnly: true, ids: []byte{0, 1, 2, 3, 4, 5}},
		bus:    uservo.NewBus(port, 10*time.Millisecond),
		opMgr:  operation.NewSingleOperationManager(),
	}
	ctx := context.Background()
	if err := s.Stop(ctx, nil); err != nil {
		t.Fatalf("Stop: %v", err)
	}
	moving, err := s.IsMoving(ctx)
	if err != nil || moving {
		t.Fatalf("IsMoving = %v, %v; want false, nil", moving, err)
	}
	if port.writes != 0 {
		t.Fatalf("read-only arm wrote %d frames to the bus", port.writes)
	}
}
```

- [ ] **Step 2: Run it and confirm it fails**

```bash
go test -run TestReadOnlyStopSendsNothing .
```

Expected: FAIL. `Stop` returns a "read before hold" timeout error, or the write count is non-zero.

- [ ] **Step 3: Implement**

In `motion.go`, make these the first lines of `Stop`:

```go
func (s *stararm102) Stop(ctx context.Context, extra map[string]interface{}) error {
	if s.cfg.readOnly {
		return nil // LD servos latch "executing" after any command; nothing to stop
	}
	s.opMgr.CancelRunning(ctx)
	// ...rest unchanged
```

And the first lines of `IsMoving`:

```go
func (s *stararm102) IsMoving(ctx context.Context) (bool, error) {
	if s.cfg.readOnly {
		return false, nil // a read-only arm never moves itself; its executing bit can be stale
	}
	// ...rest unchanged
```

- [ ] **Step 4: Run tests**

```bash
go test ./...
```

Expected: all pass.

- [ ] **Step 5: Commit**

```bash
git add arm_test.go motion.go
git commit -m "Read-only arm: Stop and IsMoving never touch the bus"
```

---

### Task 4: Gripper model with PercentOpen (replaces the handle sensor)

**Files:**
- Create: `gripper.go`, `gripper_test.go`
- Delete: `handle.go`
- Modify: `cmd/module/main.go`

- [ ] **Step 1: Write the failing tests**

Create `gripper_test.go`:

```go
package fashionstar

import (
	"context"
	"errors"
	"math"
	"testing"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/testutils/inject"
)

func TestPercentOpen(t *testing.T) {
	for _, c := range []struct {
		name                 string
		angle, closed, open  float64
		want                 float64
	}{
		{"mid", 45, 0, 90, 0.5},
		{"at closed", 0, 0, 90, 0},
		{"below closed clamps", -10, 0, 90, 0},
		{"above open clamps", 100, 0, 90, 1},
		{"inverted mid", 30, 90, 0, 2.0 / 3},
		{"inverted past closed clamps", 95, 90, 0, 0},
	} {
		if got := percentOpen(c.angle, c.closed, c.open); math.Abs(got-c.want) > 1e-9 {
			t.Errorf("%s: percentOpen(%v, %v, %v) = %v, want %v", c.name, c.angle, c.closed, c.open, got, c.want)
		}
	}
}

func TestGripperConfigValidate(t *testing.T) {
	if _, _, err := (&GripperConfig{}).Validate("g"); err == nil {
		t.Error("missing arm: want error")
	}
	same := 10.0
	if _, _, err := (&GripperConfig{Arm: "a", ClosedDeg: &same, OpenDeg: &same}).Validate("g"); err == nil {
		t.Error("open_deg == closed_deg: want error")
	}
	deps, _, err := (&GripperConfig{Arm: "a"}).Validate("g")
	if err != nil || len(deps) != 1 || deps[0] != arm.Named("a").String() {
		t.Errorf("Validate = %v, %v; want [%s], nil", deps, err, arm.Named("a"))
	}
}

func TestGripperReadsThroughArm(t *testing.T) {
	a := inject.NewArm("arm")
	a.DoFunc = func(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
		if cmd["command"] != "handle" {
			return nil, errors.New("unexpected command")
		}
		return map[string]interface{}{"angle_deg": 45.0}, nil
	}
	g := newHandleGripper(gripperName("g"), a, 0, 90)
	ctx := context.Background()

	pct, err := g.PercentOpen(ctx, nil)
	if err != nil || math.Abs(pct-0.5) > 1e-9 {
		t.Fatalf("PercentOpen = %v, %v; want 0.5", pct, err)
	}
	out, err := g.DoCommand(ctx, map[string]interface{}{"command": "get_position"})
	if err != nil || out["position_percentage"] != 50.0 {
		t.Fatalf("get_position = %v, %v; want position_percentage 50", out, err)
	}
	if err := g.SetPercentOpen(ctx, 0.5, nil); !errors.Is(err, errGripperReadOnly) {
		t.Fatalf("SetPercentOpen = %v; want errGripperReadOnly", err)
	}
	props, err := g.Properties(ctx, nil)
	if err != nil || !props.PercentOpenSupported {
		t.Fatalf("Properties = %+v, %v; want PercentOpenSupported", props, err)
	}
}
```

- [ ] **Step 2: Run them and confirm they fail**

```bash
go test -run 'TestPercentOpen|TestGripper' .
```

Expected: FAIL to compile (`percentOpen`, `GripperConfig`, `newHandleGripper`, `gripperName`, `errGripperReadOnly` undefined).

- [ ] **Step 3: Implement `gripper.go`**

```go
package fashionstar

import (
	"context"
	"errors"
	"fmt"
	"math"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

// Stararm102Gripper exposes the handle (LD) / gripper (FL) servo as a read-only gripper whose
// PercentOpen tracks the handle.
var Stararm102Gripper = resource.NewModel("devrel", "fashionstar", "stararm102-gripper")

var errGripperReadOnly = errors.New("the Star Arm 102 handle is a passive input and cannot be driven")

// Defaults from the spec sheet's 0..90 degree gripper range; confirm on the bench.
const (
	defaultClosedDeg = 0.0
	defaultOpenDeg   = 90.0
)

func init() {
	resource.RegisterComponent(gripper.API, Stararm102Gripper,
		resource.Registration[gripper.Gripper, *GripperConfig]{Constructor: newGripper})
}

// GripperConfig names the stararm102 arm whose bus the handle servo is on, and the handle
// angles that read as fully closed and fully open. Swap them to invert the scale.
type GripperConfig struct {
	Arm       string   `json:"arm"`
	ClosedDeg *float64 `json:"closed_deg,omitempty"`
	OpenDeg   *float64 `json:"open_deg,omitempty"`
}

func (cfg *GripperConfig) calibration() (closed, open float64) {
	closed, open = defaultClosedDeg, defaultOpenDeg
	if cfg.ClosedDeg != nil {
		closed = *cfg.ClosedDeg
	}
	if cfg.OpenDeg != nil {
		open = *cfg.OpenDeg
	}
	return closed, open
}

// Validate declares the arm as a required dependency. JSON cannot carry NaN or Inf, so the
// calibration only needs open != closed.
func (cfg *GripperConfig) Validate(path string) ([]string, []string, error) {
	if cfg.Arm == "" {
		return nil, nil, fmt.Errorf("%s: \"arm\" (the stararm102 arm component name) is required", path)
	}
	if closed, open := cfg.calibration(); closed == open {
		return nil, nil, fmt.Errorf("%s: open_deg and closed_deg must differ", path)
	}
	return []string{arm.Named(cfg.Arm).String()}, nil, nil
}

// percentOpen maps a handle angle onto 0 (closed) .. 1 (open), clamped.
func percentOpen(angle, closed, open float64) float64 {
	return math.Max(0, math.Min(1, (angle-closed)/(open-closed)))
}

type handleGripper struct {
	resource.AlwaysRebuild
	name         resource.Name
	arm          arm.Arm
	direct       *stararm102 // set when the arm lives in this module process
	closed, open float64
	model        referenceframe.Model
}

func gripperName(name string) resource.Name { return gripper.Named(name) }

func newHandleGripper(name resource.Name, a arm.Arm, closed, open float64) *handleGripper {
	g := &handleGripper{name: name, arm: a, closed: closed, open: open,
		model: referenceframe.NewSimpleModel(name.ShortName())}
	g.direct, _ = a.(*stararm102)
	return g
}

func newGripper(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, _ logging.Logger) (gripper.Gripper, error) {
	conf, err := resource.NativeConfig[*GripperConfig](rawConf)
	if err != nil {
		return nil, err
	}
	a, err := arm.FromProvider(deps, conf.Arm)
	if err != nil {
		return nil, err
	}
	closed, open := conf.calibration()
	return newHandleGripper(rawConf.ResourceName(), a, closed, open), nil
}

func (g *handleGripper) Name() resource.Name { return g.name }

// monitor reads the handle servo's monitor map (including angle_deg) through the arm.
func (g *handleGripper) monitor(ctx context.Context) (map[string]interface{}, error) {
	if g.direct != nil {
		return g.direct.handleMonitor(ctx)
	}
	return g.arm.DoCommand(ctx, map[string]interface{}{"command": "handle"})
}

func (g *handleGripper) PercentOpen(ctx context.Context, extra map[string]interface{}) (float64, error) {
	m, err := g.monitor(ctx)
	if err != nil {
		return 0, err
	}
	angle, ok := m["angle_deg"].(float64)
	if !ok {
		return 0, fmt.Errorf("handle reading has no angle_deg: %v", m)
	}
	return percentOpen(angle, g.closed, g.open), nil
}

// Properties reports percent-open support because reading works. RDK documents the flag as
// covering SetPercentOpen too; with false the server would fall back to Grab/Open, which fail
// the same way, while clients that gate reading on the flag would stop reading.
func (g *handleGripper) Properties(ctx context.Context, extra map[string]interface{}) (gripper.Properties, error) {
	return gripper.Properties{PercentOpenSupported: true}, nil
}

func (g *handleGripper) SetPercentOpen(ctx context.Context, percentOpen float64, extra map[string]interface{}) error {
	return errGripperReadOnly
}

func (g *handleGripper) Open(ctx context.Context, extra map[string]interface{}) error {
	return errGripperReadOnly
}

func (g *handleGripper) Grab(ctx context.Context, extra map[string]interface{}) (bool, error) {
	return false, errGripperReadOnly
}

func (g *handleGripper) IsHoldingSomething(ctx context.Context, extra map[string]interface{}) (gripper.HoldingStatus, error) {
	return gripper.HoldingStatus{}, nil
}

func (g *handleGripper) Stop(ctx context.Context, extra map[string]interface{}) error { return nil }

func (g *handleGripper) IsMoving(ctx context.Context) (bool, error) { return false, nil }

// Kinematics is a 0-DoF frame: the arm's "tool" frame already sits at the handle pivot.
func (g *handleGripper) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	return g.model, nil
}

func (g *handleGripper) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return []referenceframe.Input{}, nil
}

func (g *handleGripper) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return nil
}

func (g *handleGripper) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	return nil, nil
}

// DoCommand: "get_position" is the 0-100 contract today's teleop services read (remove once they
// call PercentOpen); "monitor" returns the raw handle servo data.
func (g *handleGripper) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	switch cmd["command"] {
	case "get_position":
		pct, err := g.PercentOpen(ctx, nil)
		if err != nil {
			return nil, err
		}
		return map[string]interface{}{"position_percentage": pct * 100}, nil
	case "monitor":
		return g.monitor(ctx)
	default:
		return nil, fmt.Errorf("unknown command %v; supported: get_position, monitor", cmd["command"])
	}
}

func (g *handleGripper) Status(ctx context.Context) (map[string]interface{}, error) {
	return map[string]interface{}{"arm": g.arm.Name().Name, "direct_bus_access": g.direct != nil}, nil
}

func (g *handleGripper) Close(ctx context.Context) error { return nil }
```

- [ ] **Step 4: Delete the sensor and register the gripper**

```bash
git rm handle.go
```

Replace `cmd/module/main.go` with:

```go
package main

import (
	"fashionstar"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"
)

func main() {
	module.ModularMain(
		resource.APIModel{API: arm.API, Model: fashionstar.Stararm102},
		resource.APIModel{API: gripper.API, Model: fashionstar.Stararm102Gripper},
	)
}
```

Add a compile-time interface check at the bottom of `gripper.go`:

```go
var _ gripper.Gripper = (*handleGripper)(nil)
```

- [ ] **Step 5: Run tests**

```bash
go build ./... && go vet ./... && go test ./...
```

Expected: all pass, including the three new tests.

- [ ] **Step 6: Commit**

```bash
git add -A
git commit -m "Replace the handle sensor with a read-only gripper implementing PercentOpen

DoCommand get_position returns position_percentage for today's teleop services."
```

---

### Task 5: Cut the bench debug commands

**Files:**
- Modify: `docommand.go`, `internal/uservo/bus.go`

- [ ] **Step 1: Delete from `docommand.go`**

- The four `case` blocks `"debug_move"`, `"debug_stop"`, `"debug_wheel"`, `"debug_registers"` (currently lines ~124-196).
- The two doc-comment lines for `debug_move` at the top of `DoCommand` (lines ~27-28).
- `func (s *stararm102) debugMove(...)` and `putU16`, `putI16`, `putU32`, `putI32` (lines ~241-341).
- The now-unused `"time"` import.

- [ ] **Step 2: Delete `Bus.SendRaw` from `internal/uservo/bus.go`** (lines ~135-154).

- [ ] **Step 3: Verify**

```bash
grep -rn "debug_\|SendRaw\|putU16" --include='*.go' .
go build ./... && go vet ./... && go test ./...
```

Expected: no matches; build, vet and tests pass.

- [ ] **Step 4: Commit**

```bash
git add -A
git commit -m "Remove bench debug DoCommands and Bus.SendRaw"
```

---

### Task 6: Remove dead code and stale files

**Files:**
- Delete: `tools/busscan.py`, `PLAN.md`
- Modify: `arm.go`, `motion.go`, `internal/uservo/bus.go`, `internal/uservo/protocol.go`, `internal/kinematics/model.go`, `internal/kinematics/model_test.go`

- [ ] **Step 1: Delete files**

```bash
git rm tools/busscan.py PLAN.md
```

- [ ] **Step 2: Delete dead identifiers**

- `arm.go`: `var errUnimplemented = ...`.
- `motion.go`: `readState2`. Its one caller in `waitSettled` becomes:
  ```go
  _, start, err := s.readState(ctx)
  ```
- `internal/uservo/bus.go`: `Bus.Move`, `Bus.QueryAngleMTurn`, `Bus.WriteData`.
- `internal/kinematics/model.go`: `func Model`.
- `internal/kinematics/model_test.go`: in `TestModel`, `Model("")` → `ModelWithLimits("", nil)`.
- `internal/uservo/protocol.go` constants: `CmdResetUserData`, `CmdSetAngle`, `CmdSetDamping`, `CmdQueryAngle`, `CmdSetAngleByInterval`, `CmdSetAngleMTurn`, `CmdQueryAngleMTurn`, `CmdWriteData`, `CmdSetOriginPoint`, `AddrVoltage`, `AddrCurrent`, `AddrPower`, `AddrTemperature`, `AddrStatus`, `AddrRespondAfterCmd`, `AddrServoID`. Keep `AddrBaudCode`, `AddrPowerOnTorque`, `AddrAngleLimitSwitch`, `AddrAngleLimitA`, `AddrAngleLimitB` (used by `cmd/busscan`).

Before deleting each constant or method, confirm it is unused:

```bash
grep -rn "<Identifier>" --include='*.go' . | grep -v "^./internal/uservo/protocol.go:.*= 0x\|byte = "
```

If a test or `cmd/busscan` uses it, keep it.

- [ ] **Step 3: Verify**

```bash
go build ./... && go vet ./... && go test ./...
```

Expected: all pass.

- [ ] **Step 4: Commit**

```bash
git add -A
git commit -m "Remove dead code, PLAN.md and the duplicate Python bus scanner"
```

---

### Task 7: Move kinematics generation into cmd/genkinematics

The STL meshes stay on disk under `internal/kinematics/meshes/`, but stop being compiled into the module binary.

**Files:**
- Modify: `cmd/genkinematics/main.go`, `internal/kinematics/model.go`, `internal/kinematics/model_test.go`
- Create: `cmd/genkinematics/main_test.go`

- [ ] **Step 1: Move the up-to-date test (it will fail to compile)**

Delete `TestGeneratedJSONIsUpToDate` from `internal/kinematics/model_test.go` (and its now-unused `bytes` import). Create `cmd/genkinematics/main_test.go`:

```go
package main

import (
	"bytes"
	"testing"

	"fashionstar/internal/kinematics"
)

func TestGeneratedJSONIsUpToDate(t *testing.T) {
	got, err := generate("../../internal/kinematics")
	if err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(bytes.TrimSpace(got), bytes.TrimSpace(kinematics.JSON)) {
		t.Fatal("stararm102.json is stale; run `go run ./cmd/genkinematics`")
	}
}
```

```bash
go test ./cmd/genkinematics/
```

Expected: FAIL, `undefined: generate`.

- [ ] **Step 2: Replace `cmd/genkinematics/main.go`**

```go
// Command genkinematics regenerates stararm102.json from stararm102.urdf and the STL meshes in
// -dir. Run it (go run ./cmd/genkinematics) after editing the URDF.
package main

import (
	"bytes"
	"encoding/binary"
	"encoding/json"
	"flag"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"sort"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"

	"fashionstar/internal/kinematics"
)

func main() {
	dir := flag.String("dir", "internal/kinematics", "directory holding stararm102.urdf and meshes/")
	flag.Parse()
	b, err := generate(*dir)
	if err != nil {
		fmt.Fprintln(os.Stderr, "generate:", err)
		os.Exit(1)
	}
	out := filepath.Join(*dir, "stararm102.json")
	if err := os.WriteFile(out, b, 0o644); err != nil {
		fmt.Fprintln(os.Stderr, "write:", err)
		os.Exit(1)
	}
	fmt.Printf("wrote %s (%d bytes)\n", out, len(b))
}
```

Then move `Generate` from `internal/kinematics/model.go` into this file as `generate(dir string)`, with these changes:
- Read the URDF with `os.ReadFile(filepath.Join(dir, "stararm102.urdf"))` instead of the `URDF` embed, and pass `kinematics.ModelName` to `UnmarshalModelXML`.
- Read each mesh with `os.ReadFile(filepath.Join(dir, "meshes", cfg.Links[i].ID+".stl"))` instead of `meshFS.ReadFile`. Keep the `continue` on error: frames without a mesh get no geometry.

Move `stlBounds`, `round3` and `roundVec` over unchanged.

- [ ] **Step 3: Trim `internal/kinematics/model.go`**

Delete `URDF`, `meshFS`, `Generate`, `stlBounds`, `round3`, `roundVec`. Change the `"embed"` import to `_ "embed"`. Drop the now-unused imports (`bytes`, `encoding/binary`, `math`, `sort`, `r3`, `spatialmath`). Update the package comment: the JSON is generated by `cmd/genkinematics` from the URDF and meshes in this directory.

- [ ] **Step 4: Verify**

```bash
go build ./... && go vet ./... && go test ./...
go run ./cmd/genkinematics && git diff --exit-code internal/kinematics/stararm102.json
go build -o bin/fashionstar ./cmd/module && ls -la bin/fashionstar
```

Expected: tests pass, including the moved one. Regenerating leaves `stararm102.json` byte-identical. The binary is about 5 MB smaller than a build of the previous commit.

- [ ] **Step 5: Commit**

```bash
git add -A
git commit -m "Move kinematics generation into cmd/genkinematics; stop embedding STLs in the module"
```

---

### Task 8: meta.json and README

**Files:**
- Modify: `meta.json`, `README.md`, `DEVELOPER_GUIDE.md` (only if it mentions the handle sensor or debug commands)

- [ ] **Step 1: meta.json**

```json
{
  "$schema": "https://dl.viam.dev/module.schema.json",
  "module_id": "devrel:fashionstar",
  "visibility": "public",
  "url": "https://github.com/viam-devrel/viam-fashionstar-102",
  "description": "Fashion Star Star Arm 102 (6-DoF UART bus-servo arm): arm component plus a read-only gripper for the handle servo, ready to lead Viam teleop",
  "applications": null,
  "markdown_link": "README.md",
  "entrypoint": "bin/fashionstar",
  "first_run": "",
  "build": {
    "build": "make module.tar.gz",
    "setup": "make setup",
    "path": "module.tar.gz",
    "arch": ["linux/amd64", "linux/arm64", "darwin/arm64"]
  },
  "models": [
    {
      "api": "rdk:component:arm",
      "model": "devrel:fashionstar:stararm102",
      "short_description": "Star Arm 102 arm over the UC-01 serial adapter",
      "markdown_link": "README.md#arm"
    },
    {
      "api": "rdk:component:gripper",
      "model": "devrel:fashionstar:stararm102-gripper",
      "short_description": "Read-only gripper for the handle servo; PercentOpen tracks the handle",
      "markdown_link": "README.md#gripper"
    }
  ]
}
```

- [ ] **Step 2: README edits**

1. Models table: replace the `stararm102-handle` sensor row with
   `| devrel:fashionstar:stararm102-gripper | rdk:component:gripper | The handle servo as a read-only gripper: PercentOpen tracks the handle, plus raw monitor data |`.
2. DoCommand section: delete the "Bench diagnostics..." paragraph about `debug_move`/`debug_stop`/`debug_wheel`/`debug_registers`.
3. Replace the whole `## Handle sensor` section with:

````markdown
## Gripper

```json
{
  "arm": "arm",
  "closed_deg": 0,
  "open_deg": 90
}
```

| Name | Type | Default | Description |
|---|---|---|---|
| `arm` | string | required | The `stararm102` arm whose bus carries the handle servo |
| `closed_deg` | float | `0` | Handle angle that reads as fully closed (0.0) |
| `open_deg` | float | `90` | Handle angle that reads as fully open (1.0). Swap with `closed_deg` to invert |

The defaults come from the spec sheet. Measure yours: squeeze the handle shut, run `{"command": "monitor"}` and note `angle_deg`, then do the same fully open.

`PercentOpen` returns the handle's opening from 0.0 to 1.0, clamped. The handle is a passive input, so `SetPercentOpen`, `Open` and `Grab` return an error. `Stop` does nothing and `IsMoving` is always false.

DoCommand:

| Command | Effect |
|---|---|
| `{"command": "get_position"}` | `{"position_percentage": 0-100}`, the leader-gripper contract the teleop services read today |
| `{"command": "monitor"}` | The handle servo's angle, voltage, current, power, temperature and status |

When the gripper runs in the same module process as the arm, it reads the bus directly. Otherwise it goes through the arm's `{"command": "handle"}`.
````

4. Add a `## Teleop` section before `## Variants`:

````markdown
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
````

5. Variants table, 102-FL row: replace "A gripper component is planned" with "The gripper model reads it but does not drive it yet".
6. Opening paragraph: "use it for joint reads, the handle, and as a frame-system source" → "use it as a teleop leader, a joint and handle source, and a frame-system source".

- [ ] **Step 3: DEVELOPER_GUIDE.md**

```bash
grep -n "handle\|debug_\|busscan.py\|PLAN.md\|alejandro" DEVELOPER_GUIDE.md
```

Update or delete each hit to match the changes above.

- [ ] **Step 4: Verify**

```bash
python3 -m json.tool meta.json >/dev/null && echo meta ok
grep -n "stararm102-handle\|debug_\|alejandro-dev" README.md DEVELOPER_GUIDE.md meta.json
```

Expected: `meta ok`; no grep matches.

- [ ] **Step 5: Commit**

```bash
git add -A
git commit -m "Docs: gripper model, teleop example, darwin/arm64 build"
```

---

### Task 9: Final verification

- [ ] **Step 1: Full check and cross builds**

```bash
gofmt -l . ; go vet ./... && go test ./...
GOOS=linux GOARCH=arm64 go build -o /dev/null ./cmd/module && echo linux-arm64 ok
CGO_ENABLED=0 GOOS=darwin GOARCH=arm64 go build -o /dev/null ./cmd/module && echo darwin-arm64 ok
```

Expected: `gofmt -l` prints nothing; tests pass; both builds print `ok`.

- [ ] **Step 2: Bench checklist (manual, on the LD; record results in the PR description)**

1. `viam module reload-local --part-id <part-id>` with the Teleop config above (minus the service if no follower is attached).
2. Arm `Stop` from the app returns OK, and `IsMoving` stays false afterwards.
3. Gripper `monitor` with the handle squeezed shut, then fully open: record both `angle_deg` values. If they differ from 0 / 90, update `defaultClosedDeg` / `defaultOpenDeg` in `gripper.go` and the README defaults in a follow-up commit.
4. `PercentOpen` moves 0 → 1 as the handle opens.
5. With a follower attached: teleop `start` mirrors the pose, and the follower gripper follows the handle.

- [ ] **Step 3: Release gate (not part of this branch)**

Don't tag a registry release until `go.viam.com/rdk v1.19.0` final ships. Then run `go get go.viam.com/rdk@v1.19.0 && go mod tidy && go test ./...` and tag `v0.1.0`. If a release is needed sooner, tag `v0.1.0-rc1`.
