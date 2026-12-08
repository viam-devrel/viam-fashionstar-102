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

// Defaults measured on a 102-LD: the handle reads about 0 squeezed shut and 55 pulled fully open.
const (
	defaultClosedDeg = 0.0
	defaultOpenDeg   = 55.0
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

var _ gripper.Gripper = (*handleGripper)(nil)
