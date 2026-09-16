package fashionstar

import (
	"context"
	"errors"
	"fmt"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/sensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
)

// Stararm102Handle is a sensor model exposing the handle (LD) or gripper (FL) servo that shares
// the arm's bus: its angle, voltage, current, temperature and status.
var Stararm102Handle = resource.NewModel("alejandro-dev", "fashionstar", "stararm102-handle")

func init() {
	resource.RegisterComponent(sensor.API, Stararm102Handle,
		resource.Registration[sensor.Sensor, *HandleConfig]{
			Constructor: newHandle,
		},
	)
}

// HandleConfig names the stararm102 arm whose bus the handle servo is on.
type HandleConfig struct {
	Arm string `json:"arm"`
}

// Validate declares the arm as a required dependency.
func (cfg *HandleConfig) Validate(path string) ([]string, []string, error) {
	if cfg.Arm == "" {
		return nil, nil, fmt.Errorf("%s: \"arm\" (the stararm102 arm component name) is required", path)
	}
	return []string{arm.Named(cfg.Arm).String()}, nil, nil
}

type handleSensor struct {
	resource.AlwaysRebuild
	name   resource.Name
	logger logging.Logger
	arm    arm.Arm
	direct *stararm102 // set when the arm lives in this module process
}

func newHandle(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (sensor.Sensor, error) {
	conf, err := resource.NativeConfig[*HandleConfig](rawConf)
	if err != nil {
		return nil, err
	}
	a, err := arm.FromProvider(deps, conf.Arm)
	if err != nil {
		return nil, err
	}
	h := &handleSensor{name: rawConf.ResourceName(), logger: logger, arm: a}
	if direct, ok := a.(*stararm102); ok {
		h.direct = direct
	}
	return h, nil
}

func (h *handleSensor) Name() resource.Name { return h.name }

// Readings returns the handle servo's monitor data.
func (h *handleSensor) Readings(ctx context.Context, extra map[string]interface{}) (map[string]interface{}, error) {
	if h.direct != nil {
		return h.direct.handleMonitor(ctx)
	}
	return h.arm.DoCommand(ctx, map[string]interface{}{"command": "handle"})
}

func (h *handleSensor) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	return nil, errors.New("the handle sensor has no commands; use the arm's DoCommand")
}

func (h *handleSensor) Close(ctx context.Context) error { return nil }

func (h *handleSensor) Status(ctx context.Context) (map[string]interface{}, error) {
	return map[string]interface{}{"arm": h.arm.Name().Name, "direct_bus_access": h.direct != nil}, nil
}
