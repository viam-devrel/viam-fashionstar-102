package fashionstar

import (
	"context"
	"errors"
	"math"
	"strings"
	"testing"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/testutils/inject"
)

func TestPercentOpen(t *testing.T) {
	for _, c := range []struct {
		name                string
		angle, closed, open float64
		want                float64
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

func TestGripperReadsDirectFromArm(t *testing.T) {
	s := &stararm102{cfg: settings{handleID: -1}} // no handle servo: handleMonitor errors before touching the bus
	g := newHandleGripper(gripperName("g"), s, 0, 90)
	if g.direct != s {
		t.Fatal("gripper on an in-process stararm102 should read the bus directly")
	}
	if _, err := g.PercentOpen(context.Background(), nil); err == nil || !strings.Contains(err.Error(), "handle_servo_id") {
		t.Fatalf("PercentOpen = %v; want the no-handle-servo error from the direct path", err)
	}
}
