package fashionstar

import (
	"testing"
	"time"
)

func TestConfigValidate(t *testing.T) {
	if _, _, err := (Config{}).Validate("c"); err == nil {
		t.Fatal("empty serial_path accepted")
	}
	deps, _, err := (Config{SerialPath: "/dev/ttyUSB0"}).Validate("c")
	if err != nil {
		t.Fatal(err)
	}
	if len(deps) != 1 || deps[0] != "rdk:service:motion/builtin" {
		t.Fatalf("deps = %v", deps)
	}
	deps, _, _ = (Config{SerialPath: "/dev/ttyUSB0", Motion: "planner"}).Validate("c")
	if deps[0] != "rdk:service:motion/planner" {
		t.Fatalf("custom motion dep = %v", deps)
	}
	bad := []Config{
		{SerialPath: "x", ServoIDs: []int{0, 1, 2}},
		{SerialPath: "x", ServoIDs: []int{0, 1, 2, 3, 4, 4}},
		{SerialPath: "x", ServoIDs: []int{0, 1, 2, 3, 4, 300}},
		{SerialPath: "x", JointDirections: []float64{1, 1, 1, 1, 1, 2}},
		{SerialPath: "x", JointLimitsDeg: [][]float64{{0, 1}, {0, 1}, {0, 1}, {0, 1}, {0, 1}, {1, 0}}},
		{SerialPath: "x", SpeedDegPerSec: 1000},
		{SerialPath: "x", MaxPowerMW: -2},
	}
	for i, c := range bad {
		if _, _, err := c.Validate("c"); err == nil {
			t.Errorf("bad config %d accepted", i)
		}
	}
}

func TestConfigResolveDefaults(t *testing.T) {
	st := (Config{SerialPath: "x"}).resolve()
	if st.baud != 1000000 || st.speed != defaultSpeedDegPerSec || st.power != defaultMaxPowerMW || st.handleID != 6 {
		t.Fatalf("defaults wrong: %+v", st)
	}
	if len(st.ids) != 6 || st.ids[5] != 5 || st.dirs[0] != 1 || st.limits != nil || !st.releaseOnClose || !st.resetMultiTurn || st.holdOnStart {
		t.Fatalf("defaults wrong: %+v", st)
	}
	if st.accel != 200*time.Millisecond || st.timeout != 50*time.Millisecond || st.tol != 1 {
		t.Fatalf("timing defaults wrong: %+v", st)
	}

	h := -1
	f := false
	st = (Config{SerialPath: "x", MaxPowerMW: -1, HandleServoID: &h, ReleaseOnClose: &f, ServoIDs: []int{10, 11, 12, 13, 14, 15},
		JointLimitsDeg: [][]float64{{-1, 1}, {-1, 1}, {-1, 1}, {-1, 1}, {-1, 1}, {-1, 1}}, JointDirections: []float64{-1, 1, 1, 1, 1, 1}}).resolve()
	if st.power != 0 || st.handleID != -1 || st.releaseOnClose || st.ids[0] != 10 || st.dirs[0] != -1 || len(st.limits) != 6 || st.limits[0][1] != 1 {
		t.Fatalf("overrides wrong: %+v", st)
	}
}
