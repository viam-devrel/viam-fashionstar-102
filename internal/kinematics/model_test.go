package kinematics

import (
	"bytes"
	"math"
	"testing"

	"go.viam.com/rdk/referenceframe"
)

func TestGeneratedJSONIsUpToDate(t *testing.T) {
	got, err := Generate()
	if err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(bytes.TrimSpace(got), bytes.TrimSpace(JSON)) {
		t.Fatal("stararm102.json is stale; run `go run ./cmd/genkinematics`")
	}
}

func TestModel(t *testing.T) {
	m, err := ModelWithLimits("", nil)
	if err != nil {
		t.Fatal(err)
	}
	limits := m.DoF()
	if len(limits) != DoF {
		t.Fatalf("DoF = %d, want %d", len(limits), DoF)
	}
	// joint1 in the URDF is +-2.27 rad.
	if math.Abs(limits[0].Min+2.27) > 1e-3 || math.Abs(limits[0].Max-2.27) > 1e-3 {
		t.Fatalf("joint1 limits = %+v, want +-2.27 rad", limits[0])
	}
	// joint3 is asymmetric (-3.14, 0) in the URDF; make sure order is preserved. The zero edges of
	// joints 2 and 3 are served with a margin, since a resting arm reads a little past them.
	margin := zeroEdgeMarginDeg * math.Pi / 180
	if math.Abs(limits[2].Max-margin) > 1e-6 || limits[2].Min > -3.1 {
		t.Fatalf("joint3 limits = %+v, want (-3.14, +%v deg)", limits[2], zeroEdgeMarginDeg)
	}
	if math.Abs(limits[1].Min+margin) > 1e-6 || limits[1].Max < 3.1 {
		t.Fatalf("joint2 limits = %+v, want (-%v deg, 3.14)", limits[1], zeroEdgeMarginDeg)
	}

	zero := make([]referenceframe.Input, DoF)
	pose, err := m.Transform(zero)
	if err != nil {
		t.Fatal(err)
	}
	p := pose.Point()
	if p.Z <= 0 || p.Norm() > 500 || p.Norm() < 100 {
		t.Fatalf("implausible tool position at zero pose: %+v (mm)", p)
	}

	names := map[string]bool{}
	for _, l := range m.ModelConfig().Links {
		names[l.ID] = true
	}
	for _, want := range LinkNames {
		if !names[want] {
			t.Errorf("model is missing link %q", want)
		}
	}
	if got := len(m.ModelConfig().Joints); got != DoF {
		t.Fatalf("model has %d joints, want %d", got, DoF)
	}
	for i, j := range m.ModelConfig().Joints {
		if j.ID != JointNames[i] {
			t.Errorf("joint %d is %q, want %q", i, j.ID, JointNames[i])
		}
	}
	for _, l := range m.ModelConfig().Links {
		for _, want := range LinkNames {
			if l.ID == want && l.Geometry == nil {
				t.Errorf("link %q has no collision geometry", want)
			}
		}
	}
}

func TestModelWithLimits(t *testing.T) {
	lim := [][2]float64{{-110, 110}, {0, 180}, {-180, 0}, {-90, 90}, {-65, 65}, {-150, 150}}
	m, err := ModelWithLimits("", lim)
	if err != nil {
		t.Fatal(err)
	}
	got := m.DoF()
	if math.Abs(got[0].Max-110*math.Pi/180) > 1e-6 || math.Abs(got[4].Min+65*math.Pi/180) > 1e-6 {
		t.Fatalf("limits not applied: %+v", got)
	}
	if got[1].Min != 0 || got[2].Max != 0 {
		t.Fatalf("configured zero edges must be served as given, got %+v %+v", got[1], got[2])
	}
	if _, err := ModelWithLimits("", lim[:3]); err == nil {
		t.Fatal("expected error for wrong limit count")
	}
}
