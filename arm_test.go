package fashionstar

import (
	"context"
	"errors"
	"testing"
	"time"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"

	"fashionstar/internal/uservo"
)

// countingPort is a uservo.Transport that never answers and counts writes.
type countingPort struct{ writes int }

func (p *countingPort) Read(b []byte) (int, error)  { time.Sleep(time.Millisecond); return 0, nil }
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

func TestReadOnlyRefusesBusWrites(t *testing.T) {
	port := &countingPort{}
	s := &stararm102{
		logger: logging.NewTestLogger(t),
		cfg:    settings{readOnly: true, ids: []byte{0, 1, 2, 3, 4, 5}},
		bus:    uservo.NewBus(port, 10*time.Millisecond),
		opMgr:  operation.NewSingleOperationManager(),
		manual: true, // an LD starts released, so reset_multi_turn's manual-mode check passes
	}
	ctx := context.Background()
	for _, on := range []bool{true, false} {
		if err := s.SetManualMode(ctx, on, 0, nil); !errors.Is(err, errReadOnly) {
			t.Errorf("SetManualMode(%v) = %v; want errReadOnly", on, err)
		}
	}
	for _, c := range []string{"release", "hold", "damping", "reset_multi_turn"} {
		if _, err := s.DoCommand(ctx, map[string]interface{}{"command": c}); !errors.Is(err, errReadOnly) {
			t.Errorf("DoCommand %q = %v; want errReadOnly", c, err)
		}
	}
	if port.writes != 0 {
		t.Fatalf("read-only arm wrote %d frames to the bus", port.writes)
	}
}
