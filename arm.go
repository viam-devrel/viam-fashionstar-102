// Package fashionstar is a Viam module for the Fashion Star Star Arm 102, a 6-DoF arm whose
// servos sit on one UART bus behind a UC-01 USB adapter.
package fashionstar

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"
	"sync/atomic"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/motion"

	"fashionstar/internal/kinematics"
	"fashionstar/internal/uservo"
)

// Stararm102 is the arm model.
var Stararm102 = resource.NewModel("alejandro-dev", "fashionstar", "stararm102")

var errUnimplemented = errors.New("unimplemented")

func init() {
	resource.RegisterComponent(arm.API, Stararm102,
		resource.Registration[arm.Arm, Config]{
			Constructor: newStararm102,
		},
	)
}

type stararm102 struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	cfg    settings

	bus    *uservo.Bus
	model  referenceframe.Model
	limits []referenceframe.Limit // radians, per joint
	motion motion.Service

	opMgr    *operation.SingleOperationManager
	moveMu   sync.Mutex // serializes bus-level motion so two moves never interleave
	isMoving atomic.Bool

	mu          sync.Mutex // guards manual, manualTimer, lastMon
	manual      bool       // servos released (hand-guidable)
	manualTimer *time.Timer
	lastMon     []uservo.Monitor

	cancelCtx  context.Context
	cancelFunc func()
}

func newStararm102(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (arm.Arm, error) {
	conf, err := resource.NativeConfig[Config](rawConf)
	if err != nil {
		return nil, err
	}
	return NewStararm102(ctx, deps, rawConf.ResourceName(), conf, logger)
}

// NewStararm102 opens the bus, verifies every joint servo answers, builds the kinematic model
// and resolves the motion service.
func NewStararm102(ctx context.Context, deps resource.Dependencies, name resource.Name, conf Config, logger logging.Logger) (arm.Arm, error) {
	st := conf.resolve()

	model, err := kinematics.ModelWithLimits(name.Name, st.limits)
	if err != nil {
		return nil, fmt.Errorf("kinematic model: %w", err)
	}

	ms, err := motion.FromProvider(deps, st.motion)
	if err != nil {
		return nil, fmt.Errorf("motion service %q: %w", st.motion, err)
	}

	bus, err := uservo.Open(conf.SerialPath, st.baud, st.timeout)
	if err != nil {
		return nil, err
	}

	cancelCtx, cancelFunc := context.WithCancel(context.Background())
	s := &stararm102{
		name:       name,
		logger:     logger,
		cfg:        st,
		bus:        bus,
		model:      model,
		limits:     model.DoF(),
		motion:     ms,
		opMgr:      operation.NewSingleOperationManager(),
		manual:     true, // released until told otherwise
		cancelCtx:  cancelCtx,
		cancelFunc: cancelFunc,
	}

	if err := s.initServos(ctx); err != nil {
		cancelFunc()
		bus.Close()
		return nil, err
	}
	return s, nil
}

func (s *stararm102) Name() resource.Name { return s.name }

// initServos pings the joints (with retries), logs their state, optionally re-bases
// multi-turn angles, and applies the hold_on_start policy.
func (s *stararm102) initServos(ctx context.Context) error {
	var missing []byte
	for attempt := 1; attempt <= 3; attempt++ {
		missing = missing[:0]
		for _, id := range s.cfg.ids {
			ok, err := s.bus.Ping(ctx, id)
			if err != nil {
				return fmt.Errorf("ping servo %d: %w", id, err)
			}
			if !ok {
				missing = append(missing, id)
			}
		}
		if len(missing) == 0 {
			break
		}
		s.logger.Warnf("attempt %d: no answer from servo(s) %v", attempt, missing)
		select {
		case <-ctx.Done():
			return ctx.Err()
		case <-time.After(time.Duration(attempt) * 300 * time.Millisecond):
		}
	}
	if len(missing) > 0 {
		return fmt.Errorf("servo(s) %v did not answer at %d baud; check the 12 V supply and the bus cable", missing, s.cfg.baud)
	}

	_, mons, err := s.readState(ctx)
	if err != nil {
		return fmt.Errorf("initial read: %w", err)
	}
	needReset := false
	for i, m := range mons {
		s.logger.Infof("servo %d (joint %d): %+.1f deg, %.2f V, %.1f C, status 0x%02x", m.ID, i+1, m.AngleDeg, float64(m.VoltageMV)/1000, m.TemperatureC(), m.Status)
		if f := m.Faults(); f != 0 {
			s.logger.Warnf("servo %d reports faults: %s", m.ID, uservo.FaultString(f))
		}
		if math.Abs(m.AngleDeg) > 180 {
			needReset = true
		}
	}
	if needReset && s.cfg.resetMultiTurn {
		s.logger.Warn("a servo reports more than half a turn from zero; releasing torque and re-basing multi-turn angles")
		if err := s.releaseJoints(ctx); err != nil {
			return err
		}
		time.Sleep(50 * time.Millisecond)
		for _, id := range s.cfg.ids {
			if err := s.bus.ResetMultiTurnAngle(ctx, id); err != nil {
				return err
			}
		}
		time.Sleep(50 * time.Millisecond)
		if _, mons, err = s.readState(ctx); err != nil {
			return fmt.Errorf("re-read after multi-turn reset: %w", err)
		}
	}
	for i, m := range mons {
		rad := s.toJointRad(i, m.AngleDeg)
		if rad < s.limits[i].Min || rad > s.limits[i].Max {
			s.logger.Warnf("joint %d is at %.1f deg, outside its limits [%.1f, %.1f]; check joint_offsets_deg / joint_directions",
				i+1, radToDeg(rad), radToDeg(s.limits[i].Min), radToDeg(s.limits[i].Max))
		}
	}

	if s.cfg.readOnly {
		s.logger.Info("read_only: servos are treated as position sensors; motion commands will be refused")
		return nil
	}
	if s.cfg.holdOnStart {
		if err := s.holdJoints(ctx); err != nil {
			return err
		}
		s.setManual(false)
	}
	return nil
}

// Close releases the servos (if configured) and closes the bus.
func (s *stararm102) Close(ctx context.Context) error {
	s.mu.Lock()
	if s.manualTimer != nil {
		s.manualTimer.Stop()
		s.manualTimer = nil
	}
	s.mu.Unlock()
	s.opMgr.CancelRunning(ctx)
	s.cancelFunc()
	s.moveMu.Lock()
	defer s.moveMu.Unlock()
	var err error
	if s.cfg.releaseOnClose {
		rctx, cancel := context.WithTimeout(context.Background(), time.Second)
		defer cancel()
		err = s.releaseJoints(rctx)
	}
	return errors.Join(err, s.bus.Close())
}

func radToDeg(r float64) float64 { return r * 180 / math.Pi }
func degToRad(d float64) float64 { return d * math.Pi / 180 }

// Status summarizes the arm for the app's resource status view.
func (s *stararm102) Status(ctx context.Context) (map[string]interface{}, error) {
	s.mu.Lock()
	manual := s.manual
	mons := s.lastMon
	s.mu.Unlock()
	out := map[string]interface{}{
		"manual_mode": manual,
		"moving":      s.isMoving.Load(),
		"servo_ids":   fmt.Sprint(s.cfg.ids),
		"read_only":   s.cfg.readOnly,
	}
	if len(mons) > 0 {
		minV, maxT := math.Inf(1), math.Inf(-1)
		faults := ""
		for _, m := range mons {
			minV = math.Min(minV, float64(m.VoltageMV)/1000)
			maxT = math.Max(maxT, m.TemperatureC())
			if f := m.Faults(); f != 0 {
				faults += fmt.Sprintf("servo %d: %s; ", m.ID, uservo.FaultString(f))
			}
		}
		out["min_voltage_v"] = minV
		out["max_temperature_c"] = maxT
		if faults != "" {
			out["faults"] = faults
		}
	}
	return out, nil
}
