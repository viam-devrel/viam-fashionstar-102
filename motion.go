package fashionstar

import (
	"context"
	"errors"
	"fmt"
	"math"
	"strings"
	"time"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/referenceframe"

	"fashionstar/internal/kinematics"
	"fashionstar/internal/uservo"
)

// errReadOnly is returned by every motion method when read_only is set.
var errReadOnly = errors.New("this arm is configured read_only: its servos report positions but cannot be driven (Star Arm 102-LD leader). Unset read_only only for a motorized variant")

// errNoDrive explains the failure signature of a servo that accepts a command but never energizes.
const errNoDrive = "the servos accepted the command and flagged it as executing but never drew motor power or moved. " +
	"On a 102-LD leader arm this is expected: its servos are position sensors and cannot be driven; set read_only: true. " +
	"On a motorized arm check the 12 V supply and max_power_mw"

// toJointRad converts a servo angle (degrees) into the model's joint angle (radians).
func (s *stararm102) toJointRad(i int, servoDeg float64) float64 {
	return degToRad((servoDeg - s.cfg.offsets[i]) * s.cfg.dirs[i])
}

// toServoDeg converts a model joint angle (radians) into a servo angle (degrees).
func (s *stararm102) toServoDeg(i int, jointRad float64) float64 {
	return radToDeg(jointRad)*s.cfg.dirs[i] + s.cfg.offsets[i]
}

// readState reads all joints in one bus exchange.
func (s *stararm102) readState(ctx context.Context) ([]referenceframe.Input, []uservo.Monitor, error) {
	mons, err := s.bus.SyncMonitor(ctx, s.cfg.ids)
	if err != nil {
		return nil, nil, err
	}
	inputs := make([]referenceframe.Input, len(mons))
	for i, m := range mons {
		inputs[i] = s.toJointRad(i, m.AngleDeg)
	}
	s.mu.Lock()
	s.lastMon = mons
	s.mu.Unlock()
	return inputs, mons, nil
}

// readState2 is readState returning only the monitor frames.
func (s *stararm102) readState2(ctx context.Context) ([]uservo.Monitor, error) {
	_, mons, err := s.readState(ctx)
	return mons, err
}

// idlePowerMW is the highest power any of the given servos reports, plus a margin; a servo that
// is actually driving its motor exceeds it.
func idlePowerMW(mons []uservo.Monitor) uint16 {
	var m uint16
	for _, x := range mons {
		if x.PowerMW > m {
			m = x.PowerMW
		}
	}
	return m + 100
}

func servoAngles(mons []uservo.Monitor) []float64 {
	out := make([]float64, len(mons))
	for i, m := range mons {
		out[i] = m.AngleDeg
	}
	return out
}

// JointPositions returns the joints in radians, base to wrist.
func (s *stararm102) JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error) {
	inputs, _, err := s.readState(ctx)
	if err != nil {
		return nil, fmt.Errorf("read joint positions: %w", err)
	}
	return inputs, nil
}

func (s *stararm102) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return s.JointPositions(ctx, nil)
}

func (s *stararm102) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return s.MoveThroughJointPositions(ctx, inputSteps, nil, nil)
}

// clampToLimits returns positions clamped into the model's joint limits, warning unless quiet.
func (s *stararm102) clampToLimits(positions []referenceframe.Input, quiet bool) ([]float64, error) {
	if len(positions) != kinematics.DoF {
		return nil, fmt.Errorf("expected %d joint positions, got %d", kinematics.DoF, len(positions))
	}
	out := make([]float64, len(positions))
	var hits []string
	for i, p := range positions {
		if math.IsNaN(p) || math.IsInf(p, 0) {
			return nil, fmt.Errorf("joint %d position %v is not a number", i+1, p)
		}
		out[i] = math.Max(s.limits[i].Min, math.Min(s.limits[i].Max, p))
		if out[i] != p {
			hits = append(hits, fmt.Sprintf("joint %d %.1f -> [%.1f, %.1f]", i+1, radToDeg(p), radToDeg(s.limits[i].Min), radToDeg(s.limits[i].Max)))
		}
	}
	if len(hits) > 0 && !quiet {
		s.logger.Warnf("clamped to joint limits (deg): %s", strings.Join(hits, "; "))
	}
	return out, nil
}

// targetServoDegs converts clamped joint radians into servo degrees.
func (s *stararm102) targetServoDegs(joints []float64) []float64 {
	out := make([]float64, len(joints))
	for i, j := range joints {
		out[i] = s.toServoDeg(i, j)
	}
	return out
}

// resolveSpeed picks the joint speed (deg/s) for a move: an explicit extra["speed_deg_per_sec"],
// else the tightest MoveOptions velocity cap, else the configured default.
func (s *stararm102) resolveSpeed(extra map[string]interface{}, options *arm.MoveOptions) float64 {
	speed := s.cfg.speed
	if options != nil {
		if len(options.MaxVelRadsJoints) > 0 {
			m := math.Inf(1)
			for _, v := range options.MaxVelRadsJoints {
				if v > 0 {
					m = math.Min(m, radToDeg(v))
				}
			}
			if !math.IsInf(m, 1) {
				speed = m
			}
		} else if options.MaxVelRads > 0 {
			speed = radToDeg(options.MaxVelRads)
		}
	}
	if v, ok := extra["speed_deg_per_sec"].(float64); ok && v > 0 {
		speed = v
	}
	return math.Max(minSpeedDegPerSec, math.Min(maxSpeedDegPerSec, speed))
}

func maxAbsDiff(a, b []float64) float64 {
	m := 0.0
	for i := range a {
		m = math.Max(m, math.Abs(a[i]-b[i]))
	}
	return m
}

// commandMove sends one synchronized move from `from` to `to` (servo degrees) at `speed`
// deg/s and returns the interval the servos were given.
func (s *stararm102) commandMove(ctx context.Context, from, to []float64, speed float64) (time.Duration, error) {
	interval := time.Duration(maxAbsDiff(from, to) / speed * float64(time.Second))
	if interval < minMoveInterval {
		interval = minMoveInterval
	}
	return interval, s.sendMove(ctx, to, interval)
}

// sendMove commands every joint to reach `to` (servo degrees) in `interval`.
func (s *stararm102) sendMove(ctx context.Context, to []float64, interval time.Duration) error {
	accel := s.cfg.accel
	if accel > interval/2 {
		accel = interval / 2
	}
	targets := make([]uservo.MoveTarget, len(to))
	for i, deg := range to {
		targets[i] = uservo.MoveTarget{ID: s.cfg.ids[i], AngleDeg: deg, Interval: interval, Accel: accel, Decel: accel, PowerMW: s.cfg.power}
	}
	if err := s.bus.SyncMove(ctx, targets); err != nil {
		return fmt.Errorf("send move: %w", err)
	}
	return nil
}

func checkFaults(mons []uservo.Monitor) error {
	var errs []string
	for _, m := range mons {
		if f := m.Faults(); f&(uservo.StatusStall|uservo.StatusOverTemp|uservo.StatusOverCurrent|uservo.StatusOverPower) != 0 {
			errs = append(errs, fmt.Sprintf("servo %d: %s", m.ID, uservo.FaultString(f)))
		}
	}
	if len(errs) > 0 {
		return errors.New(strings.Join(errs, "; "))
	}
	return nil
}

// waitSettled polls until every joint has stopped executing within tolerance of `target`
// (servo degrees), or until `budget` plus a grace period has elapsed.
func (s *stararm102) waitSettled(ctx context.Context, target []float64, budget time.Duration) error {
	deadline := time.Now().Add(budget + settleGrace)
	start, err := s.readState2(ctx)
	if err != nil {
		return fmt.Errorf("read while waiting for move: %w", err)
	}
	startAngles := servoAngles(start)
	maxPower := uint16(0)
	for {
		_, mons, err := s.readState(ctx)
		if err != nil {
			return fmt.Errorf("read while waiting for move: %w", err)
		}
		for _, m := range mons {
			if m.PowerMW > maxPower {
				maxPower = m.PowerMW
			}
		}
		if err := checkFaults(mons); err != nil {
			_ = s.holdJoints(ctx)
			return fmt.Errorf("servo fault during move: %w", err)
		}
		executing := false
		for _, m := range mons {
			executing = executing || m.Executing()
		}
		remaining := maxAbsDiff(servoAngles(mons), target)
		if !executing && remaining <= s.cfg.tol {
			return nil
		}
		if time.Now().After(deadline) {
			if remaining <= 5*s.cfg.tol {
				s.logger.Debugf("move settled %.2f deg from target after %v", remaining, budget+settleGrace)
				return nil
			}
			if maxAbsDiff(servoAngles(mons), startAngles) < s.cfg.tol && maxPower <= idlePowerMW(start) {
				return fmt.Errorf("move did not start: %s", errNoDrive)
			}
			return fmt.Errorf("move did not finish: %.1f deg from target after %v", remaining, budget+settleGrace)
		}
		select {
		case <-ctx.Done():
			return ctx.Err()
		case <-time.After(pollInterval):
		}
	}
}

// dwellUntilNear waits until every joint is within `lookahead` degrees of `target` (servo
// degrees), the servos report they stopped, or `budget` passes. It returns the last read
// servo angles so the caller can pace the next segment from where the arm really is.
func (s *stararm102) dwellUntilNear(ctx context.Context, target []float64, lookahead float64, budget time.Duration) ([]float64, error) {
	deadline := time.Now().Add(budget + settleGrace)
	for poll := 0; ; poll++ {
		_, mons, err := s.readState(ctx)
		if err != nil {
			return nil, fmt.Errorf("read while pacing waypoints: %w", err)
		}
		if err := checkFaults(mons); err != nil {
			_ = s.holdJoints(ctx)
			return nil, fmt.Errorf("servo fault during move: %w", err)
		}
		cur := servoAngles(mons)
		if maxAbsDiff(cur, target) <= lookahead {
			return cur, nil
		}
		executing := false
		for _, m := range mons {
			executing = executing || m.Executing()
		}
		if (poll > 0 && !executing) || time.Now().After(deadline) {
			return cur, nil
		}
		select {
		case <-ctx.Done():
			return nil, ctx.Err()
		case <-time.After(pollInterval):
		}
	}
}

// MoveToJointPositions moves every joint to the given radians and blocks until the arm settles
// unless extra["wait"] is false.
func (s *stararm102) MoveToJointPositions(ctx context.Context, positions []referenceframe.Input, extra map[string]interface{}) error {
	if s.cfg.readOnly {
		return errReadOnly
	}
	ctx, done := s.opMgr.New(ctx)
	defer done()
	s.exitManual()
	s.moveMu.Lock()
	defer s.moveMu.Unlock()
	s.isMoving.Store(true)
	defer s.isMoving.Store(false)

	clamped, err := s.clampToLimits(positions, false)
	if err != nil {
		return err
	}
	target := s.targetServoDegs(clamped)
	_, mons, err := s.readState(ctx)
	if err != nil {
		return fmt.Errorf("read before move: %w", err)
	}
	interval, err := s.commandMove(ctx, servoAngles(mons), target, s.resolveSpeed(extra, nil))
	if err != nil {
		return err
	}
	if wait, ok := extra["wait"].(bool); ok && !wait {
		return nil
	}
	return s.waitSettled(ctx, target, interval)
}

// MoveThroughJointPositions runs the waypoints in order as one paced motion, letting each
// waypoint's command run a small lookahead ahead of the arm so it does not stop at every point.
func (s *stararm102) MoveThroughJointPositions(ctx context.Context, positions [][]referenceframe.Input, options *arm.MoveOptions, extra map[string]interface{}) error {
	if s.cfg.readOnly {
		return errReadOnly
	}
	if len(positions) == 0 {
		return nil
	}
	ctx, done := s.opMgr.New(ctx)
	defer done()
	s.exitManual()
	s.moveMu.Lock()
	defer s.moveMu.Unlock()
	s.isMoving.Store(true)
	defer s.isMoving.Store(false)

	speed := s.resolveSpeed(extra, options)
	lookahead := math.Max(defaultDwellLookahead, speed*pollInterval.Seconds()*2)

	_, mons, err := s.readState(ctx)
	if err != nil {
		return fmt.Errorf("read before move: %w", err)
	}
	from := servoAngles(mons)
	warned := false
	for idx, wp := range positions {
		clamped, err := s.clampToLimits(wp, warned)
		if err != nil {
			return err
		}
		warned = true
		target := s.targetServoDegs(clamped)
		interval, err := s.commandMove(ctx, from, target, speed)
		if err != nil {
			return err
		}
		if idx == len(positions)-1 {
			return s.waitSettled(ctx, target, interval)
		}
		if from, err = s.dwellUntilNear(ctx, target, lookahead, interval); err != nil {
			return err
		}
	}
	return nil
}

// MoveThroughJointPositionsStreamed executes timed trajectory points as they arrive: each point
// is written when it is due, with the servo interpolating over the gap from the previous point.
// Constraints are ignored. One Response is sent per batch.
func (s *stararm102) MoveThroughJointPositionsStreamed(ctx context.Context, batches <-chan []arm.TrajectoryPoint, responses chan<- arm.Response, extra map[string]interface{}) error {
	if s.cfg.readOnly {
		return errReadOnly
	}
	ctx, done := s.opMgr.New(ctx)
	defer done()
	s.exitManual()
	s.moveMu.Lock()
	defer s.moveMu.Unlock()
	s.isMoving.Store(true)
	defer s.isMoving.Store(false)

	var start time.Time
	prev := time.Duration(-1)
	var last []float64
	for {
		var batch []arm.TrajectoryPoint
		var ok bool
		select {
		case <-ctx.Done():
			return ctx.Err()
		case batch, ok = <-batches:
		}
		if !ok {
			break
		}
		for _, p := range batch {
			if p.Time < 0 || (prev >= 0 && p.Time <= prev) || (prev < 0 && p.Time != 0) {
				return fmt.Errorf("trajectory times must start at 0 and strictly increase; got %v after %v", p.Time, prev)
			}
			clamped, err := s.clampToLimits(p.Positions, true)
			if err != nil {
				return err
			}
			target := s.targetServoDegs(clamped)
			if prev < 0 {
				// Close a large gap to the first point with a profiled move before streaming.
				_, mons, err := s.readState(ctx)
				if err != nil {
					return fmt.Errorf("read before streamed move: %w", err)
				}
				if maxAbsDiff(servoAngles(mons), target) > streamStartGapDeg {
					interval, err := s.commandMove(ctx, servoAngles(mons), target, s.cfg.speed)
					if err != nil {
						return err
					}
					if err := s.waitSettled(ctx, target, interval); err != nil {
						return err
					}
				}
				start = time.Now()
			}
			due := start.Add(p.Time)
			if wait := time.Until(due); wait > 0 {
				select {
				case <-ctx.Done():
					return ctx.Err()
				case <-time.After(wait):
				}
			}
			interval := streamDefaultInterval
			if prev >= 0 {
				interval = p.Time - prev
			}
			if err := s.sendMove(ctx, target, interval); err != nil {
				return err
			}
			prev, last = p.Time, target
		}
		if len(batch) == 0 {
			continue
		}
		select {
		case responses <- arm.Response{}:
		case <-ctx.Done():
			return ctx.Err()
		}
	}
	if last == nil {
		return nil
	}
	return s.waitSettled(ctx, last, streamDefaultInterval)
}

// Stop cancels any running move and holds every joint where it is.
func (s *stararm102) Stop(ctx context.Context, extra map[string]interface{}) error {
	if s.cfg.readOnly {
		return nil // LD servos latch "executing" after any command; nothing to stop
	}
	s.opMgr.CancelRunning(ctx)
	s.exitManual()
	s.moveMu.Lock()
	defer s.moveMu.Unlock()
	s.isMoving.Store(false)
	return s.holdJoints(ctx)
}

// IsMoving is true while a command is in flight or any joint servo reports it is executing.
func (s *stararm102) IsMoving(ctx context.Context) (bool, error) {
	if s.cfg.readOnly {
		return false, nil // a read-only arm never moves itself; its executing bit can be stale
	}
	if s.isMoving.Load() {
		return true, nil
	}
	_, mons, err := s.readState(ctx)
	if err != nil {
		return false, err
	}
	for _, m := range mons {
		if m.Executing() {
			return true, nil
		}
	}
	return false, nil
}

// holdJoints engages every joint at its present angle by commanding a short move to it. It
// deliberately avoids the servo's "stop and hold" mode on idle servos: that mode holds the
// servo's last *target*, which after power-on or a hand-guided session is stale (typically 0),
// so it can snap the arm to a different pose.
func (s *stararm102) holdJoints(ctx context.Context) error {
	_, mons, err := s.readState(ctx)
	if err != nil {
		// No position: fall back to the servo-side stop, which at least halts a running move.
		return errors.Join(fmt.Errorf("read before hold: %w", err), s.stopJoints(ctx, uservo.StopHold, s.cfg.power))
	}
	return s.sendMove(ctx, servoAngles(mons), minMoveInterval)
}

// releaseJoints stops each joint and turns its torque off.
func (s *stararm102) releaseJoints(ctx context.Context) error {
	return s.stopJoints(ctx, uservo.StopRelease, 0)
}

func (s *stararm102) stopJoints(ctx context.Context, mode byte, power uint16) error {
	var errs error
	for _, id := range s.cfg.ids {
		if err := s.bus.Stop(ctx, id, mode, power); err != nil {
			errs = errors.Join(errs, fmt.Errorf("servo %d: %w", id, err))
		}
	}
	return errs
}

// setManual records whether the joints are released, dropping any expiry timer.
func (s *stararm102) setManual(on bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.manual = on
	if s.manualTimer != nil {
		s.manualTimer.Stop()
		s.manualTimer = nil
	}
}

// exitManual marks manual mode off before a motion command; the command itself re-engages the
// servos, so no bus traffic is needed here.
func (s *stararm102) exitManual() {
	s.mu.Lock()
	wasManual := s.manual
	s.mu.Unlock()
	if wasManual {
		s.logger.Debug("motion command received; leaving manual (released) mode")
		s.setManual(false)
	}
}

// SetManualMode releases the joints so the arm can be guided by hand (true) or holds them
// where they are (false). A positive enabledFor re-engages the servos when it elapses.
func (s *stararm102) SetManualMode(ctx context.Context, manualMode bool, enabledFor time.Duration, extra map[string]interface{}) error {
	s.opMgr.CancelRunning(ctx)
	s.moveMu.Lock()
	defer s.moveMu.Unlock()
	if !manualMode {
		if err := s.holdJoints(ctx); err != nil {
			return err
		}
		s.setManual(false)
		return nil
	}
	if err := s.releaseJoints(ctx); err != nil {
		return err
	}
	s.setManual(true)
	if enabledFor > 0 {
		s.mu.Lock()
		s.manualTimer = time.AfterFunc(enabledFor, func() {
			s.logger.Infof("manual mode expired after %v; holding position", enabledFor)
			if err := s.SetManualMode(s.cancelCtx, false, 0, nil); err != nil {
				s.logger.Warnf("failed to leave manual mode: %v", err)
			}
		})
		s.mu.Unlock()
	}
	return nil
}

// ManualMode reports whether the joints are currently released.
func (s *stararm102) ManualMode(ctx context.Context, extra map[string]interface{}) (bool, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.manual, nil
}
