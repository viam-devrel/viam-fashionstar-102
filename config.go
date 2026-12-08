package fashionstar

import (
	"fmt"
	"math"
	"time"

	"go.viam.com/rdk/services/motion"

	"fashionstar/internal/kinematics"
	"fashionstar/internal/uservo"
)

// Defaults for optional attributes.
const (
	defaultSpeedDegPerSec = 45.0
	minSpeedDegPerSec     = 1.0
	maxSpeedDegPerSec     = 360.0
	defaultAccelMs        = 200
	defaultMaxPowerMW     = 4000
	defaultTimeoutMs      = 50
	defaultToleranceDeg   = 1.0
	defaultHandleServoID  = 6
	maxServoID            = 253
	defaultDwellLookahead = 2.0 // degrees a waypoint stream may run ahead of the arm
	settleGrace           = 500 * time.Millisecond
	pollInterval          = 15 * time.Millisecond
	minMoveInterval       = 60 * time.Millisecond
	streamStartGapDeg     = 5.0
	streamDefaultInterval = 100 * time.Millisecond
)

// Config is the arm's JSON configuration.
type Config struct {
	// SerialPath is the UC-01 adapter's device, e.g. /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0.
	SerialPath string `json:"serial_path"`
	// BaudRate defaults to 1000000, which is what the arm's servos ship at.
	BaudRate int `json:"baud_rate,omitempty"`
	// ServoIDs are the six joint servos from base to wrist. Default 0-5.
	ServoIDs []int `json:"servo_ids,omitempty"`
	// HandleServoID is the handle (LD) / gripper (FL) servo read by DoCommand and the
	// gripper model. Default 6; -1 disables it.
	HandleServoID *int `json:"handle_servo_id,omitempty"`
	// SpeedDegPerSec is the default joint speed for moves. Default 45.
	SpeedDegPerSec float64 `json:"speed_deg_per_sec,omitempty"`
	// AccelMs is the servo's acceleration and deceleration ramp per move. Default 200.
	AccelMs int `json:"accel_ms,omitempty"`
	// MaxPowerMW caps each servo's output during moves and holds. Default 4000; -1 removes the cap.
	MaxPowerMW int `json:"max_power_mw,omitempty"`
	// JointOffsetsDeg are added to model joint angles to get servo angles (servo = joint*dir + offset).
	JointOffsetsDeg []float64 `json:"joint_offsets_deg,omitempty"`
	// JointDirections are +1 or -1 per joint. Default all +1 (matches the official driver).
	JointDirections []float64 `json:"joint_directions,omitempty"`
	// JointLimitsDeg overrides the model's [min, max] per joint, in model joint degrees.
	JointLimitsDeg [][]float64 `json:"joint_limits_deg,omitempty"`
	// PositionToleranceDeg is how close every joint must get for a move to count as done. Default 1.
	PositionToleranceDeg float64 `json:"position_tolerance_deg,omitempty"`
	// HoldOnStart engages the servos at their current position when the module starts. Default
	// false: a leader arm should stay limp until commanded.
	HoldOnStart bool `json:"hold_on_start,omitempty"`
	// ReleaseOnClose turns torque off when the resource closes. Default true.
	ReleaseOnClose *bool `json:"release_on_close,omitempty"`
	// ResetMultiTurnOnStart re-bases any servo reporting more than half a turn from zero. Default true.
	ResetMultiTurnOnStart *bool `json:"reset_multi_turn_on_start,omitempty"`
	// TimeoutMs bounds each bus response wait. Default 50.
	TimeoutMs int `json:"timeout_ms,omitempty"`
	// Motion names the motion service used for MoveToPosition. Default "builtin".
	Motion string `json:"motion,omitempty"`
	// ReadOnly marks an arm whose servos cannot be driven (the 102-LD leader arm's servos accept
	// position commands but never energize). Motion methods then fail fast with a clear error
	// while joint reads, kinematics and the handle keep working.
	ReadOnly bool `json:"read_only,omitempty"`
}

// Validate implements resource config validation and declares the motion service dependency.
func (cfg Config) Validate(path string) ([]string, []string, error) {
	if cfg.SerialPath == "" {
		return nil, nil, fmt.Errorf("%s: serial_path is required (the UC-01 adapter, e.g. /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0)", path)
	}
	if cfg.BaudRate < 0 {
		return nil, nil, fmt.Errorf("%s: baud_rate must be positive", path)
	}
	if n := len(cfg.ServoIDs); n != 0 && n != kinematics.DoF {
		return nil, nil, fmt.Errorf("%s: servo_ids must list %d servos, got %d", path, kinematics.DoF, n)
	}
	seen := map[int]bool{}
	for _, id := range cfg.ServoIDs {
		if id < 0 || id > maxServoID {
			return nil, nil, fmt.Errorf("%s: servo id %d out of range 0-%d", path, id, maxServoID)
		}
		if seen[id] {
			return nil, nil, fmt.Errorf("%s: servo id %d listed twice", path, id)
		}
		seen[id] = true
	}
	if cfg.HandleServoID != nil {
		h := *cfg.HandleServoID
		if h < -1 || h > maxServoID || seen[h] {
			return nil, nil, fmt.Errorf("%s: handle_servo_id %d must be -1 or an unused id 0-%d", path, h, maxServoID)
		}
	}
	if s := cfg.SpeedDegPerSec; s != 0 && (math.IsNaN(s) || s < minSpeedDegPerSec || s > maxSpeedDegPerSec) {
		return nil, nil, fmt.Errorf("%s: speed_deg_per_sec must be in [%g, %g]", path, minSpeedDegPerSec, maxSpeedDegPerSec)
	}
	if cfg.AccelMs < 0 || cfg.AccelMs > math.MaxUint16 {
		return nil, nil, fmt.Errorf("%s: accel_ms must be in [0, %d]", path, math.MaxUint16)
	}
	if cfg.MaxPowerMW < -1 || cfg.MaxPowerMW > math.MaxUint16 {
		return nil, nil, fmt.Errorf("%s: max_power_mw must be -1 (no cap) or in [0, %d]", path, math.MaxUint16)
	}
	if n := len(cfg.JointOffsetsDeg); n != 0 && n != kinematics.DoF {
		return nil, nil, fmt.Errorf("%s: joint_offsets_deg needs %d entries, got %d", path, kinematics.DoF, n)
	}
	if n := len(cfg.JointDirections); n != 0 && n != kinematics.DoF {
		return nil, nil, fmt.Errorf("%s: joint_directions needs %d entries, got %d", path, kinematics.DoF, n)
	}
	for i, d := range cfg.JointDirections {
		if d != 1 && d != -1 {
			return nil, nil, fmt.Errorf("%s: joint_directions[%d] must be 1 or -1", path, i)
		}
	}
	if n := len(cfg.JointLimitsDeg); n != 0 && n != kinematics.DoF {
		return nil, nil, fmt.Errorf("%s: joint_limits_deg needs %d [min, max] pairs, got %d", path, kinematics.DoF, n)
	}
	for i, l := range cfg.JointLimitsDeg {
		if len(l) != 2 || !(l[0] < l[1]) {
			return nil, nil, fmt.Errorf("%s: joint_limits_deg[%d] must be [min, max] with min < max", path, i)
		}
	}
	if t := cfg.PositionToleranceDeg; t < 0 || math.IsNaN(t) || t > 45 {
		return nil, nil, fmt.Errorf("%s: position_tolerance_deg must be in [0, 45]", path)
	}
	if cfg.TimeoutMs < 0 {
		return nil, nil, fmt.Errorf("%s: timeout_ms must be positive", path)
	}
	return []string{motion.Named(cfg.motionName()).String()}, nil, nil
}

func (cfg Config) motionName() string {
	if cfg.Motion != "" {
		return cfg.Motion
	}
	return "builtin"
}

// settings is Config with defaults applied.
type settings struct {
	baud           int
	ids            []byte
	handleID       int
	speed          float64
	accel          time.Duration
	power          uint16
	offsets        []float64
	dirs           []float64
	limits         [][2]float64 // nil = model defaults
	tol            float64
	holdOnStart    bool
	releaseOnClose bool
	resetMultiTurn bool
	timeout        time.Duration
	motion         string
	readOnly       bool
}

func (cfg Config) resolve() settings {
	st := settings{
		baud:           cfg.BaudRate,
		handleID:       defaultHandleServoID,
		speed:          cfg.SpeedDegPerSec,
		accel:          time.Duration(cfg.AccelMs) * time.Millisecond,
		power:          defaultMaxPowerMW,
		tol:            cfg.PositionToleranceDeg,
		holdOnStart:    cfg.HoldOnStart,
		releaseOnClose: true,
		resetMultiTurn: true,
		timeout:        time.Duration(cfg.TimeoutMs) * time.Millisecond,
		motion:         cfg.motionName(),
		readOnly:       cfg.ReadOnly,
	}
	if st.baud == 0 {
		st.baud = uservo.DefaultBaud
	}
	for i := 0; i < kinematics.DoF; i++ {
		id := i
		if len(cfg.ServoIDs) == kinematics.DoF {
			id = cfg.ServoIDs[i]
		}
		st.ids = append(st.ids, byte(id))
	}
	if cfg.HandleServoID != nil {
		st.handleID = *cfg.HandleServoID
	}
	if st.speed == 0 {
		st.speed = defaultSpeedDegPerSec
	}
	if cfg.AccelMs == 0 {
		st.accel = defaultAccelMs * time.Millisecond
	}
	switch {
	case cfg.MaxPowerMW == -1:
		st.power = 0 // protocol: 0 = no cap
	case cfg.MaxPowerMW > 0:
		st.power = uint16(cfg.MaxPowerMW)
	}
	st.offsets = make([]float64, kinematics.DoF)
	st.dirs = make([]float64, kinematics.DoF)
	for i := range st.dirs {
		st.dirs[i] = 1
		if len(cfg.JointOffsetsDeg) == kinematics.DoF {
			st.offsets[i] = cfg.JointOffsetsDeg[i]
		}
		if len(cfg.JointDirections) == kinematics.DoF {
			st.dirs[i] = cfg.JointDirections[i]
		}
	}
	if len(cfg.JointLimitsDeg) == kinematics.DoF {
		for _, l := range cfg.JointLimitsDeg {
			st.limits = append(st.limits, [2]float64{l[0], l[1]})
		}
	}
	if st.tol == 0 {
		st.tol = defaultToleranceDeg
	}
	if cfg.ReleaseOnClose != nil {
		st.releaseOnClose = *cfg.ReleaseOnClose
	}
	if cfg.ResetMultiTurnOnStart != nil {
		st.resetMultiTurn = *cfg.ResetMultiTurnOnStart
	}
	if st.timeout == 0 {
		st.timeout = defaultTimeoutMs * time.Millisecond
	}
	return st
}
