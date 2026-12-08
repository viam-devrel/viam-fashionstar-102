package fashionstar

import (
	"context"
	"errors"
	"fmt"
	"math"

	"go.viam.com/rdk/referenceframe"

	"fashionstar/internal/kinematics"
	"fashionstar/internal/uservo"
)

// DoCommand supports:
//
//	{"command": "monitor"}                      voltage/current/temperature/status per joint (and handle)
//	{"command": "handle"}                       the handle servo's monitor data
//	{"command": "release"}                      torque off on every joint (same as manual mode on)
//	{"command": "hold"}                         hold every joint where it is (manual mode off)
//	{"command": "damping", "power_mw": 500}     joints resist motion but can be pushed
//	{"command": "home", "speed_deg_per_sec": 30} move every joint to 0
//	{"command": "ping"}                         which configured servos answer
//	{"command": "reset_multi_turn"}             re-base multi-turn angles (joints must be released)
//	{"command": "read_register", "id": 0, "addr": 36}  raw data-table read
func (s *stararm102) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	name, _ := cmd["command"].(string)
	switch name {
	case "monitor":
		_, mons, err := s.readState(ctx)
		if err != nil {
			return nil, err
		}
		joints := make([]interface{}, len(mons))
		for i, m := range mons {
			entry := monitorMap(m)
			entry["joint"] = float64(i + 1)
			entry["joint_deg"] = radToDeg(s.toJointRad(i, m.AngleDeg))
			joints[i] = entry
		}
		out := map[string]interface{}{"joints": joints}
		if h, err := s.handleMonitor(ctx); err == nil {
			out["handle"] = h
		}
		return out, nil
	case "handle":
		return s.handleMonitor(ctx)
	case "release":
		return s.result(s.SetManualMode(ctx, true, 0, nil))
	case "hold":
		return s.result(s.SetManualMode(ctx, false, 0, nil))
	case "damping":
		if s.cfg.readOnly {
			return nil, errReadOnly
		}
		power := uint16(500)
		if p, ok := cmd["power_mw"].(float64); ok && p >= 0 && p <= math.MaxUint16 {
			power = uint16(p)
		}
		s.opMgr.CancelRunning(ctx)
		s.moveMu.Lock()
		defer s.moveMu.Unlock()
		if err := s.stopJoints(ctx, uservo.StopDamping, power); err != nil {
			return nil, err
		}
		s.setManual(true)
		return map[string]interface{}{"ok": true, "power_mw": float64(power)}, nil
	case "home":
		zeros := make([]referenceframe.Input, kinematics.DoF)
		return s.result(s.MoveToJointPositions(ctx, zeros, cmd))
	case "ping":
		var answered []interface{}
		ids := append([]byte{}, s.cfg.ids...)
		if s.cfg.handleID >= 0 {
			ids = append(ids, byte(s.cfg.handleID))
		}
		for _, id := range ids {
			ok, err := s.bus.Ping(ctx, id)
			if err != nil {
				return nil, err
			}
			if ok {
				answered = append(answered, float64(id))
			}
		}
		return map[string]interface{}{"servos": answered}, nil
	case "reset_multi_turn":
		if s.cfg.readOnly {
			return nil, errReadOnly // read_only arms re-base once at startup (reset_multi_turn_on_start)
		}
		if on, _ := s.ManualMode(ctx, nil); !on {
			return nil, errors.New("reset_multi_turn needs the joints released first (command \"release\")")
		}
		s.moveMu.Lock()
		defer s.moveMu.Unlock()
		for _, id := range s.cfg.ids {
			if err := s.bus.ResetMultiTurnAngle(ctx, id); err != nil {
				return nil, err
			}
		}
		return map[string]interface{}{"ok": true}, nil
	case "read_register":
		id, ok1 := cmd["id"].(float64)
		addr, ok2 := cmd["addr"].(float64)
		if !ok1 || !ok2 || id < 0 || id > 255 || addr < 0 || addr > 255 {
			return nil, errors.New("read_register needs numeric \"id\" and \"addr\" in 0-255")
		}
		data, err := s.bus.ReadData(ctx, byte(id), byte(addr))
		if err != nil {
			return nil, err
		}
		raw := make([]interface{}, len(data))
		for i, b := range data {
			raw[i] = float64(b)
		}
		out := map[string]interface{}{"bytes": raw}
		switch len(data) {
		case 1:
			out["value"] = float64(data[0])
		case 2:
			out["value"] = float64(int16(uint16(data[0]) | uint16(data[1])<<8))
		}
		return out, nil
	case "":
		return nil, errors.New("DoCommand needs a \"command\" string")
	default:
		return nil, fmt.Errorf("unknown command %q", name)
	}
}

func (s *stararm102) result(err error) (map[string]interface{}, error) {
	if err != nil {
		return nil, err
	}
	return map[string]interface{}{"ok": true}, nil
}

// handleMonitor reads the handle/gripper servo.
func (s *stararm102) handleMonitor(ctx context.Context) (map[string]interface{}, error) {
	if s.cfg.handleID < 0 {
		return nil, errors.New("no handle servo configured (handle_servo_id is -1)")
	}
	m, err := s.bus.QueryMonitor(ctx, byte(s.cfg.handleID))
	if err != nil {
		return nil, err
	}
	return monitorMap(m), nil
}

func monitorMap(m uservo.Monitor) map[string]interface{} {
	out := map[string]interface{}{
		"servo_id":      float64(m.ID),
		"angle_deg":     m.AngleDeg,
		"turns":         float64(m.Turns),
		"voltage_v":     float64(m.VoltageMV) / 1000,
		"current_ma":    float64(m.CurrentMA),
		"power_mw":      float64(m.PowerMW),
		"temperature_c": m.TemperatureC(),
		"status":        float64(m.Status),
		"executing":     m.Executing(),
	}
	if f := m.Faults(); f != 0 {
		out["faults"] = uservo.FaultString(f)
	}
	return out
}
