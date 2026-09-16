package fashionstar

import (
	"context"
	"errors"
	"fmt"
	"math"
	"time"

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
//	{"command": "debug_move", "id": 5, "delta_deg": 5, "interval_ms": 1000, "power_mw": 0,
//	 "mode": "mturn_interval"}                  bench diagnostic: one servo, one raw command variant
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
		if s.cfg.readOnly {
			return nil, errReadOnly
		}
		return s.result(s.SetManualMode(ctx, false, 0, nil))
	case "damping":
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
	case "debug_move":
		return s.debugMove(ctx, cmd)
	case "debug_stop": // raw CmdStopOnControlMode: {"id": 5, "mode": 17, "power_mw": 0}
		id, _ := cmd["id"].(float64)
		mode, _ := cmd["mode"].(float64)
		power, _ := cmd["power_mw"].(float64)
		if mode < 0x10 || mode > 0x12 {
			return nil, errors.New("mode must be 16 (release), 17 (hold) or 18 (damping)")
		}
		before, err := s.bus.QueryMonitor(ctx, byte(id))
		if err != nil {
			return nil, err
		}
		if err := s.bus.Stop(ctx, byte(id), byte(mode), uint16(power)); err != nil {
			return nil, err
		}
		samples := []interface{}{}
		for i := 0; i < 12; i++ {
			select {
			case <-ctx.Done():
				return nil, ctx.Err()
			case <-time.After(100 * time.Millisecond):
			}
			m, err := s.bus.QueryMonitor(ctx, byte(id))
			if err != nil {
				return nil, err
			}
			samples = append(samples, fmt.Sprintf("%+.1f/st%02x/%dmW", m.AngleDeg, m.Status, m.PowerMW))
		}
		return map[string]interface{}{"before_deg": before.AngleDeg, "samples": samples}, nil
	case "debug_wheel": // raw wheel-mode spin for a time: {"id": 5, "dps": 30, "ms": 500}
		id, _ := cmd["id"].(float64)
		dps, _ := cmd["dps"].(float64)
		ms, _ := cmd["ms"].(float64)
		if dps <= 0 || dps > 200 || ms <= 0 || ms > 2000 {
			return nil, errors.New("dps must be in (0,200] and ms in (0,2000]")
		}
		before, err := s.bus.QueryMonitor(ctx, byte(id))
		if err != nil {
			return nil, err
		}
		p := []byte{byte(id), 0x03 | 0x80, 0, 0, 0, 0} // timed mode, clockwise
		putU16(p[2:], uint16(dps))
		putU16(p[4:], uint16(ms))
		if err := s.bus.SendRaw(ctx, uservo.EncodeRequest(0x07, p)); err != nil {
			return nil, err
		}
		samples := []interface{}{}
		for i := 0; i < int(ms/100)+4; i++ {
			select {
			case <-ctx.Done():
				return nil, ctx.Err()
			case <-time.After(100 * time.Millisecond):
			}
			m, err := s.bus.QueryMonitor(ctx, byte(id))
			if err != nil {
				return nil, err
			}
			samples = append(samples, fmt.Sprintf("%+.1f/st%02x/%dmW/%dmA", m.AngleDeg, m.Status, m.PowerMW, m.CurrentMA))
		}
		_ = s.bus.SendRaw(ctx, uservo.EncodeRequest(0x07, []byte{byte(id), 0, 0, 0, 0, 0})) // wheel stop
		return map[string]interface{}{"before_deg": before.AngleDeg, "samples": samples}, nil
	case "debug_registers": // dump data-table addresses 0..63 of one servo: {"id": 5}
		id, _ := cmd["id"].(float64)
		out := map[string]interface{}{}
		for addr := 0; addr < 64; addr++ {
			data, err := s.bus.ReadData(ctx, byte(id), byte(addr))
			if err != nil {
				continue
			}
			out[fmt.Sprintf("%02d", addr)] = fmt.Sprintf("% x", data)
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

// debugMove is a bench diagnostic: it sends one raw position command to one servo in the
// requested encoding and reports the angle before and after. Modes: "mturn_interval" (cmd 14),
// "single_interval" (cmd 11), "mturn" (cmd 13), "single" (cmd 8), "sync" (cmd 25 carrying cmd 14).
func (s *stararm102) debugMove(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	num := func(key string, def float64) float64 {
		if v, ok := cmd[key].(float64); ok {
			return v
		}
		return def
	}
	id := byte(num("id", float64(s.cfg.ids[len(s.cfg.ids)-1])))
	delta := num("delta_deg", 5)
	interval := time.Duration(num("interval_ms", 1000)) * time.Millisecond
	ramp := time.Duration(num("ramp_ms", 100)) * time.Millisecond
	power := uint16(num("power_mw", 0))
	mode, _ := cmd["mode"].(string)
	if mode == "" {
		mode = "mturn_interval"
	}

	before, err := s.bus.QueryMonitor(ctx, id)
	if err != nil {
		return nil, err
	}
	target := before.AngleDeg + delta
	var frame []byte
	switch mode {
	case "mturn_interval", "sync":
		rec, err := (uservo.MoveTarget{ID: id, AngleDeg: target, Interval: interval, Accel: ramp, Decel: ramp, PowerMW: power}).Encode()
		if err != nil {
			return nil, err
		}
		if mode == "sync" {
			frame = uservo.EncodeRequest(uservo.CmdSync, append([]byte{uservo.CmdSetAngleMTurnByInterval, byte(len(rec)), 1}, rec...))
		} else {
			frame = uservo.EncodeRequest(uservo.CmdSetAngleMTurnByInterval, rec)
		}
	case "single_interval": // <BhHHHH id, angle, interval, t_acc, t_dec, power
		p := make([]byte, 11)
		p[0] = id
		putI16(p[1:], int16(math.Round(target*10)))
		putU16(p[3:], uint16(interval.Milliseconds()))
		putU16(p[5:], uint16(ramp.Milliseconds()))
		putU16(p[7:], uint16(ramp.Milliseconds()))
		putU16(p[9:], power)
		frame = uservo.EncodeRequest(uservo.CmdSetAngleByInterval, p)
	case "mturn": // <BiIH id, angle, interval, power
		p := make([]byte, 11)
		p[0] = id
		putI32(p[1:], int32(math.Round(target*10)))
		putU32(p[5:], uint32(interval.Milliseconds()))
		putU16(p[9:], power)
		frame = uservo.EncodeRequest(uservo.CmdSetAngleMTurn, p)
	case "single": // <BhHH id, angle, interval, power
		p := make([]byte, 7)
		p[0] = id
		putI16(p[1:], int16(math.Round(target*10)))
		putU16(p[3:], uint16(interval.Milliseconds()))
		putU16(p[5:], power)
		frame = uservo.EncodeRequest(uservo.CmdSetAngle, p)
	default:
		return nil, fmt.Errorf("unknown mode %q", mode)
	}
	if err := s.bus.SendRaw(ctx, frame); err != nil {
		return nil, err
	}
	samples := []interface{}{}
	deadline := time.Now().Add(interval + 400*time.Millisecond)
	for time.Now().Before(deadline) {
		select {
		case <-ctx.Done():
			return nil, ctx.Err()
		case <-time.After(100 * time.Millisecond):
		}
		m, err := s.bus.QueryMonitor(ctx, id)
		if err != nil {
			return nil, err
		}
		samples = append(samples, fmt.Sprintf("%+.1f/st%02x/%dmW", m.AngleDeg, m.Status, m.PowerMW))
	}
	after, err := s.bus.QueryMonitor(ctx, id)
	if err != nil {
		return nil, err
	}
	return map[string]interface{}{
		"mode":       mode,
		"tx":         fmt.Sprintf("% x", frame),
		"before_deg": before.AngleDeg,
		"target_deg": target,
		"after_deg":  after.AngleDeg,
		"moved":      math.Abs(after.AngleDeg-before.AngleDeg) > 0.5,
		"samples":    samples,
	}, nil
}

func putU16(b []byte, v uint16) { b[0], b[1] = byte(v), byte(v>>8) }
func putI16(b []byte, v int16)  { putU16(b, uint16(v)) }
func putU32(b []byte, v uint32) {
	b[0], b[1], b[2], b[3] = byte(v), byte(v>>8), byte(v>>16), byte(v>>24)
}
func putI32(b []byte, v int32) { putU32(b, uint32(v)) }
