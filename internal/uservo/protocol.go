// Package uservo implements the Fashion Star UART bus-servo protocol used by the Star Arm
// 102 (RA8/RP8/RX8 "U" series servos on a half-duplex TTL bus behind the UC-01 USB adapter).
//
// Frames: request `12 4C cmd len params checksum`, response `05 1C cmd len params checksum`,
// checksum = sum of every preceding byte mod 256, multi-byte fields little-endian, angles in
// 0.1 degree units. Servo IDs are 0-254 and 0xFF broadcasts. Motion commands do not reply
// unless the servo's "respond after action" switch is on; query commands always reply.
package uservo

import (
	"encoding/binary"
	"fmt"
	"math"
	"time"
)

// Command codes.
const (
	CmdPing                    byte = 0x01
	CmdResetUserData           byte = 0x02
	CmdReadData                byte = 0x03
	CmdWriteData               byte = 0x04
	CmdSetAngle                byte = 0x08
	CmdSetDamping              byte = 0x09
	CmdQueryAngle              byte = 0x0A
	CmdSetAngleByInterval      byte = 0x0B
	CmdSetAngleMTurn           byte = 0x0D
	CmdSetAngleMTurnByInterval byte = 0x0E
	CmdQueryAngleMTurn         byte = 0x10
	CmdResetMultiTurnAngle     byte = 0x11
	CmdQueryMonitor            byte = 0x16
	CmdSetOriginPoint          byte = 0x17
	CmdStopOnControlMode       byte = 0x18
	CmdSync                    byte = 0x19
)

// BroadcastID addresses every servo on the bus.
const BroadcastID byte = 0xFF

// Stop modes for CmdStopOnControlMode.
const (
	StopRelease byte = 0x10 // stop and unlock (torque off)
	StopHold    byte = 0x11 // stop and hold position
	StopDamping byte = 0x12 // stop and enter damping mode
)

// Status bits reported in the monitor frame and data-table address 5.
const (
	StatusExecuting    byte = 1 << 0
	StatusCommandError byte = 1 << 1
	StatusStall        byte = 1 << 2
	StatusOverVoltage  byte = 1 << 3
	StatusUnderVoltage byte = 1 << 4
	StatusOverCurrent  byte = 1 << 5
	StatusOverPower    byte = 1 << 6
	StatusOverTemp     byte = 1 << 7
)

// StatusFaults masks the bits that indicate a fault rather than activity.
const StatusFaults = StatusCommandError | StatusStall | StatusOverVoltage | StatusUnderVoltage |
	StatusOverCurrent | StatusOverPower | StatusOverTemp

// Data-table addresses for CmdReadData / CmdWriteData.
const (
	AddrVoltage          byte = 1  // u16 mV
	AddrCurrent          byte = 2  // u16 mA
	AddrPower            byte = 3  // u16 mW
	AddrTemperature      byte = 4  // u16 NTC ADC counts
	AddrStatus           byte = 5  // u8 status bits
	AddrRespondAfterCmd  byte = 33 // u8
	AddrServoID          byte = 34 // u8
	AddrBaudCode         byte = 36 // u8: 1=9600 ... 5=115200, 6=250k, 7=500k, 8=1M
	AddrPowerOnTorque    byte = 46 // u8
	AddrAngleLimitSwitch byte = 48 // u8
	AddrAngleLimitA      byte = 51 // i16 0.1 deg
	AddrAngleLimitB      byte = 52 // i16 0.1 deg
)

// Protocol limits.
const (
	MinRampMs     = 20       // smallest t_acc / t_dec the servo accepts
	MaxMTurnAngle = 368640.0 // degrees, +-1024 turns
	monitorLen    = 16       // bytes in a CmdQueryMonitor response
	mturnByIntLen = 15       // bytes in one CmdSetAngleMTurnByInterval record
	syncHeaderLen = 3        // sub-command, record length, count
	maxParamLen   = 255
)

var (
	reqHeader  = [2]byte{0x12, 0x4C}
	respHeader = [2]byte{0x05, 0x1C}
)

// Frame is one decoded response.
type Frame struct {
	Cmd    byte
	Params []byte
}

// ID returns the servo id a response is from (always the first parameter byte).
func (f Frame) ID() (byte, bool) {
	if len(f.Params) == 0 {
		return 0, false
	}
	return f.Params[0], true
}

// EncodeRequest builds a request frame.
func EncodeRequest(cmd byte, params []byte) []byte {
	if len(params) > maxParamLen {
		panic(fmt.Sprintf("uservo: %d parameter bytes exceeds frame limit", len(params)))
	}
	out := make([]byte, 0, 5+len(params))
	out = append(out, reqHeader[0], reqHeader[1], cmd, byte(len(params)))
	out = append(out, params...)
	return append(out, checksum(out))
}

func checksum(b []byte) byte {
	var s uint32
	for _, v := range b {
		s += uint32(v)
	}
	return byte(s & 0xFF)
}

// ParseResponses scans buf for complete, checksum-valid response frames. It returns the frames
// found and how many leading bytes were consumed; a trailing partial frame is left unconsumed
// so the caller can append more bytes and call again. Bytes that do not start a valid frame
// are skipped one at a time.
func ParseResponses(buf []byte) (frames []Frame, consumed int) {
	i := 0
	for i < len(buf) {
		if buf[i] != respHeader[0] {
			i++
			continue
		}
		if i+1 >= len(buf) {
			break // might be the start of a frame
		}
		if buf[i+1] != respHeader[1] {
			i++
			continue
		}
		if i+4 > len(buf) {
			break
		}
		n := int(buf[i+3])
		end := i + 4 + n
		if end+1 > len(buf) {
			break
		}
		if checksum(buf[i:end]) != buf[end] {
			i++
			continue
		}
		params := make([]byte, n)
		copy(params, buf[i+4:end])
		frames = append(frames, Frame{Cmd: buf[i+2], Params: params})
		i = end + 1
	}
	return frames, i
}

// Monitor is the CmdQueryMonitor payload.
type Monitor struct {
	ID        byte
	VoltageMV uint16
	CurrentMA uint16
	PowerMW   uint16
	TempRaw   uint16 // NTC ADC counts; see TemperatureC
	Status    byte
	AngleDeg  float64 // multi-turn angle
	Turns     int16
}

// TemperatureC converts the NTC reading using the vendor SDK's formula.
func (m Monitor) TemperatureC() float64 {
	adc := float64(m.TempRaw)
	if adc <= 0 || adc >= 4096 {
		return math.NaN()
	}
	return 1/(math.Log(adc/(4096-adc))/3435+1/298.15) - 273.15
}

// Executing reports whether the servo is still running a motion command.
func (m Monitor) Executing() bool { return m.Status&StatusExecuting != 0 }

// Faults returns the fault bits that are set (0 when healthy).
func (m Monitor) Faults() byte { return m.Status & StatusFaults }

// FaultString names the set fault bits.
func FaultString(status byte) string {
	names := []struct {
		bit  byte
		name string
	}{
		{StatusCommandError, "command-error"}, {StatusStall, "stall"}, {StatusOverVoltage, "over-voltage"},
		{StatusUnderVoltage, "under-voltage"}, {StatusOverCurrent, "over-current"}, {StatusOverPower, "over-power"},
		{StatusOverTemp, "over-temperature"},
	}
	out := ""
	for _, n := range names {
		if status&n.bit != 0 {
			if out != "" {
				out += ","
			}
			out += n.name
		}
	}
	return out
}

// DecodeMonitor decodes a CmdQueryMonitor response payload.
func DecodeMonitor(p []byte) (Monitor, error) {
	if len(p) < monitorLen {
		return Monitor{}, fmt.Errorf("monitor payload is %d bytes, want %d", len(p), monitorLen)
	}
	return Monitor{
		ID:        p[0],
		VoltageMV: binary.LittleEndian.Uint16(p[1:]),
		CurrentMA: binary.LittleEndian.Uint16(p[3:]),
		PowerMW:   binary.LittleEndian.Uint16(p[5:]),
		TempRaw:   binary.LittleEndian.Uint16(p[7:]),
		Status:    p[9],
		AngleDeg:  float64(int32(binary.LittleEndian.Uint32(p[10:]))) / 10,
		Turns:     int16(binary.LittleEndian.Uint16(p[14:])),
	}, nil
}

// MoveTarget is one servo's CmdSetAngleMTurnByInterval command: reach AngleDeg in Interval,
// ramping up over Accel and down over Decel, with the servo's power capped at PowerMW
// (0 = no cap).
type MoveTarget struct {
	ID       byte
	AngleDeg float64
	Interval time.Duration
	Accel    time.Duration
	Decel    time.Duration
	PowerMW  uint16
}

// Encode produces the 15-byte record used both standalone and inside a sync command.
func (t MoveTarget) Encode() ([]byte, error) {
	if math.Abs(t.AngleDeg) > MaxMTurnAngle || math.IsNaN(t.AngleDeg) {
		return nil, fmt.Errorf("servo %d: angle %.1f out of multi-turn range", t.ID, t.AngleDeg)
	}
	ms := func(d time.Duration, floor int64) uint64 {
		v := d.Milliseconds()
		if v < floor {
			v = floor
		}
		return uint64(v)
	}
	interval := ms(t.Interval, MinRampMs)
	if interval > math.MaxUint32 {
		return nil, fmt.Errorf("servo %d: interval %v too long", t.ID, t.Interval)
	}
	acc, dec := ms(t.Accel, MinRampMs), ms(t.Decel, MinRampMs)
	if acc > math.MaxUint16 || dec > math.MaxUint16 {
		return nil, fmt.Errorf("servo %d: ramp times %v/%v too long", t.ID, t.Accel, t.Decel)
	}
	if acc+dec > interval {
		// the servo needs the ramps to fit inside the move
		acc, dec = interval/2, interval/2
		if acc < MinRampMs {
			acc, dec = MinRampMs, MinRampMs
		}
	}
	out := make([]byte, mturnByIntLen)
	out[0] = t.ID
	binary.LittleEndian.PutUint32(out[1:], uint32(int32(math.Round(t.AngleDeg*10))))
	binary.LittleEndian.PutUint32(out[5:], uint32(interval))
	binary.LittleEndian.PutUint16(out[9:], uint16(acc))
	binary.LittleEndian.PutUint16(out[11:], uint16(dec))
	binary.LittleEndian.PutUint16(out[13:], t.PowerMW)
	return out, nil
}

// encodeSyncMove builds the CmdSync payload carrying one MoveTarget per servo.
func encodeSyncMove(targets []MoveTarget) ([]byte, error) {
	if len(targets) == 0 || syncHeaderLen+len(targets)*mturnByIntLen > maxParamLen {
		return nil, fmt.Errorf("sync move needs 1..%d targets, got %d", (maxParamLen-syncHeaderLen)/mturnByIntLen, len(targets))
	}
	out := []byte{CmdSetAngleMTurnByInterval, mturnByIntLen, byte(len(targets))}
	for _, t := range targets {
		rec, err := t.Encode()
		if err != nil {
			return nil, err
		}
		out = append(out, rec...)
	}
	return out, nil
}

// encodeSyncMonitor builds the CmdSync payload that asks each listed servo for its monitor frame.
func encodeSyncMonitor(ids []byte) ([]byte, error) {
	if len(ids) == 0 || syncHeaderLen+len(ids) > maxParamLen {
		return nil, fmt.Errorf("sync monitor needs 1..%d ids, got %d", maxParamLen-syncHeaderLen, len(ids))
	}
	out := []byte{CmdQueryMonitor, 1, byte(len(ids))}
	return append(out, ids...), nil
}

func encodeStop(id, mode byte, powerMW uint16) []byte {
	out := []byte{id, mode, 0, 0}
	binary.LittleEndian.PutUint16(out[2:], powerMW)
	return out
}
