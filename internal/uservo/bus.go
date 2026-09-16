package uservo

import (
	"context"
	"errors"
	"fmt"
	"io"
	"sync"
	"time"

	"go.bug.st/serial"
)

// Transport is the byte pipe a Bus talks over; serial.Port satisfies it.
type Transport interface {
	io.ReadWriteCloser
	ResetInputBuffer() error
}

// ErrTimeout is returned when the expected responses did not arrive in time.
var ErrTimeout = errors.New("uservo: response timeout")

// Bus is a goroutine-safe handle on one half-duplex servo bus. Every method takes the bus lock
// for the whole request/response exchange, so callers never interleave frames.
type Bus struct {
	mu      sync.Mutex
	port    Transport
	timeout time.Duration
	gap     time.Duration
	lastTx  time.Time
	rx      []byte
	scratch []byte
}

// DefaultBaud is what the Star Arm 102's servos ship at (bare servos default to 115200).
const DefaultBaud = 1_000_000

// readSlice bounds one Transport.Read so the response loop can check deadlines and ctx.
const readSlice = 5 * time.Millisecond

// defaultGap is the pause enforced between consecutive requests; the vendor recommends a few ms.
const defaultGap = 2 * time.Millisecond

// Open opens a serial port at 8N1 and wraps it in a Bus. timeout bounds each response wait.
func Open(path string, baud int, timeout time.Duration) (*Bus, error) {
	if baud <= 0 {
		baud = DefaultBaud
	}
	p, err := serial.Open(path, &serial.Mode{BaudRate: baud, DataBits: 8, Parity: serial.NoParity, StopBits: serial.OneStopBit})
	if err != nil {
		return nil, fmt.Errorf("open %s at %d baud: %w", path, baud, err)
	}
	if err := p.SetReadTimeout(readSlice); err != nil {
		p.Close()
		return nil, fmt.Errorf("set read timeout: %w", err)
	}
	return NewBus(p, timeout), nil
}

// NewBus wraps an already-open Transport. Reads on it must return within a few ms when no data
// is available (see readSlice) or response waits will overrun their deadline.
func NewBus(t Transport, timeout time.Duration) *Bus {
	if timeout <= 0 {
		timeout = 50 * time.Millisecond
	}
	return &Bus{port: t, timeout: timeout, gap: defaultGap, scratch: make([]byte, 256)}
}

// Close closes the underlying transport.
func (b *Bus) Close() error {
	b.mu.Lock()
	defer b.mu.Unlock()
	return b.port.Close()
}

// send writes one request. Caller holds b.mu.
func (b *Bus) send(cmd byte, params []byte) error {
	if wait := b.gap - time.Since(b.lastTx); wait > 0 {
		time.Sleep(wait)
	}
	if err := b.port.ResetInputBuffer(); err != nil {
		return fmt.Errorf("flush: %w", err)
	}
	b.rx = b.rx[:0]
	frame := EncodeRequest(cmd, params)
	if _, err := b.port.Write(frame); err != nil {
		return fmt.Errorf("write cmd 0x%02x: %w", cmd, err)
	}
	b.lastTx = time.Now()
	return nil
}

// collect reads until `want` frames with command `cmd` have arrived or the deadline passes.
// Caller holds b.mu. On timeout it returns what it has along with ErrTimeout.
func (b *Bus) collect(ctx context.Context, cmd byte, want int) ([]Frame, error) {
	deadline := time.Now().Add(b.timeout)
	var got []Frame
	for {
		if err := ctx.Err(); err != nil {
			return got, err
		}
		n, err := b.port.Read(b.scratch)
		if err != nil && !errors.Is(err, io.EOF) {
			return got, fmt.Errorf("read: %w", err)
		}
		if n > 0 {
			b.rx = append(b.rx, b.scratch[:n]...)
			frames, consumed := ParseResponses(b.rx)
			b.rx = b.rx[consumed:]
			for _, f := range frames {
				if f.Cmd == cmd {
					got = append(got, f)
				}
			}
			if len(got) >= want {
				return got, nil
			}
		}
		if time.Now().After(deadline) {
			return got, ErrTimeout
		}
	}
}

// Send issues a request that expects no reply (motion, stop, reset commands).
func (b *Bus) Send(ctx context.Context, cmd byte, params []byte) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	b.mu.Lock()
	defer b.mu.Unlock()
	return b.send(cmd, params)
}

// SendRaw writes an already-encoded request frame (see EncodeRequest) with no reply expected.
func (b *Bus) SendRaw(ctx context.Context, frame []byte) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	b.mu.Lock()
	defer b.mu.Unlock()
	if wait := b.gap - time.Since(b.lastTx); wait > 0 {
		time.Sleep(wait)
	}
	if err := b.port.ResetInputBuffer(); err != nil {
		return fmt.Errorf("flush: %w", err)
	}
	b.rx = b.rx[:0]
	if _, err := b.port.Write(frame); err != nil {
		return fmt.Errorf("write raw frame: %w", err)
	}
	b.lastTx = time.Now()
	return nil
}

// Transact issues a request and waits for `want` replies carrying the same command code.
func (b *Bus) Transact(ctx context.Context, cmd byte, params []byte, want int) ([]Frame, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	b.mu.Lock()
	defer b.mu.Unlock()
	if err := b.send(cmd, params); err != nil {
		return nil, err
	}
	return b.collect(ctx, cmd, want)
}

// Ping reports whether servo id answers.
func (b *Bus) Ping(ctx context.Context, id byte) (bool, error) {
	frames, err := b.Transact(ctx, CmdPing, []byte{id}, 1)
	if errors.Is(err, ErrTimeout) {
		return false, nil
	}
	if err != nil {
		return false, err
	}
	got, ok := frames[0].ID()
	return ok && got == id, nil
}

// Scan pings ids [0, maxID] and returns the ones that answered.
func (b *Bus) Scan(ctx context.Context, maxID byte) ([]byte, error) {
	var found []byte
	for id := 0; id <= int(maxID); id++ {
		ok, err := b.Ping(ctx, byte(id))
		if err != nil {
			return found, err
		}
		if ok {
			found = append(found, byte(id))
		}
	}
	return found, nil
}

// ReadData reads the data-table entry at addr.
func (b *Bus) ReadData(ctx context.Context, id, addr byte) ([]byte, error) {
	frames, err := b.Transact(ctx, CmdReadData, []byte{id, addr}, 1)
	if err != nil {
		return nil, fmt.Errorf("servo %d read addr %d: %w", id, addr, err)
	}
	p := frames[0].Params
	if len(p) < 2 || p[0] != id || p[1] != addr {
		return nil, fmt.Errorf("servo %d read addr %d: unexpected reply %x", id, addr, p)
	}
	return p[2:], nil
}

// WriteData writes a data-table entry. Most entries persist in the servo's flash; use sparingly.
func (b *Bus) WriteData(ctx context.Context, id, addr byte, data []byte) error {
	params := append([]byte{id, addr}, data...)
	frames, err := b.Transact(ctx, CmdWriteData, params, 1)
	if err != nil {
		return fmt.Errorf("servo %d write addr %d: %w", id, addr, err)
	}
	p := frames[0].Params
	if len(p) < 3 || p[0] != id || p[1] != addr {
		return fmt.Errorf("servo %d write addr %d: unexpected reply %x", id, addr, p)
	}
	return nil
}

// QueryMonitor reads one servo's voltage, current, power, temperature, status and angle.
func (b *Bus) QueryMonitor(ctx context.Context, id byte) (Monitor, error) {
	frames, err := b.Transact(ctx, CmdQueryMonitor, []byte{id}, 1)
	if err != nil {
		return Monitor{}, fmt.Errorf("servo %d monitor: %w", id, err)
	}
	m, err := DecodeMonitor(frames[0].Params)
	if err != nil {
		return Monitor{}, fmt.Errorf("servo %d monitor: %w", id, err)
	}
	if m.ID != id {
		return Monitor{}, fmt.Errorf("servo %d monitor: reply from servo %d", id, m.ID)
	}
	return m, nil
}

// SyncMonitor reads every listed servo's monitor frame in one bus exchange. The result is in
// the order of ids. A servo that does not answer makes the whole call fail.
func (b *Bus) SyncMonitor(ctx context.Context, ids []byte) ([]Monitor, error) {
	params, err := encodeSyncMonitor(ids)
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	b.mu.Lock()
	defer b.mu.Unlock()
	if err := b.send(CmdSync, params); err != nil {
		return nil, err
	}
	// The servos answer a sync-monitor request with ordinary monitor frames.
	frames, err := b.collect(ctx, CmdQueryMonitor, len(ids))
	if err != nil {
		if errors.Is(err, ErrTimeout) {
			return nil, fmt.Errorf("sync monitor: %d of %d servos answered: %w", len(frames), len(ids), err)
		}
		return nil, err
	}
	byID := make(map[byte]Monitor, len(frames))
	for _, f := range frames {
		m, err := DecodeMonitor(f.Params)
		if err != nil {
			return nil, fmt.Errorf("sync monitor: %w", err)
		}
		byID[m.ID] = m
	}
	out := make([]Monitor, len(ids))
	var missing []byte
	for i, id := range ids {
		m, ok := byID[id]
		if !ok {
			missing = append(missing, id)
			continue
		}
		out[i] = m
	}
	if len(missing) > 0 {
		return nil, fmt.Errorf("sync monitor: no reply from servo(s) %v", missing)
	}
	return out, nil
}

// QueryAngleMTurn reads a servo's multi-turn angle in degrees plus its turn count.
func (b *Bus) QueryAngleMTurn(ctx context.Context, id byte) (float64, int16, error) {
	frames, err := b.Transact(ctx, CmdQueryAngleMTurn, []byte{id}, 1)
	if err != nil {
		return 0, 0, fmt.Errorf("servo %d angle: %w", id, err)
	}
	p := frames[0].Params
	if len(p) < 7 || p[0] != id {
		return 0, 0, fmt.Errorf("servo %d angle: unexpected reply %x", id, p)
	}
	angle := float64(int32(uint32(p[1])|uint32(p[2])<<8|uint32(p[3])<<16|uint32(p[4])<<24)) / 10
	turns := int16(uint16(p[5]) | uint16(p[6])<<8)
	return angle, turns, nil
}

// Move commands one servo (CmdSetAngleMTurnByInterval). No reply is expected.
func (b *Bus) Move(ctx context.Context, t MoveTarget) error {
	rec, err := t.Encode()
	if err != nil {
		return err
	}
	return b.Send(ctx, CmdSetAngleMTurnByInterval, rec)
}

// SyncMove commands several servos in one frame so they start together.
func (b *Bus) SyncMove(ctx context.Context, targets []MoveTarget) error {
	params, err := encodeSyncMove(targets)
	if err != nil {
		return err
	}
	return b.Send(ctx, CmdSync, params)
}

// Stop halts a servo's current motion in the given mode: StopRelease (torque off), StopHold
// (hold position with up to powerMW) or StopDamping. Use BroadcastID for every servo.
func (b *Bus) Stop(ctx context.Context, id, mode byte, powerMW uint16) error {
	return b.Send(ctx, CmdStopOnControlMode, encodeStop(id, mode, powerMW))
}

// ResetMultiTurnAngle re-bases the multi-turn angle into a single turn. The servo must be
// released (torque off) first or the command is ignored.
func (b *Bus) ResetMultiTurnAngle(ctx context.Context, id byte) error {
	return b.Send(ctx, CmdResetMultiTurnAngle, []byte{id})
}
