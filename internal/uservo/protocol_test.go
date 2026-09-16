package uservo

import (
	"bytes"
	"context"
	"encoding/binary"
	"errors"
	"sync"
	"testing"
	"time"
)

// Frames below were captured from a Star Arm 102-LD on 2026-09-16.
func TestEncodeRequestPing(t *testing.T) {
	got := EncodeRequest(CmdPing, []byte{0})
	want := []byte{0x12, 0x4C, 0x01, 0x01, 0x00, 0x60}
	if !bytes.Equal(got, want) {
		t.Fatalf("ping id0 = % x, want % x", got, want)
	}
	if got := EncodeRequest(CmdPing, []byte{0xFE}); got[len(got)-1] != 0x5E {
		t.Fatalf("ping id254 checksum = %02x, want 5e", got[len(got)-1])
	}
}

func respFrame(cmd byte, params []byte) []byte {
	f := append([]byte{0x05, 0x1C, cmd, byte(len(params))}, params...)
	return append(f, checksum(f))
}

func TestParseResponses(t *testing.T) {
	ping := respFrame(CmdPing, []byte{3})
	buf := append([]byte{0xAA, 0x05}, ping...) // junk, then a lone header byte, then a frame
	buf = append(buf, ping[:4]...)             // trailing partial frame
	frames, consumed := ParseResponses(buf)
	if len(frames) != 1 || frames[0].Cmd != CmdPing || frames[0].Params[0] != 3 {
		t.Fatalf("frames = %+v", frames)
	}
	if consumed != 2+len(ping) {
		t.Fatalf("consumed = %d, want %d (partial frame must stay)", consumed, 2+len(ping))
	}
	bad := append([]byte{}, ping...)
	bad[len(bad)-1] ^= 0xFF
	if f, _ := ParseResponses(bad); len(f) != 0 {
		t.Fatalf("accepted bad checksum: %+v", f)
	}
}

func monitorPayload(id byte, mv, ma, mw, temp uint16, status byte, angleDeg float64, turns int16) []byte {
	p := make([]byte, 16)
	p[0] = id
	binary.LittleEndian.PutUint16(p[1:], mv)
	binary.LittleEndian.PutUint16(p[3:], ma)
	binary.LittleEndian.PutUint16(p[5:], mw)
	binary.LittleEndian.PutUint16(p[7:], temp)
	p[9] = status
	binary.LittleEndian.PutUint32(p[10:], uint32(int32(angleDeg*10)))
	binary.LittleEndian.PutUint16(p[14:], uint16(turns))
	return p
}

func TestDecodeMonitor(t *testing.T) {
	m, err := DecodeMonitor(monitorPayload(0, 11900, 30, 357, 2048, StatusExecuting|StatusStall, -97.1, -1))
	if err != nil {
		t.Fatal(err)
	}
	if m.ID != 0 || m.VoltageMV != 11900 || m.CurrentMA != 30 || m.PowerMW != 357 || m.Turns != -1 {
		t.Fatalf("decoded %+v", m)
	}
	if m.AngleDeg != -97.1 {
		t.Fatalf("angle = %v, want -97.1", m.AngleDeg)
	}
	if !m.Executing() || m.Faults() != StatusStall || FaultString(m.Status) != "stall" {
		t.Fatalf("status decode wrong: %+v", m)
	}
	// ADC mid-scale is 25 C by the NTC formula's definition (R = R25).
	if c := m.TemperatureC(); c < 24.9 || c > 25.1 {
		t.Fatalf("temp = %v, want 25", c)
	}
	if _, err := DecodeMonitor(make([]byte, 10)); err == nil {
		t.Fatal("short payload accepted")
	}
}

func TestMoveTargetEncode(t *testing.T) {
	rec, err := MoveTarget{ID: 2, AngleDeg: -12.35, Interval: 1500 * time.Millisecond, Accel: 300 * time.Millisecond, Decel: 300 * time.Millisecond, PowerMW: 4000}.Encode()
	if err != nil {
		t.Fatal(err)
	}
	if len(rec) != 15 || rec[0] != 2 {
		t.Fatalf("record = % x", rec)
	}
	if got := int32(binary.LittleEndian.Uint32(rec[1:])); got != -124 { // rounds to 0.1 deg
		t.Fatalf("angle field = %d, want -124", got)
	}
	if binary.LittleEndian.Uint32(rec[5:]) != 1500 || binary.LittleEndian.Uint16(rec[9:]) != 300 ||
		binary.LittleEndian.Uint16(rec[11:]) != 300 || binary.LittleEndian.Uint16(rec[13:]) != 4000 {
		t.Fatalf("timing/power fields wrong: % x", rec)
	}
	// ramps that do not fit are shrunk into the interval, and the interval floor applies
	rec, _ = MoveTarget{ID: 0, Interval: 10 * time.Millisecond, Accel: time.Second, Decel: time.Second}.Encode()
	if binary.LittleEndian.Uint32(rec[5:]) != MinRampMs || binary.LittleEndian.Uint16(rec[9:]) != MinRampMs {
		t.Fatalf("ramp clamp wrong: % x", rec)
	}
	if _, err := (MoveTarget{AngleDeg: 1e7}).Encode(); err == nil {
		t.Fatal("out-of-range angle accepted")
	}

	sync, err := encodeSyncMove([]MoveTarget{{ID: 0}, {ID: 1}})
	if err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(sync[:3], []byte{CmdSetAngleMTurnByInterval, 15, 2}) || len(sync) != 3+30 {
		t.Fatalf("sync header = % x (len %d)", sync[:3], len(sync))
	}
	mon, _ := encodeSyncMonitor([]byte{0, 1, 2})
	if !bytes.Equal(mon, []byte{CmdQueryMonitor, 1, 3, 0, 1, 2}) {
		t.Fatalf("sync monitor = % x", mon)
	}
	if !bytes.Equal(encodeStop(BroadcastID, StopRelease, 0), []byte{0xFF, 0x10, 0, 0}) {
		t.Fatal("stop encoding wrong")
	}
}

// fakePort scripts replies: for each request command it returns the queued response bytes.
type fakePort struct {
	mu      sync.Mutex
	replies map[byte][][]byte // per request cmd, FIFO of raw reply byte strings
	pending []byte
	writes  [][]byte
}

func (f *fakePort) Write(p []byte) (int, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.writes = append(f.writes, append([]byte{}, p...))
	if q := f.replies[p[2]]; len(q) > 0 {
		f.pending = append(f.pending, q[0]...)
		f.replies[p[2]] = q[1:]
	}
	return len(p), nil
}

func (f *fakePort) Read(p []byte) (int, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	if len(f.pending) == 0 {
		time.Sleep(time.Millisecond)
		return 0, nil
	}
	n := copy(p, f.pending)
	f.pending = f.pending[n:]
	return n, nil
}
func (f *fakePort) ResetInputBuffer() error { f.mu.Lock(); f.pending = nil; f.mu.Unlock(); return nil }
func (f *fakePort) Close() error            { return nil }

func TestBusPingAndTimeout(t *testing.T) {
	fp := &fakePort{replies: map[byte][][]byte{CmdPing: {respFrame(CmdPing, []byte{5})}}}
	b := NewBus(fp, 30*time.Millisecond)
	b.gap = 0
	ctx := context.Background()
	ok, err := b.Ping(ctx, 5)
	if err != nil || !ok {
		t.Fatalf("ping = %v, %v", ok, err)
	}
	ok, err = b.Ping(ctx, 6) // nothing queued: silent servo
	if err != nil || ok {
		t.Fatalf("silent ping = %v, %v; want false, nil", ok, err)
	}
	if _, err := b.QueryMonitor(ctx, 1); !errors.Is(err, ErrTimeout) {
		t.Fatalf("monitor without reply: %v, want ErrTimeout", err)
	}
}

func TestBusSyncMonitor(t *testing.T) {
	reply := append(respFrame(CmdQueryMonitor, monitorPayload(0, 12000, 30, 360, 2048, 0, 10, 0)),
		respFrame(CmdQueryMonitor, monitorPayload(1, 11900, 31, 359, 2048, 0, -20.5, -1))...)
	fp := &fakePort{replies: map[byte][][]byte{CmdSync: {reply, reply[:len(reply)/2]}}}
	b := NewBus(fp, 30*time.Millisecond)
	b.gap = 0
	ctx := context.Background()
	mons, err := b.SyncMonitor(ctx, []byte{1, 0})
	if err != nil {
		t.Fatal(err)
	}
	if len(mons) != 2 || mons[0].ID != 1 || mons[1].ID != 0 || mons[0].AngleDeg != -20.5 || mons[1].AngleDeg != 10 {
		t.Fatalf("mons = %+v (order must follow ids)", mons)
	}
	if !bytes.Equal(fp.writes[0], EncodeRequest(CmdSync, []byte{CmdQueryMonitor, 1, 2, 1, 0})) {
		t.Fatalf("request = % x", fp.writes[0])
	}
	// second call: only servo 0 answers -> error naming the missing one
	if _, err := b.SyncMonitor(ctx, []byte{1, 0}); err == nil {
		t.Fatal("partial sync monitor accepted")
	}
}

func TestBusMoveWritesSyncFrame(t *testing.T) {
	fp := &fakePort{replies: map[byte][][]byte{}}
	b := NewBus(fp, 10*time.Millisecond)
	b.gap = 0
	err := b.SyncMove(context.Background(), []MoveTarget{{ID: 0, AngleDeg: 1, Interval: time.Second}, {ID: 1, AngleDeg: -1, Interval: time.Second}})
	if err != nil {
		t.Fatal(err)
	}
	w := fp.writes[0]
	if w[2] != CmdSync || w[3] != 3+30 || w[4] != CmdSetAngleMTurnByInterval {
		t.Fatalf("sync move frame = % x", w)
	}
	if err := b.Stop(context.Background(), 3, StopHold, 2000); err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(fp.writes[1], EncodeRequest(CmdStopOnControlMode, []byte{3, 0x11, 0xD0, 0x07})) {
		t.Fatalf("stop frame = % x", fp.writes[1])
	}
}
