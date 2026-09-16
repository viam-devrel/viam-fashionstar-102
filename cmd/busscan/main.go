// Command busscan finds Fashion Star servos on a UART bus and prints their state. It only
// sends query commands and never moves anything.
//
//	go run ./cmd/busscan -port /dev/ttyUSB0 -baud 1000000
package main

import (
	"context"
	"flag"
	"fmt"
	"os"
	"time"

	"fashionstar/internal/uservo"
)

func main() {
	port := flag.String("port", "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0", "serial device of the UC-01 adapter")
	baud := flag.Int("baud", uservo.DefaultBaud, "baud rate (arm servos: 1000000, bare servos: 115200)")
	maxID := flag.Int("max-id", 31, "highest servo id to ping")
	flag.Parse()

	bus, err := uservo.Open(*port, *baud, 50*time.Millisecond)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	defer bus.Close()
	ctx := context.Background()

	ids, err := bus.Scan(ctx, byte(*maxID))
	if err != nil {
		fmt.Fprintln(os.Stderr, "scan:", err)
		os.Exit(1)
	}
	fmt.Printf("%s @ %d baud: %d servo(s) answered: %v\n", *port, *baud, len(ids), ids)
	if len(ids) == 0 {
		fmt.Println("nothing answered. Is the 12 V supply plugged into the UC-01? Bare servos default to 115200 baud.")
		return
	}
	fmt.Printf("%3s %9s %6s %7s %6s %7s %6s  %-8s %s\n", "id", "angle", "turns", "volts", "mA", "mW", "temp", "status", "baud/pwrOn/limSw/limA/limB")
	for _, id := range ids {
		m, err := bus.QueryMonitor(ctx, id)
		if err != nil {
			fmt.Printf("%3d  monitor error: %v\n", id, err)
			continue
		}
		regs := ""
		for _, addr := range []byte{uservo.AddrBaudCode, uservo.AddrPowerOnTorque, uservo.AddrAngleLimitSwitch, uservo.AddrAngleLimitA, uservo.AddrAngleLimitB} {
			d, err := bus.ReadData(ctx, id, addr)
			switch {
			case err != nil:
				regs += " ?"
			case len(d) == 1:
				regs += fmt.Sprintf(" %d", d[0])
			case len(d) >= 2:
				regs += fmt.Sprintf(" %.1f", float64(int16(uint16(d[0])|uint16(d[1])<<8))/10)
			}
		}
		fault := uservo.FaultString(m.Faults())
		if fault == "" {
			fault = "ok"
		}
		fmt.Printf("%3d %+9.1f %6d %7.2f %6d %7d %6.1f  %-8s%s\n", m.ID, m.AngleDeg, m.Turns, float64(m.VoltageMV)/1000, m.CurrentMA, m.PowerMW, m.TemperatureC(), fault, regs)
	}

	// One synchronized read of every servo: this is the exchange the arm uses for JointPositions.
	const rounds = 20
	start := time.Now()
	var mons []uservo.Monitor
	for i := 0; i < rounds; i++ {
		if mons, err = bus.SyncMonitor(ctx, ids); err != nil {
			fmt.Println("sync monitor:", err)
			return
		}
	}
	per := time.Since(start) / rounds
	angles := make([]string, len(mons))
	for i, m := range mons {
		angles[i] = fmt.Sprintf("%d:%+.1f", m.ID, m.AngleDeg)
	}
	fmt.Printf("sync monitor of %d servos: %v per read (%.0f Hz) -> %v\n", len(ids), per.Round(100*time.Microsecond), 1/per.Seconds(), angles)
}
