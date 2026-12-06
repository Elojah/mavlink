// A stream of frames, as recorded from a serial line, with noise between them and a frame corrupted: a Reader finds
// each frame whole, and drops the rest.
//
// `go run ./examples/05-stream`.
package main

import (
	"bytes"
	"errors"
	"fmt"
	"io"
	"log"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

func main() {
	var line bytes.Buffer
	w := mavlink.NewWriter(&line, common.Dialect, mavlink.WithSystemID(1), mavlink.WithComponentID(1))
	write := func(m mavlink.Message) {
		if err := w.Write(m); err != nil {
			log.Fatal(err)
		}
	}
	write(&common.Heartbeat{Type: common.MavTypeQuadrotor, Autopilot: common.MavAutopilotPx4})
	line.Write([]byte{0x00, 0xFD, 0x09, 0x55}) // noise, with a start of frame
	write(&common.Attitude{TimeBootMs: 1000, Roll: 0.1, Pitch: -0.05, Yaw: 1.5})
	n := line.Len()
	write(&common.VfrHud{Groundspeed: 12, Alt: 50})
	line.Bytes()[n+12] ^= 0x01 // a bit flipped in its payload
	write(&common.Statustext{Severity: common.MavSeverityWarning, Text: "Low battery"})
	// MAVLink 1 frames may come on the same line.
	w = mavlink.NewWriter(&line, common.Dialect, mavlink.WithSystemID(1), mavlink.WithVersion(mavlink.V1))
	write(&common.SysStatus{VoltageBattery: 11100, BatteryRemaining: 15})

	r := mavlink.NewReader(&line, common.Dialect)
	dropped := 0
	for {
		f, err := r.Read()
		if errors.Is(err, mavlink.ErrInvalidFrame) {
			dropped++

			continue
		}
		if errors.Is(err, io.EOF) {
			break
		}
		if err != nil {
			log.Fatal(err)
		}
		m, err := f.Message()
		if err != nil {
			log.Fatal(err)
		}
		fmt.Printf("v%d #%d from %d/%d, %d bytes: %s\n", f.Version, f.Sequence, f.SystemID, f.ComponentID,
			len(f.Payload), describe(m))
	}
	fmt.Printf("dropped: %d\n", dropped)
}

// describe returns what m says, in short.
func describe(m mavlink.Message) string {
	switch m := m.(type) {
	case *common.Heartbeat:
		return fmt.Sprintf("HEARTBEAT %s, %s", m.Type, m.Autopilot)
	case *common.Attitude:
		return fmt.Sprintf("ATTITUDE roll %.2f, pitch %.2f, yaw %.2f", m.Roll, m.Pitch, m.Yaw)
	case *common.Statustext:
		return fmt.Sprintf("STATUSTEXT %s %q", m.Severity, m.Text)
	case *common.SysStatus:
		return fmt.Sprintf("SYS_STATUS %d mV, %d%%", m.VoltageBattery, m.BatteryRemaining)
	default:
		return fmt.Sprintf("%T", m)
	}
}
