package mavlink_test

import (
	"encoding/hex"
	"net"
	"strings"
	"sync"
	"testing"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

// inbox keeps the frames a handler receives, decoded.
type inbox struct {
	mu       sync.Mutex
	messages []mavlink.Message
}

// heartbeat is a quadrotor's, the payload of frame A in frame_test.go.
var heartbeat = common.Heartbeat{
	Type:           common.MavTypeQuadrotor,
	Autopilot:      common.MavAutopilotArdupilotmega,
	BaseMode:       common.MavModeFlagCustomModeEnabled | common.MavModeFlagStabilizeEnabled | common.MavModeFlagManualInputEnabled,
	CustomMode:     4,
	SystemStatus:   common.MavStateStandby,
	MavlinkVersion: common.Version,
}

// frame returns the bytes hex spells, spaces aside.
func frame(s string) []byte {
	b, err := hex.DecodeString(strings.ReplaceAll(s, " ", ""))
	if err != nil {
		panic(err)
	}

	return b
}

// pipe returns two Conns of common's messages over net.Pipe, until the test ends.
func pipe(tb testing.TB, a, b []mavlink.Option) (*mavlink.Conn, *mavlink.Conn) {
	tb.Helper()
	x, y := net.Pipe()
	ca, cb := mavlink.NewConn(x, common.Dialect, a...), mavlink.NewConn(y, common.Dialect, b...)
	tb.Cleanup(func() {
		_ = ca.Close()
		_ = cb.Close()
	})

	return ca, cb
}

// handler returns a handler keeping each frame's message in in.
func (in *inbox) handler() mavlink.Option {
	return mavlink.WithHandler(func(f *mavlink.Frame) {
		m, err := f.Message()
		if err != nil {
			panic(err)
		}
		in.mu.Lock()
		defer in.mu.Unlock()
		in.messages = append(in.messages, m)
	})
}

// got returns the messages received so far.
func (in *inbox) got() []mavlink.Message {
	in.mu.Lock()
	defer in.mu.Unlock()

	return append([]mavlink.Message(nil), in.messages...)
}
