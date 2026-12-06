//go:build !tinygo

package mavlink_test

import (
	"net"
	"testing"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

func TestDial_TCP(t *testing.T) {
	t.Parallel()
	var lc net.ListenConfig
	l, err := lc.Listen(t.Context(), "tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	defer func() { _ = l.Close() }()
	received := make(chan uint32, 1)
	go func() {
		conn, err := l.Accept()
		if err != nil {
			return
		}
		mavlink.NewConn(conn, common.Dialect, mavlink.WithHandler(func(f *mavlink.Frame) { received <- f.MessageID }))
	}()
	c, err := mavlink.Dial(t.Context(), "tcp", l.Addr().String(), common.Dialect)
	if err != nil {
		t.Fatal(err)
	}
	defer func() { _ = c.Close() }()
	if err := c.Send(t.Context(), &common.Attitude{}); err != nil {
		t.Fatal(err)
	}
	if id := <-received; id != 30 {
		t.Errorf("got message %d, want ATTITUDE (30)", id)
	}
}

// A ground station listens on UDP, and answers whoever sent to it last: nobody, at first.
func TestListenUDP(t *testing.T) {
	t.Parallel()
	server, err := mavlink.ListenUDP("127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	atGCS := make(chan uint32, 1)
	gcs := mavlink.NewConn(server, common.Dialect, mavlink.WithHandler(func(f *mavlink.Frame) { atGCS <- f.MessageID }))
	defer func() { _ = gcs.Close() }()
	if err := gcs.Send(t.Context(), &heartbeat); err != nil {
		t.Fatalf("before any peer: got %v, want it dropped", err)
	}

	atVehicle := make(chan uint32, 1)
	vehicle, err := mavlink.Dial(t.Context(), "udp", server.Addr().String(), common.Dialect, mavlink.WithSystemID(1),
		mavlink.WithHandler(func(f *mavlink.Frame) { atVehicle <- f.MessageID }))
	if err != nil {
		t.Fatal(err)
	}
	defer func() { _ = vehicle.Close() }()
	if err := vehicle.Send(t.Context(), &heartbeat); err != nil {
		t.Fatal(err)
	}
	if id := <-atGCS; id != 0 {
		t.Errorf("at the ground station: got message %d, want HEARTBEAT", id)
	}
	if err := gcs.Send(t.Context(), &common.CommandLong{TargetSystem: 1}); err != nil {
		t.Fatal(err)
	}
	if id := <-atVehicle; id != 76 {
		t.Errorf("at the vehicle: got message %d, want COMMAND_LONG (76)", id)
	}
}
