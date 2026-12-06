// A ground station connects to a vehicle, in process over net.Pipe as it would over UDP or a serial port, and waits
// for its heartbeat, which says what it is, and whether it is armed.
//
// `go run ./examples/01-heartbeat`.
package main

import (
	"context"
	"fmt"
	"log"
	"net"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/vehicle"
)

func main() {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	client, server := net.Pipe()

	// A ground station sends its own heartbeat each second, as every MAVLink component must.
	gcs := mavlink.NewConn(client, common.Dialect, mavlink.WithHeartbeat(time.Second, &common.Heartbeat{
		Type: common.MavTypeGcs, Autopilot: common.MavAutopilotInvalid, MavlinkVersion: common.Version,
	}))
	defer func() { _ = gcs.Close() }()
	// Watched before the vehicle starts, so that its first heartbeat cannot come before.
	var (
		hb   common.Heartbeat
		from uint8
	)
	w := gcs.Watch(func(f *mavlink.Frame) bool {
		from = f.SystemID

		return f.Decode(&hb) == nil
	})
	defer w.Stop()

	v := vehicle.New(vehicle.WithSystemID(3), vehicle.WithType(common.MavTypeFixedWing))
	go func() { _ = v.Serve(ctx, server) }()

	if err := w.Wait(ctx); err != nil {
		log.Fatal(err)
	}
	fmt.Printf("system %d: %s, %s, %s\n", from, hb.Type, hb.Autopilot, hb.SystemStatus)
	fmt.Printf("mode: %s\n", hb.BaseMode)
}
