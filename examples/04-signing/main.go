// A vehicle signs its link: a ground station with the key commands it, and one without has its commands dropped,
// unsigned, and waits for an answer that never comes. Both still read the vehicle's frames: signing authenticates,
// it does not encrypt.
//
// `go run ./examples/04-signing`.
package main

import (
	"context"
	"fmt"
	"log"
	"net"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/command"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/vehicle"
)

func main() {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	// A key shared by the vehicle and its ground station, set up beforehand, as by MAVLink's SETUP_SIGNING.
	key := [32]byte{'s', 'e', 'c', 'r', 'e', 't'}
	v := vehicle.New(vehicle.WithLink(
		mavlink.WithSigning(key, 0),
		mavlink.WithInvalid(func(err error) { fmt.Println("vehicle:", err) }),
	))
	arm := common.CommandLong{TargetSystem: 1, TargetComponent: 1, Command: common.MavCmdComponentArmDisarm, Param1: 1}

	// The ground station, signing on its link 1.
	gcs := connect(ctx, v, mavlink.WithSigning(key, 1))
	if err := command.Long(ctx, gcs, arm); err != nil {
		log.Fatal(err)
	}
	fmt.Printf("with the key: armed %t\n", v.Armed())
	_ = gcs.Close()

	disarm := arm
	disarm.Param1 = 0
	intruder := connect(ctx, v, mavlink.WithTimeout(500*time.Millisecond))
	err := command.Long(ctx, intruder, disarm)
	fmt.Printf("without: %v, armed %t\n", err, v.Armed())
	_ = intruder.Close()
}

// connect serves v over net.Pipe, until the Conn returned closes.
func connect(ctx context.Context, v *vehicle.Vehicle, options ...mavlink.Option) *mavlink.Conn {
	client, server := net.Pipe()
	go func() { _ = v.Serve(ctx, server) }()

	return mavlink.NewConn(client, common.Dialect, options...)
}
