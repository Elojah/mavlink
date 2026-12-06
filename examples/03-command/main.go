// A ground station sends commands to a vehicle, and waits for each acknowledgment: one arms it, one it refuses, and
// one it does not support.
//
// `go run ./examples/03-command`.
package main

import (
	"context"
	"errors"
	"fmt"
	"net"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/command"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/vehicle"
)

func main() {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	// The vehicle refuses to change mode while armed.
	var v *vehicle.Vehicle
	v = vehicle.New(vehicle.WithCommand(common.MavCmdDoSetMode, func(common.CommandLong) common.MavResult {
		if v.Armed() {
			return common.MavResultDenied
		}

		return common.MavResultAccepted
	}))
	client, server := net.Pipe()
	go func() { _ = v.Serve(ctx, server) }()
	conn := mavlink.NewConn(client, common.Dialect)
	defer func() { _ = conn.Close() }()

	for _, cmd := range []common.CommandLong{
		{TargetSystem: 1, TargetComponent: 1, Command: common.MavCmdComponentArmDisarm, Param1: 1},
		{TargetSystem: 1, TargetComponent: 1, Command: common.MavCmdDoSetMode, Param1: 1, Param2: 4},
		{TargetSystem: 1, TargetComponent: 1, Command: common.MavCmdNavTakeoff, Param7: 10},
	} {
		err := command.Long(ctx, conn, cmd)
		switch {
		case err == nil:
			fmt.Printf("%s: accepted\n", cmd.Command)
		case errors.Is(err, command.ErrDenied):
			fmt.Printf("%s: denied\n", cmd.Command)
		default:
			fmt.Println(err)
		}
	}
	fmt.Printf("armed: %t\n", v.Armed())
}
