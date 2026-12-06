// A ground station lists a vehicle's parameters, sets one, and reads it back: the parameter protocol, over net.Pipe.
//
// `go run ./examples/02-params`.
package main

import (
	"context"
	"fmt"
	"log"
	"net"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/param"
	"github.com/elojah/mavlink/vehicle"
)

func main() {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	v := vehicle.New(
		vehicle.WithParam("BATT_CAPACITY", 5200, common.MavParamTypeReal32),
		vehicle.WithParam("SYSID_THISMAV", 1, common.MavParamTypeUint8),
		vehicle.WithParam("WPNAV_SPEED", 500, common.MavParamTypeReal32),
	)
	client, server := net.Pipe()
	go func() { _ = v.Serve(ctx, server) }()
	conn := mavlink.NewConn(client, common.Dialect)
	defer func() { _ = conn.Close() }()

	params, err := param.List(ctx, conn, 1, 1)
	if err != nil {
		log.Fatal(err)
	}
	for _, p := range params {
		fmt.Printf("%d/%d %s = %v (%s)\n", p.Index+1, p.Count, p.Name, p.Value, p.Type)
	}

	p, err := param.Set(ctx, conn, 1, 1, "BATT_CAPACITY", 3300, common.MavParamTypeReal32)
	if err != nil {
		log.Fatal(err)
	}
	fmt.Printf("set %s = %v\n", p.Name, p.Value)
	if p, err = param.Read(ctx, conn, 1, 1, "BATT_CAPACITY"); err != nil {
		log.Fatal(err)
	}
	fmt.Printf("read %s = %v\n", p.Name, p.Value)

	// A parameter the vehicle does not have: it answers PARAM_ERROR.
	_, err = param.Read(ctx, conn, 1, 1, "BATT_CAPACTY")
	fmt.Println(err)
}
