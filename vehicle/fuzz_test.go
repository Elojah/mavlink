package vehicle_test

import (
	"bytes"
	"context"
	"net"
	"testing"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/vehicle"
)

// FuzzVehicle checks that a Vehicle serves any bytes without panicking, and ends once the link closes.
func FuzzVehicle(f *testing.F) {
	var b bytes.Buffer
	w := mavlink.NewWriter(&b, common.Dialect)
	for _, m := range []mavlink.Message{
		&common.ParamRequestList{TargetSystem: 1, TargetComponent: 1},
		&common.ParamRequestRead{TargetSystem: 1, ParamIndex: -1, ParamId: "A"},
		&common.ParamRequestRead{TargetSystem: 1, ParamIndex: 3},
		&common.ParamSet{TargetSystem: 1, ParamId: "A", ParamValue: 2},
		&common.CommandLong{TargetSystem: 1, Command: common.MavCmdComponentArmDisarm, Param1: 1},
		&common.CommandInt{TargetSystem: 1, Command: common.MavCmdDoReposition},
	} {
		if err := w.Write(m); err != nil {
			f.Fatal(err)
		}
		f.Add(bytes.Clone(b.Bytes()))
		b.Reset()
	}
	f.Fuzz(func(t *testing.T, in []byte) {
		v := vehicle.New(vehicle.WithParam("A", 1, common.MavParamTypeReal32))
		client, server := net.Pipe()
		ctx, cancel := context.WithTimeout(t.Context(), time.Second)
		defer cancel()
		served := make(chan error, 1)
		go func() { served <- v.Serve(ctx, server) }()
		go func() {
			var buf [512]byte
			for {
				if _, err := client.Read(buf[:]); err != nil {
					return
				}
			}
		}()
		_, _ = client.Write(in)
		_ = client.Close()
		<-served
	})
}
