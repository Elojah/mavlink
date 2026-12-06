package vehicle_test

import (
	"context"
	"errors"
	"io"
	"net"
	"sync"
	"testing"
	"testing/synctest"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/command"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/vehicle"
)

// Heartbeats at once, then every second, armed once armed.
func TestVehicle_Heartbeat(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		var (
			mu    sync.Mutex
			beats []common.Heartbeat
		)
		v := vehicle.New(vehicle.WithSystemID(7), vehicle.WithType(common.MavTypeGroundRover))
		conn := serve(t, v, mavlink.WithHandler(func(f *mavlink.Frame) {
			var hb common.Heartbeat
			if f.SystemID == 7 && f.ComponentID == 1 && f.Decode(&hb) == nil {
				mu.Lock()
				defer mu.Unlock()
				beats = append(beats, hb)
			}
		}))
		time.Sleep(1500 * time.Millisecond)
		arm := common.CommandLong{TargetSystem: 7, Command: common.MavCmdComponentArmDisarm, Param1: 1}
		if err := command.Long(t.Context(), conn, arm); err != nil {
			t.Fatal(err)
		}
		time.Sleep(time.Second)
		synctest.Wait()
		mu.Lock()
		defer mu.Unlock()
		if len(beats) != 3 {
			t.Fatalf("got %d heartbeats in 2.5s, want 3", len(beats))
		}
		for i, hb := range beats {
			armed := hb.BaseMode&common.MavModeFlagSafetyArmed != 0
			if hb.Type != common.MavTypeGroundRover || armed != (i == 2) || hb.MavlinkVersion != common.Version {
				t.Errorf("heartbeat %d: %+v", i, hb)
			}
		}
	})
}

// Requests for another system, or another component, are not answered.
func TestVehicle_Target(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		conn := serve(t, vehicle.New(), mavlink.WithTimeout(time.Second))
		for _, cmd := range []common.CommandLong{
			{TargetSystem: 2, TargetComponent: 1, Command: common.MavCmdComponentArmDisarm},
			{TargetSystem: 1, TargetComponent: 2, Command: common.MavCmdComponentArmDisarm},
		} {
			if err := command.Long(t.Context(), conn, cmd); !errors.Is(err, context.DeadlineExceeded) {
				t.Errorf("%d/%d: got %v, want a timeout", cmd.TargetSystem, cmd.TargetComponent, err)
			}
		}
	})
}

func TestVehicle_Serve(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		v := vehicle.New()
		ctx, cancel := context.WithCancel(t.Context())
		x, y := net.Pipe()
		served := make(chan error, 1)
		go func() { served <- v.Serve(ctx, y) }()
		go func() { _, _ = io.Copy(io.Discard, x) }()
		cancel()
		if err := <-served; err != nil {
			t.Errorf("canceled: got %v, want nil", err)
		}
		_ = x.Close()

		gcs, link := net.Pipe()
		go func() { served <- v.Serve(t.Context(), link) }()
		_ = gcs.Close()
		if err := <-served; !errors.Is(err, mavlink.ErrConnectionLost) {
			t.Errorf("closed: got %v, want the link lost", err)
		}
	})
}

// serve serves v over net.Pipe until the test ends, and returns a ground station's Conn to it.
func serve(tb testing.TB, v *vehicle.Vehicle, options ...mavlink.Option) *mavlink.Conn {
	tb.Helper()
	x, y := net.Pipe()
	ctx, cancel := context.WithCancel(context.Background())
	served := make(chan error, 1)
	go func() { served <- v.Serve(ctx, y) }()
	conn := mavlink.NewConn(x, common.Dialect, options...)
	tb.Cleanup(func() {
		cancel()
		<-served
		_ = conn.Close()
	})

	return conn
}
