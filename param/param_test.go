package param_test

import (
	"context"
	"errors"
	"net"
	"reflect"
	"testing"
	"testing/synctest"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/param"
	"github.com/elojah/mavlink/vehicle"
)

func newVehicle() *vehicle.Vehicle {
	return vehicle.New(
		vehicle.WithParam("BATT_CAPACITY", 5200, common.MavParamTypeReal32),
		vehicle.WithParam("SYSID_THISMAV", 1, common.MavParamTypeUint8),
		vehicle.WithParam("WPNAV_SPEED", 500, common.MavParamTypeReal32),
	)
}

func TestList(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		conn := serve(t, newVehicle())
		got, err := param.List(t.Context(), conn, 1, 1)
		if err != nil {
			t.Fatal(err)
		}
		want := []param.Param{
			{Name: "BATT_CAPACITY", Value: 5200, Type: common.MavParamTypeReal32, Index: 0, Count: 3},
			{Name: "SYSID_THISMAV", Value: 1, Type: common.MavParamTypeUint8, Index: 1, Count: 3},
			{Name: "WPNAV_SPEED", Value: 500, Type: common.MavParamTypeReal32, Index: 2, Count: 3},
		}
		if !reflect.DeepEqual(got, want) {
			t.Errorf("got %+v, want %+v", got, want)
		}
	})
}

func TestRead(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		conn := serve(t, newVehicle())
		p, err := param.Read(t.Context(), conn, 1, 1, "WPNAV_SPEED")
		if err != nil || p.Value != 500 || p.Index != 2 {
			t.Errorf("by name: got %+v, %v", p, err)
		}
		p, err = param.ReadIndex(t.Context(), conn, 1, 1, 1)
		if err != nil || p.Name != "SYSID_THISMAV" {
			t.Errorf("by index: got %+v, %v", p, err)
		}
		_, err = param.Read(t.Context(), conn, 1, 1, "NOPE")
		var pe *param.Error
		if !errors.Is(err, param.ErrDoesNotExist) || !errors.As(err, &pe) || pe.Name != "NOPE" {
			t.Errorf("missing: got %v, want ErrDoesNotExist", err)
		}
		if _, err = param.ReadIndex(t.Context(), conn, 1, 1, 3); !errors.Is(err, param.ErrDoesNotExist) {
			t.Errorf("past the last: got %v, want ErrDoesNotExist", err)
		}
		if _, err = param.ReadIndex(t.Context(), conn, 1, 1, 32768); !errors.Is(err, mavlink.ErrInvalidRequest) {
			t.Errorf("past int16: got %v, want an invalid request", err)
		}
	})
}

func TestSet(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		v := newVehicle()
		conn := serve(t, v)
		p, err := param.Set(t.Context(), conn, 1, 1, "BATT_CAPACITY", 3300, common.MavParamTypeReal32)
		if err != nil || p.Value != 3300 {
			t.Errorf("got %+v, %v", p, err)
		}
		if got, _ := v.Param("BATT_CAPACITY"); got != 3300 {
			t.Errorf("vehicle has %v", got)
		}
		if _, err := param.Set(t.Context(), conn, 1, 1, "NOPE", 1, common.MavParamTypeReal32); !errors.Is(err, param.ErrDoesNotExist) {
			t.Errorf("missing: got %v, want ErrDoesNotExist", err)
		}
	})
}

// A component whose answer at index 1 of 4 is lost, the others 3s apart: List waits a turn of 5s, which brings index 0,
// another, which brings 2 and 3, then a third, which brings none. It returns those that came, and that missing.
func TestList_Incomplete(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		x, y := net.Pipe()
		var autopilot *mavlink.Conn
		autopilot = mavlink.NewConn(y, common.Dialect, mavlink.WithSystemID(1), mavlink.WithComponentID(1),
			mavlink.WithHandler(func(f *mavlink.Frame) {
				if f.MessageID != 21 {
					return
				}
				go func() {
					for _, i := range []uint16{0, 2, 3} {
						time.Sleep(3 * time.Second) // under the timeout from one to the next
						_ = autopilot.Send(context.Background(), &common.ParamValue{ParamId: "P", ParamIndex: i, ParamCount: 4})
					}
				}()
			}))
		conn := mavlink.NewConn(x, common.Dialect, mavlink.WithTimeout(5*time.Second))
		t.Cleanup(func() {
			_ = conn.Close()
			_ = autopilot.Close()
		})
		start := time.Now()
		got, err := param.List(t.Context(), conn, 1, 1)
		var le *param.ListError
		if !errors.Is(err, param.ErrIncomplete) || !errors.Is(err, context.DeadlineExceeded) || !errors.As(err, &le) {
			t.Fatalf("got %v, want an incomplete list", err)
		}
		if !reflect.DeepEqual(le.Missing, []uint16{1}) || len(got) != 3 || time.Since(start) != 15*time.Second {
			t.Errorf("got %d, missing %v, after %v, want 3, missing [1], after 15s", len(got), le.Missing,
				time.Since(start))
		}
	})
}

// serve serves v over net.Pipe until the test ends, and returns a ground station's Conn to it.
func serve(tb testing.TB, v *vehicle.Vehicle) *mavlink.Conn {
	tb.Helper()
	x, y := net.Pipe()
	ctx, cancel := context.WithCancel(context.Background())
	served := make(chan error, 1)
	go func() { served <- v.Serve(ctx, y) }()
	conn := mavlink.NewConn(x, common.Dialect)
	tb.Cleanup(func() {
		cancel()
		<-served
		_ = conn.Close()
	})

	return conn
}
