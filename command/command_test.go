package command_test

import (
	"context"
	"errors"
	"net"
	"testing"
	"testing/synctest"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/command"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/vehicle"
)

func TestLong(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		v := vehicle.New(vehicle.WithCommand(common.MavCmdDoSetMode, func(common.CommandLong) common.MavResult {
			return common.MavResultTemporarilyRejected
		}))
		conn := serve(t, v)
		arm := common.CommandLong{TargetSystem: 1, TargetComponent: 1, Command: common.MavCmdComponentArmDisarm, Param1: 1}
		if err := command.Long(t.Context(), conn, arm); err != nil || !v.Armed() {
			t.Fatalf("arm: got %v, armed %t", err, v.Armed())
		}
		for _, tt := range []struct {
			cmd  common.CommandLong
			want error
		}{
			{common.CommandLong{TargetSystem: 1, Command: common.MavCmdComponentArmDisarm, Param1: 2}, command.ErrDenied},
			{common.CommandLong{TargetSystem: 1, Command: common.MavCmdDoSetMode}, command.ErrTemporarilyRejected},
			{common.CommandLong{TargetSystem: 1, Command: common.MavCmdNavTakeoff}, command.ErrUnsupported},
		} {
			err := command.Long(t.Context(), conn, tt.cmd)
			var re *command.ResultError
			if !errors.Is(err, tt.want) || !errors.As(err, &re) || re.Command != tt.cmd.Command {
				t.Errorf("%s: got %v, want %v", tt.cmd.Command, err, tt.want)
			}
		}
	})
}

func TestInt(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		var got common.CommandLong
		v := vehicle.New(vehicle.WithCommand(common.MavCmdDoReposition, func(c common.CommandLong) common.MavResult {
			got = c

			return common.MavResultAccepted
		}))
		conn := serve(t, v)
		cmd := common.CommandInt{TargetSystem: 1, Command: common.MavCmdDoReposition, X: 473977420, Y: 85455940, Z: 50}
		if err := command.Int(t.Context(), conn, cmd); err != nil {
			t.Fatal(err)
		}
		if got.Param5 != 473977420 || got.Param7 != 50 {
			t.Errorf("got %+v", got)
		}
	})
}

// MAV_RESULT_IN_PROGRESS keeps waiting, and acknowledgments for another command, or another ground station, are not
// this one's.
func TestLong_Acks(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		x, y := net.Pipe()
		var autopilot *mavlink.Conn
		autopilot = mavlink.NewConn(y, common.Dialect, mavlink.WithSystemID(1), mavlink.WithComponentID(1),
			mavlink.WithHandler(func(f *mavlink.Frame) {
				var c common.CommandLong
				if f.Decode(&c) != nil {
					return
				}
				go func() {
					for _, ack := range []common.CommandAck{
						{Command: c.Command, Result: common.MavResultDenied, TargetSystem: 200},
						{Command: common.MavCmdNavLand, Result: common.MavResultDenied},
						{Command: c.Command, Result: common.MavResultInProgress, Progress: 50},
						{Command: c.Command, Result: common.MavResultAccepted, TargetSystem: f.SystemID},
					} {
						time.Sleep(time.Second)
						_ = autopilot.Send(context.Background(), &ack)
					}
				}()
			}))
		conn := mavlink.NewConn(x, common.Dialect)
		t.Cleanup(func() {
			_ = conn.Close()
			_ = autopilot.Close()
		})
		start := time.Now()
		err := command.Long(t.Context(), conn, common.CommandLong{TargetSystem: 1, Command: common.MavCmdPreflightCalibration})
		if err != nil || time.Since(start) != 4*time.Second {
			t.Errorf("got %v after %v, want the fourth acknowledgment", err, time.Since(start))
		}
	})
}

func TestLong_Timeout(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		conn := serve(t, vehicle.New(), mavlink.WithTimeout(time.Second))
		err := command.Long(t.Context(), conn, common.CommandLong{TargetSystem: 2, Command: common.MavCmdNavTakeoff})
		if !errors.Is(err, context.DeadlineExceeded) {
			t.Errorf("for a system not there: got %v, want a timeout", err)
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
