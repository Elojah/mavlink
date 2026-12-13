package main

import (
	"context"
	"crypto/sha256"
	"encoding/json"
	"net"
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
	"github.com/elojah/mavlink/vehicle"
)

// newVehicle returns a vehicle with an integer parameter and a float one.
func newVehicle(options ...vehicle.Option) *vehicle.Vehicle {
	return vehicle.New(append([]vehicle.Option{
		vehicle.WithParam("BATT_CAPACITY", 5000, ardupilotmega.MavParamTypeInt32),
		vehicle.WithParam("BATT_LOW_VOLT", 10.5, ardupilotmega.MavParamTypeReal32),
	}, options...)...)
}

// asks sends each request, and checks its answer.
func (c *conn) asks(steps ...[2]string) {
	c.t.Helper()
	for _, step := range steps {
		if got := c.ask(step[0]); got != step[1] {
			c.t.Errorf("%q: got %q, want %q", step[0], got, step[1])
		}
	}
}

func TestRun_TCP(t *testing.T) {
	t.Parallel()
	v := newVehicle()
	path, _ := start(t, "tcp:"+serveVehicle(t, v, false))
	c := dial(t, path)
	c.asks(
		[2]string{"get 1:1 BATT_CAPACITY", "ok 5000 MAV_PARAM_TYPE_INT32"},
		// The type, unknown, read first.
		[2]string{"set 1:1 0 BATT_LOW_VOLT 11.25", "ok 11.25 MAV_PARAM_TYPE_REAL32"},
		[2]string{"set 1:1 0 BATT_CAPACITY 5200 MAV_PARAM_TYPE_INT32", "ok 5200 MAV_PARAM_TYPE_INT32"},
		[2]string{"get 1:1 BATT_FOO", "err param: BATT_FOO: does not exist"},
		[2]string{"cmd 1:1 0 MAV_CMD_COMPONENT_ARM_DISARM 1", "ok MAV_RESULT_ACCEPTED"},
	)
	if !v.Armed() {
		t.Error("the vehicle is not armed")
	}
	if got, _ := v.Param("BATT_LOW_VOLT"); got != 11.25 {
		t.Errorf("BATT_LOW_VOLT is %v, want 11.25", got)
	}
	c.asks(
		[2]string{"cmd 1:1 0 MAV_CMD_NAV_TAKEOFF", "ok MAV_RESULT_UNSUPPORTED"},
		[2]string{"cmd 1:1 0 400 0", "ok MAV_RESULT_ACCEPTED"},
		[2]string{"bogus", `err unknown request "bogus": want sub, get, set or cmd`},
		[2]string{"", "err empty request: want sub, get, set or cmd"},
		[2]string{"get 1 BATT_CAPACITY", `err invalid TARGET "1": want SYS:COMP, each 0, any, to 255`},
		[2]string{"sub 1:1 json HEARTBEAT", "ok"},
	)
	if v.Armed() {
		t.Error("the vehicle is still armed")
	}

	// The vehicle's heartbeat, within a second.
	m := c.message()
	object, ok := strings.CutPrefix(m, "msg T 1:1 HEARTBEAT ")
	var heartbeat map[string]any
	if !ok || json.Unmarshal([]byte(object), &heartbeat) != nil || heartbeat["type"] != "MAV_TYPE_QUADROTOR" {
		t.Errorf("got %q, want the vehicle's HEARTBEAT", m)
	}
}

// Messages go to each connection subscribed to them, from their target, once, in the format of its first subscription.
func TestRun_Sub(t *testing.T) {
	t.Parallel()
	a := newAutopilot(t)
	path, _ := start(t, "--heartbeat", "0", "tcp:"+a.address)
	link, _ := a.accept(t)
	text, js := dial(t, path), dial(t, path)
	text.asks([2]string{"sub 1:1 text ATTITUDE STATUSTEXT", "ok"})
	js.asks([2]string{"sub 0:0 json ATTITUDE", "ok"}, [2]string{"sub 1:0 text ATTITUDE", "ok"})

	send(t, link, 1, 1, &ardupilotmega.Attitude{TimeBootMs: 1, Roll: 0.5})
	send(t, link, 2, 1, &ardupilotmega.Attitude{TimeBootMs: 2})
	send(t, link, 1, 1, &ardupilotmega.Statustext{Severity: ardupilotmega.MavSeverityInfo, Text: `say "hi"`})
	for _, want := range []string{
		"msg T 1:1 ATTITUDE time_boot_ms=1 roll=0.5 pitch=0 yaw=0 rollspeed=0 pitchspeed=0 yawspeed=0",
		`msg T 1:1 STATUSTEXT severity=MAV_SEVERITY_INFO text="say \"hi\"" id=0 chunk_seq=0`,
	} {
		if got := text.message(); got != want {
			t.Errorf("text:\ngot  %s\nwant %s", got, want)
		}
	}
	for _, want := range []string{
		`msg T 1:1 ATTITUDE {"time_boot_ms":1,"roll":0.5,"pitch":0,"yaw":0,"rollspeed":0,"pitchspeed":0,"yawspeed":0}`,
		`msg T 2:1 ATTITUDE {"time_boot_ms":2,"roll":0,"pitch":0,"yaw":0,"rollspeed":0,"pitchspeed":0,"yawspeed":0}`,
	} {
		if got := js.message(); got != want {
			t.Errorf("json:\ngot  %s\nwant %s", got, want)
		}
	}
	// Answers come after the messages queued before them.
	text.asks([2]string{"sub 1:1 text UNKNOWN_MESSAGE", `err unknown message "UNKNOWN_MESSAGE": want one of ardupilotmega, such as HEARTBEAT`})
}

// A link lost is opened again, and a request waits for it.
func TestRun_Reconnect(t *testing.T) {
	t.Parallel()
	address := serveVehicle(t, newVehicle(), true)
	path, stderr := start(t, "-t", "3s", "tcp:"+address)
	// The first link is closed at once: once lost, a request waits for the second, a second later.
	for deadline := time.Now().Add(wait); !strings.Contains(stderr.String(), " lost: "); {
		if time.Now().After(deadline) {
			t.Fatalf("the link is not lost: %q", stderr.String())
		}
		time.Sleep(10 * time.Millisecond)
	}
	c := dial(t, path)
	c.asks([2]string{"get 1:1 BATT_CAPACITY", "ok 5000 MAV_PARAM_TYPE_INT32"})
	for _, want := range []string{
		"mavlinkd: link to tcp:" + address + " lost: ", "; opening it again in 1s\n",
		"mavlinkd: link to tcp:" + address + " up again\n",
	} {
		if !strings.Contains(stderr.String(), want) {
			t.Errorf("stderr %q, want %q", stderr.String(), want)
		}
	}
}

// A command not acknowledged goes again, its confirmation one more, and a parameter set too, up to RETRIES times.
func TestRun_Retries(t *testing.T) {
	t.Parallel()
	a := newAutopilot(t)
	path, _ := start(t, "--heartbeat", "0", "-t", "300ms", "tcp:"+a.address)
	link, frames := a.accept(t)
	// The autopilot acknowledges the second time, until the link closes, at the end.
	w := mavlink.NewWriter(link, ardupilotmega.Dialect, mavlink.WithSystemID(1), mavlink.WithComponentID(1))
	go func() {
		for r := range frames {
			if cmd, ok := r.m.(*ardupilotmega.CommandLong); ok && cmd.Command == ardupilotmega.MavCmdComponentArmDisarm &&
				cmd.Confirmation == 1 {
				_ = w.Write(&ardupilotmega.CommandAck{
					Command: cmd.Command, Result: ardupilotmega.MavResultAccepted, TargetSystem: r.system,
					TargetComponent: r.component,
				})
			}
		}
	}()
	c := dial(t, path)
	c.asks(
		[2]string{"cmd 1:1 2 MAV_CMD_COMPONENT_ARM_DISARM 1", "ok MAV_RESULT_ACCEPTED"},
		[2]string{"cmd 1:1 1 MAV_CMD_NAV_TAKEOFF", "err no answer within 300ms, sent 2 times: context deadline exceeded"},
		[2]string{"set 1:1 0 BATT_X 1 MAV_PARAM_TYPE_REAL32", "err no answer within 300ms: context deadline exceeded"},
	)
}

// A link signed with the key of the passphrase in --signing-key-file: frames unsigned, or signed with another key, are
// dropped.
func TestRun_Signing(t *testing.T) {
	t.Parallel()
	dir := t.TempDir()
	good, bad := filepath.Join(dir, "good"), filepath.Join(dir, "bad")
	if os.WriteFile(good, []byte("secret\n"), 0o600) != nil || os.WriteFile(bad, []byte("guess\r\n"), 0o600) != nil {
		t.Fatal("cannot write the key files")
	}
	for _, tt := range []struct {
		args []string
		want string
	}{
		{[]string{"--signing-key-file", good}, "ok 5000 MAV_PARAM_TYPE_INT32"},
		{[]string{"--signing-key-file", bad}, "err no answer within 300ms: context deadline exceeded"},
		{nil, "err no answer within 300ms: context deadline exceeded"},
	} {
		v := newVehicle(vehicle.WithLink(mavlink.WithSigning(sha256.Sum256([]byte("secret")), 1)))
		path, _ := start(t, append(tt.args, "-t", "300ms", "tcp:"+serveVehicle(t, v, false))...)
		dial(t, path).asks([2]string{"get 1:1 BATT_CAPACITY", tt.want})
	}
}

// UDP both ways: sending to a vehicle listening, which answers us, and listening for one sending to us.
func TestRun_UDP(t *testing.T) {
	t.Parallel()
	v := newVehicle()
	ctx, cancel := context.WithCancel(context.Background())
	t.Cleanup(cancel)

	socket, err := mavlink.ListenUDP("127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	served := make(chan error, 1)
	go func() { served <- v.Serve(ctx, socket) }()
	path, _ := start(t, "udpout:"+socket.Addr().String())
	dial(t, path).asks([2]string{"get 1:1 BATT_CAPACITY", "ok 5000 MAV_PARAM_TYPE_INT32"})

	// A port free a moment ago, for the daemon to listen on.
	var lc net.ListenConfig
	probe, err := lc.ListenPacket(t.Context(), "udp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	address := probe.LocalAddr().String()
	_ = probe.Close()
	path, _ = start(t, "udp:"+address)
	var dialer net.Dialer
	link, err := dialer.DialContext(t.Context(), "udp", address)
	if err != nil {
		t.Fatal(err)
	}
	// The daemon answers who sent last, so not before the vehicle's first heartbeat.
	c := dial(t, path)
	c.asks([2]string{"sub 2:1 text HEARTBEAT", "ok"})
	other := newVehicle(vehicle.WithSystemID(2))
	go func() { served <- other.Serve(ctx, link) }()
	c.message()
	c.asks([2]string{"get 2:1 BATT_CAPACITY", "ok 5000 MAV_PARAM_TYPE_INT32"})

	cancel()
	for range 2 {
		if err := <-served; err != nil {
			t.Errorf("Serve returned %v", err)
		}
	}
}

func TestRun_Usage(t *testing.T) {
	t.Parallel()
	for _, tt := range []struct {
		args []string
		want string
	}{
		{nil, "missing LINK"},
		{[]string{"tcp:a:1", "tcp:b:2"}, `unexpected operand "tcp:b:2"`},
		{[]string{"localhost"}, `invalid LINK "localhost"`},
		{[]string{"tcp:localhost"}, `invalid LINK "tcp:localhost": want tcp:HOST:PORT`},
		{[]string{"udpout::14550"}, `invalid LINK "udpout::14550": want udpout:HOST:PORT`},
		{[]string{"udp:14550"}, `invalid LINK "udp:14550": want udp:[HOST]:PORT`},
		{[]string{"-b", "57600", "tcp:localhost:5760"}, "--baud is for a serial port"},
		{[]string{"-b", "12345", "/dev/ttyACM0"}, "invalid baud rate 12345"},
		{[]string{"--system", "0", "tcp:localhost:5760"}, "invalid system 0"},
		{[]string{"--component", "0", "tcp:localhost:5760"}, "invalid component 0"},
		{[]string{"--system", "256", "tcp:localhost:5760"}, `invalid argument "256" for "--system"`},
		{[]string{"-q", "0", "tcp:localhost:5760"}, "invalid queue 0"},
		{[]string{"--heartbeat", "-1s", "tcp:localhost:5760"}, "invalid heartbeat -1s"},
		{[]string{"-t", "-1s", "tcp:localhost:5760"}, "invalid timeout -1s"},
		{[]string{"-s", "", "tcp:localhost:5760"}, "empty socket path"},
	} {
		code, stdout, stderr := runWith(t.Context(), tt.args...)
		if code != exitUsage || stdout != "" || !strings.HasPrefix(stderr, "mavlinkd: ") ||
			!strings.Contains(stderr, tt.want) || !strings.HasSuffix(stderr, "Try 'mavlinkd --help' for more information.\n") {
			t.Errorf("%q: got %d, %q, %q, want %d and %q", tt.args, code, stdout, stderr, exitUsage, tt.want)
		}
	}
}

func TestRun_Failure(t *testing.T) {
	t.Parallel()
	missing := filepath.Join(t.TempDir(), "missing")
	for _, tt := range []struct {
		args []string
		want string
	}{
		{[]string{missing}, "mavlinkd: open " + missing + ": no such file or directory\n"},
		{
			[]string{"--signing-key-file", missing, "tcp:localhost:5760"},
			"mavlinkd: open " + missing + ": no such file or directory\n",
		},
	} {
		code, stdout, stderr := runWith(t.Context(), append([]string{"-s", socketPath(t)}, tt.args...)...)
		if code != exitFailure || stdout != "" || stderr != tt.want {
			t.Errorf("%q: got %d, %q, %q, want %d and %q", tt.args, code, stdout, stderr, exitFailure, tt.want)
		}
	}
}

func TestRun_Help(t *testing.T) {
	t.Parallel()
	for _, args := range [][]string{{"--help"}, {"--version"}} {
		code, stdout, stderr := runWith(t.Context(), args...)
		if code != exitOK || stdout == "" || stderr != "" {
			t.Errorf("%q: got %d, %q, %q", args, code, stdout, stderr)
		}
	}
}

// A daemon still listening keeps its socket.
func TestRun_Listening(t *testing.T) {
	t.Parallel()
	path, _ := start(t, "--heartbeat", "0", "tcp:"+newAutopilot(t).address)
	ctx, cancel := context.WithTimeout(t.Context(), wait)
	defer cancel()
	code, _, stderr := runWith(ctx, "-s", path, "tcp:127.0.0.1:1")
	if code != exitFailure || stderr != "mavlinkd: another daemon listens on the socket: "+path+"\n" {
		t.Errorf("got %d, %q", code, stderr)
	}
	if _, err := os.Stat(path); err != nil {
		t.Errorf("the socket is gone: %v", err)
	}
}
