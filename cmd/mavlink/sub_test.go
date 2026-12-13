package main

import (
	"context"
	"slices"
	"strings"
	"testing"
	"time"
)

// Two messages, as mavlinkd writes them.
const (
	heartbeat = "msg 2026-12-12T16:42:04.123Z 1:1 HEARTBEAT type=MAV_TYPE_QUADROTOR custom_mode=4"
	attitude  = `msg 2026-12-12T16:42:04.200Z 1:1 ATTITUDE {"time_boot_ms":1,"roll":0.5}`
)

func TestSub(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		args    []string
		request string
		stdout  string
	}{
		{[]string{"-c", "2", "HEARTBEAT", "ATTITUDE"}, "sub 1:1 text HEARTBEAT ATTITUDE",
			"type=MAV_TYPE_QUADROTOR custom_mode=4\n" + `{"time_boot_ms":1,"roll":0.5}` + "\n"},
		{[]string{"--time", "-p", "-c", "1", "--json", "--target", "2", "HEARTBEAT"}, "sub 2:1 json HEARTBEAT",
			"2026-12-12T16:42:04.123Z HEARTBEAT type=MAV_TYPE_QUADROTOR custom_mode=4\n"},
		{[]string{"-pc2", "--target", "0:0", "HEARTBEAT"}, "sub 0:0 text HEARTBEAT",
			"HEARTBEAT type=MAV_TYPE_QUADROTOR custom_mode=4\n" + `ATTITUDE {"time_boot_ms":1,"roll":0.5}` + "\n"},
	} {
		t.Run(strings.Join(tc.args, " "), func(t *testing.T) {
			t.Parallel()
			// A message may come before the answer.
			f := newFake(t, func(string) string { return heartbeat + "\nok\n" + attitude })
			code, stdout, stderr := runWith(t, nil, append([]string{"sub", "-s", f.path}, tc.args...)...)
			if code != exitOK || stdout != tc.stdout || stderr != "" {
				t.Errorf("got %d, stdout %q, stderr %q, want %d and %q", code, stdout, stderr, exitOK, tc.stdout)
			}
			if got := f.got(); !slices.Equal(got, []string{tc.request}) {
				t.Errorf("mavlinkd got %q, want %q", got, tc.request)
			}
		})
	}
}

// --rate asks each message's interval, in µs, after subscribing: a refusal is reported, and the messages still come.
func TestSub_Rate(t *testing.T) {
	t.Parallel()
	f := newFake(t, func(request string) string {
		switch {
		case strings.HasPrefix(request, "sub "):
			return "ok"
		case strings.Contains(request, " MAV_CMD_SET_MESSAGE_INTERVAL 0 "):
			return "ok MAV_RESULT_ACCEPTED"
		default:
			return "ok MAV_RESULT_UNSUPPORTED\n" + heartbeat
		}
	})
	code, stdout, stderr := runWith(t, nil, "sub", "-s", f.path, "--rate", "3", "-c", "1", "HEARTBEAT", "ATTITUDE")
	if code != exitFailure || stdout != "type=MAV_TYPE_QUADROTOR custom_mode=4\n" ||
		stderr != "mavlink sub: rate of ATTITUDE: MAV_RESULT_UNSUPPORTED\n" {
		t.Errorf("got %d, stdout %q, stderr %q", code, stdout, stderr)
	}
	want := []string{
		"sub 1:1 text HEARTBEAT ATTITUDE",
		"cmd 1:1 0 MAV_CMD_SET_MESSAGE_INTERVAL 0 333333", "cmd 1:1 0 MAV_CMD_SET_MESSAGE_INTERVAL 30 333333",
	}
	if got := f.got(); !slices.Equal(got, want) {
		t.Errorf("mavlinkd got %q, want %q", got, want)
	}
}

// Once mavlinkd went away, sub subscribes again, and asks the rate again: a vehicle may have restarted.
func TestSub_Again(t *testing.T) {
	t.Parallel()
	rated := 0
	f := newFake(t, func(request string) string {
		if strings.HasPrefix(request, "sub ") {
			return "ok"
		}
		if rated++; rated == 1 {
			return "ok MAV_RESULT_ACCEPTED\n" + heartbeat + "\ndrop 3" + hangUp
		}

		return "ok MAV_RESULT_ACCEPTED\n" + heartbeat
	})
	code, stdout, stderr := runWith(t, nil, "sub", "-s", f.path, "--rate", "1", "-c", "2", "HEARTBEAT")
	want := "mavlink sub: mavlinkd dropped 3 messages: they came faster than read\n" +
		"mavlink sub: mavlinkd closed the connection; subscribing again every 1s\nmavlink sub: subscribed again\n"
	if code != exitFailure || stdout != strings.Repeat("type=MAV_TYPE_QUADROTOR custom_mode=4\n", 2) || stderr != want {
		t.Errorf("got %d, stdout %q, stderr %q, want %q", code, stdout, stderr, want)
	}
	request := []string{"sub 1:1 text HEARTBEAT", "cmd 1:1 0 MAV_CMD_SET_MESSAGE_INTERVAL 0 1000000"}
	if got := f.got(); !slices.Equal(got, append(request, request...)) {
		t.Errorf("mavlinkd got %q", got)
	}
}

// Subscribing fails at first: mavlinkd is not there, or refuses.
func TestSub_Failed(t *testing.T) {
	t.Parallel()
	f := newFake(t, func(string) string { return "err no, for a test" })
	code, stdout, stderr := runWith(t, nil, "sub", "-s", f.path, "HEARTBEAT")
	if code != exitFailure || stdout != "" || stderr != "mavlink sub: no, for a test\n" {
		t.Errorf("got %d, stdout %q, stderr %q", code, stdout, stderr)
	}

	code, _, stderr = runWith(t, nil, "sub", "-s", socketPath(t), "HEARTBEAT")
	if code != exitFailure || !strings.Contains(stderr, "no such file or directory") {
		t.Errorf("without mavlinkd: got %d, %q", code, stderr)
	}
}

// A signal ends sub, subscribed, with 0.
func TestSub_Stopped(t *testing.T) {
	t.Parallel()
	f := newFake(t, func(string) string { return "ok" })
	ctx, cancel := context.WithTimeout(t.Context(), 100*time.Millisecond)
	defer cancel()
	if code, stdout, stderr := runContext(ctx, "sub", "-s", f.path, "HEARTBEAT"); code != exitOK || stdout != "" ||
		stderr != "" {
		t.Errorf("got %d, stdout %q, stderr %q", code, stdout, stderr)
	}
}

func TestSub_Usage(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		args []string
		want string
	}{
		{nil, "missing MESSAGE"},
		{[]string{"HEARTBEET"}, `unknown message "HEARTBEET": want one of ardupilotmega's`},
		{[]string{"--rate", "-1", "HEARTBEAT"}, "invalid rate -1"},
		{[]string{"--rate", "2000000", "HEARTBEAT"}, "invalid rate 2e+06: want 1000000 at most"},
		{[]string{"-c", "-1", "HEARTBEAT"}, "invalid count -1"},
		{[]string{"--target", "1:x", "HEARTBEAT"}, `invalid target "1:x"`},
		{[]string{"--target", "256", "HEARTBEAT"}, `invalid target "256"`},
	} {
		code, stdout, stderr := runWith(t, nil, append([]string{"sub", "-s", socketPath(t)}, tc.args...)...)
		if code != exitUsage || stdout != "" || !strings.HasPrefix(stderr, "mavlink sub: ") ||
			!strings.Contains(stderr, tc.want) || !strings.HasSuffix(stderr, "Try 'mavlink sub --help' for more information.\n") {
			t.Errorf("%q: got %d, %q, %q, want %d and %q", tc.args, code, stdout, stderr, exitUsage, tc.want)
		}
	}
}
