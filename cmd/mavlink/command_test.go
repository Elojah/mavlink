package main

import (
	"slices"
	"strings"
	"testing"
	"time"
)

// vehicleCommands answers as mavlinkd does for a vehicle arming, refusing to take off, and not answering the rest.
func vehicleCommands(request string) string {
	switch fields := strings.Fields(request); fields[3] {
	case "MAV_CMD_COMPONENT_ARM_DISARM", "400":
		return "ok MAV_RESULT_ACCEPTED"
	case "MAV_CMD_NAV_TAKEOFF":
		return "ok MAV_RESULT_DENIED"
	default:
		return "err no answer within 2s, sent 4 times: context deadline exceeded"
	}
}

func TestCommand(t *testing.T) {
	t.Parallel()
	now := time.Now().UTC().Format(time.RFC3339)
	for _, tc := range []struct {
		args     []string
		stdin    string
		code     int
		stdout   string
		stderr   string
		requests []string
	}{
		{
			[]string{"MAV_CMD_COMPONENT_ARM_DISARM", "1"}, "", exitOK, "MAV_RESULT_ACCEPTED\n", "",
			[]string{"cmd 1:1 0 MAV_CMD_COMPONENT_ARM_DISARM 1"},
		},
		{
			[]string{"--target", "3", "--retries", "3", "400", "0", "21196"}, "", exitOK, "MAV_RESULT_ACCEPTED\n", "",
			[]string{"cmd 3:1 3 400 0 21196"},
		},
		// Refused: the result is written, and the command fails.
		{
			[]string{"MAV_CMD_NAV_TAKEOFF", "0", "0", "0", "NaN", "0", "0", "10"}, "", exitFailure, "MAV_RESULT_DENIED\n",
			"mavlink command: MAV_CMD_NAV_TAKEOFF: MAV_RESULT_DENIED\n",
			[]string{"cmd 1:1 0 MAV_CMD_NAV_TAKEOFF 0 0 0 NaN 0 0 10"},
		},
		// Not acknowledged: nothing is written.
		{
			[]string{"MAV_CMD_DO_AUX_FUNCTION", "7", "2"}, "", exitFailure, "",
			"mavlink command: no answer within 2s, sent 4 times: context deadline exceeded\n",
			[]string{"cmd 1:1 0 MAV_CMD_DO_AUX_FUNCTION 7 2"},
		},
		// Each line's command, after its time: one too late is skipped; one unknown, or without a time, reported; one
		// with only a time ignored.
		{
			[]string{"-lp", "--retries", "3", "--max-delay", "5s"},
			now + " MAV_CMD_COMPONENT_ARM_DISARM 1\n2000-01-01T00:00:00Z MAV_CMD_COMPONENT_ARM_DISARM 0\n" +
				now + " MAV_CMD_FOO\n\n" + now + "\n",
			exitFailure, now + " MAV_CMD_COMPONENT_ARM_DISARM 1 MAV_RESULT_ACCEPTED\n",
			"mavlink command: skipped 1 line, more than 5s late\nmavlink command: line \"" + now + " MAV_CMD_FOO\": " +
				"unknown command \"MAV_CMD_FOO\": want a MAV_CMD, such as MAV_CMD_COMPONENT_ARM_DISARM, or its number\n" +
				"mavlink command: line \"\": no time first, for --max-delay: want RFC 3339, as alarm ring writes\n",
			[]string{"cmd 1:1 3 MAV_CMD_COMPONENT_ARM_DISARM 1"},
		},
		// A line without a time is a command too, without --max-delay.
		{
			[]string{"-l"}, "MAV_CMD_NAV_TAKEOFF\n", exitFailure, "MAV_RESULT_DENIED\n",
			"mavlink command: MAV_CMD_NAV_TAKEOFF: MAV_RESULT_DENIED\n", []string{"cmd 1:1 0 MAV_CMD_NAV_TAKEOFF"},
		},
		// The command given, once per line.
		{
			[]string{"-l", "400", "1"}, "a\nb\n", exitOK, "MAV_RESULT_ACCEPTED\nMAV_RESULT_ACCEPTED\n", "",
			[]string{"cmd 1:1 0 400 1", "cmd 1:1 0 400 1"},
		},
	} {
		t.Run(strings.Join(tc.args, " "), func(t *testing.T) {
			t.Parallel()
			f := newFake(t, vehicleCommands)
			code, stdout, stderr := runWith(t, strings.NewReader(tc.stdin), append([]string{"command", "-s", f.path}, tc.args...)...)
			if code != tc.code || stdout != tc.stdout || stderr != tc.stderr {
				t.Errorf("got %d, stdout %q, stderr %q, want %d, %q and %q", code, stdout, stderr, tc.code, tc.stdout, tc.stderr)
			}
			if got := f.got(); !slices.Equal(got, tc.requests) {
				t.Errorf("mavlinkd got %q, want %q", got, tc.requests)
			}
		})
	}
}

// A reader that stopped ends the command, without a failure.
func TestCommand_Stdout(t *testing.T) {
	t.Parallel()
	f := newFake(t, vehicleCommands)
	var stdout failing
	var stderr syncBuffer
	code := run(t.Context(), []string{"command", "-l", "-s", f.path, "400", "1"},
		env{stdin: strings.NewReader("a\nb\nc\n"), stdout: &stdout, stderr: &stderr})
	if code != exitOK || stdout.writes != 1 || stderr.String() != "" {
		t.Errorf("got %d, %d writes, stderr %q, want %d and 1 write", code, stdout.writes, stderr.String(), exitOK)
	}
}

func TestCommand_Usage(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		args []string
		want string
	}{
		{nil, "missing COMMAND, without --lines"},
		{[]string{"MAV_CMD_FOO"}, `unknown command "MAV_CMD_FOO": want a MAV_CMD`},
		{[]string{"MAV_CMD_DO_AUX_FUNCTION_SWITCH_LEVEL_HIGH"}, `unknown command "MAV_CMD_DO_AUX_FUNCTION_SWITCH_LEVEL_HIGH"`},
		{[]string{"65536"}, `unknown command "65536"`},
		{[]string{"400", "1", "2", "3", "4", "5", "6", "7", "8"}, "8 params: want 7 at most"},
		{[]string{"400", "x"}, `invalid param 1 "x": want a number`},
		{[]string{"-p", "400"}, "--prefix needs --lines"},
		{[]string{"--max-delay", "1s", "400"}, "--max-delay needs --lines"},
		{[]string{"-l", "--max-delay", "-1s"}, "invalid --max-delay -1s"},
	} {
		code, stdout, stderr := runWith(t, nil, append([]string{"command", "-s", socketPath(t)}, tc.args...)...)
		if code != exitUsage || stdout != "" || !strings.HasPrefix(stderr, "mavlink command: ") ||
			!strings.Contains(stderr, tc.want) || !strings.HasSuffix(stderr, "Try 'mavlink command --help' for more information.\n") {
			t.Errorf("%q: got %d, %q, %q, want %d and %q", tc.args, code, stdout, stderr, exitUsage, tc.want)
		}
	}
}
