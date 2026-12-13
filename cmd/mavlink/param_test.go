package main

import (
	"slices"
	"strings"
	"testing"
	"time"
)

// vehicleParams answers get and set as mavlinkd does for a vehicle holding A, an integer, and B, a float, which takes
// no value of more than 3 characters, sending back the one it holds.
func vehicleParams(request string) string {
	fields := strings.Fields(request)
	if fields[0] == "get" {
		switch fields[2] {
		case "A":
			return "ok 5000 MAV_PARAM_TYPE_INT32"
		case "B":
			return "ok 10.5 MAV_PARAM_TYPE_REAL32"
		default:
			return "err param: " + fields[2] + ": does not exist"
		}
	}
	name, value := fields[3], fields[4]
	switch {
	case name == "A":
		return "ok " + value + " MAV_PARAM_TYPE_INT32"
	case name == "B" && len(value) < 4:
		return "ok " + value + " MAV_PARAM_TYPE_REAL32"
	case name == "B":
		return "ok 10.5 MAV_PARAM_TYPE_REAL32"
	default:
		return "err param: " + name + ": does not exist"
	}
}

func TestParamGet(t *testing.T) {
	t.Parallel()
	now := time.Now().UTC().Format(time.RFC3339)
	for _, tc := range []struct {
		args          []string
		stdin         string
		code          int
		stdout        string
		stderr        string
		firstRequests []string
	}{
		{[]string{"A", "B"}, "", exitOK, "A=5000 B=10.5\n", "", []string{"get 1:1 A", "get 1:1 B"}},
		{[]string{"--target", "2:0", "B"}, "", exitOK, "B=10.5\n", "", []string{"get 2:0 B"}},
		{[]string{"-lp", "A"}, "one\ntwo\n", exitOK, "one A=5000\ntwo A=5000\n", "", []string{"get 1:1 A", "get 1:1 A"}},
		// A read failed writes nothing, and the next line reads again.
		{
			[]string{"-l", "A", "C"}, "x\n", exitFailure, "", "mavlink param get: param: C: does not exist\n",
			[]string{"get 1:1 A", "get 1:1 C"},
		},
		{
			[]string{"-lp", "--max-delay", "1m", "A"}, "2000-01-01T00:00:00Z\n" + now + "\n", exitOK, now + " A=5000\n",
			"mavlink param get: skipped 1 line, more than 1m0s late\n", []string{"get 1:1 A"},
		},
	} {
		t.Run(strings.Join(tc.args, " "), func(t *testing.T) {
			t.Parallel()
			f := newFake(t, vehicleParams)
			code, stdout, stderr := runWith(t, strings.NewReader(tc.stdin), append([]string{"param", "get", "-s", f.path}, tc.args...)...)
			if code != tc.code || stdout != tc.stdout || stderr != tc.stderr {
				t.Errorf("got %d, stdout %q, stderr %q, want %d, %q and %q", code, stdout, stderr, tc.code, tc.stdout, tc.stderr)
			}
			if got := f.got(); !slices.Equal(got, tc.firstRequests) {
				t.Errorf("mavlinkd got %q, want %q", got, tc.firstRequests)
			}
		})
	}
}

func TestParamSet(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		args     []string
		stdin    string
		code     int
		stdout   string
		stderr   string
		requests []string
	}{
		{[]string{"A", "5200"}, "", exitOK, "A=5200\n", "", []string{"set 1:1 0 A 5200"}},
		{
			[]string{"--retries", "2", "--type", "REAL32", "B", "12", "A", "1"}, "", exitOK, "B=12 A=1\n", "",
			[]string{"set 1:1 2 B 12 MAV_PARAM_TYPE_REAL32", "set 1:1 2 A 1 MAV_PARAM_TYPE_REAL32"},
		},
		// Sent back as it was: written, and reported.
		{
			[]string{"B", "99.25"}, "", exitFailure, "B=10.5\n",
			"mavlink param set: parameter \"B\" not set to 99.25: it is 10.5\n", []string{"set 1:1 0 B 99.25"},
		},
		{
			[]string{"A", "1", "C", "2"}, "", exitFailure, "A=1\n", "mavlink param set: param: C: does not exist\n",
			[]string{"set 1:1 0 A 1", "set 1:1 0 C 2"},
		},
		// Each line's pairs, as mqtt sub -p writes a topic's last level then a payload.
		{
			[]string{"-l"}, "A 5200\nB\n\nA x\nB 1.5 A 7\n", exitFailure, "A=5200\nB=1.5 A=7\n",
			"mavlink param set: line \"B\": \"B\" without a value: want NAME VALUE pairs\n" +
				"mavlink param set: line \"A x\": invalid value of A \"x\": want a number\n",
			[]string{"set 1:1 0 A 5200", "set 1:1 0 B 1.5", "set 1:1 0 A 7"},
		},
		// The pairs given, once per line: a reconcile loop.
		{[]string{"-l", "A", "1"}, "t1\nt2\n", exitOK, "A=1\nA=1\n", "", []string{"set 1:1 0 A 1", "set 1:1 0 A 1"}},
	} {
		t.Run(strings.Join(tc.args, " "), func(t *testing.T) {
			t.Parallel()
			f := newFake(t, vehicleParams)
			code, stdout, stderr := runWith(t, strings.NewReader(tc.stdin), append([]string{"param", "set", "-s", f.path}, tc.args...)...)
			if code != tc.code || stdout != tc.stdout || stderr != tc.stderr {
				t.Errorf("got %d, stdout %q, stderr %q, want %d, %q and %q", code, stdout, stderr, tc.code, tc.stdout, tc.stderr)
			}
			if got := f.got(); !slices.Equal(got, tc.requests) {
				t.Errorf("mavlinkd got %q, want %q", got, tc.requests)
			}
		})
	}
}

func TestParam_Usage(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		args []string
		want string
	}{
		{[]string{"get"}, "missing NAME"},
		{[]string{"get", "-p", "A"}, "--prefix needs --lines"},
		{[]string{"get", "--max-delay", "1s", "A"}, "--max-delay needs --lines"},
		{[]string{"get", "ABCDEFGHIJKLMNOPQ"}, `invalid parameter "ABCDEFGHIJKLMNOPQ": longer than 16 bytes`},
		{[]string{"set"}, "missing NAME VALUE, without --lines"},
		{[]string{"set", "A"}, `"A" without a value`},
		{[]string{"set", "A", "one"}, `invalid value of A "one": want a number`},
		{[]string{"set", "--type", "REAL", "A", "1"}, `invalid type "REAL": want a MAV_PARAM_TYPE`},
		{[]string{"set", "--retries", "256", "A", "1"}, `invalid argument "256" for "--retries"`},
	} {
		code, stdout, stderr := runWith(t, nil, append([]string{"param", tc.args[0], "-s", socketPath(t)}, tc.args[1:]...)...)
		name := "mavlink param " + tc.args[0]
		if code != exitUsage || stdout != "" || !strings.HasPrefix(stderr, name+": ") || !strings.Contains(stderr, tc.want) ||
			!strings.HasSuffix(stderr, "Try '"+name+" --help' for more information.\n") {
			t.Errorf("%q: got %d, %q, %q, want %d and %q", tc.args, code, stdout, stderr, exitUsage, tc.want)
		}
	}
}
