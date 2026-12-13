package main

import (
	"strings"
	"testing"
)

func TestRun_Usage(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		args   []string
		stderr string
	}{
		{nil, "mavlink: missing command\n"},
		{[]string{"pub"}, "mavlink: unknown command \"pub\"\n"},
		{[]string{"param"}, "mavlink: missing param command: get or set\n"},
		{[]string{"param", "-l"}, "mavlink: missing param command: get or set\n"},
		{[]string{"param", "list"}, "mavlink: unknown command \"param list\"\n"},
	} {
		code, stdout, stderr := runWith(t, nil, tc.args...)
		if code != exitUsage || stdout != "" || stderr != tc.stderr+"Try 'mavlink --help' for more information.\n" {
			t.Errorf("%q: got %d, %q, %q, want %d and %q", tc.args, code, stdout, stderr, exitUsage, tc.stderr)
		}
	}
}

func TestRun_Help(t *testing.T) {
	t.Parallel()
	for _, tc := range []struct {
		args []string
		want string
	}{
		{[]string{"--help"}, "  param get  read parameters, and write them on one line\n"},
		{[]string{"help"}, "Run 'mavlink COMMAND --help' for a command's options.\n"},
		{[]string{"help", "param", "set"}, "Usage: mavlink param set [OPTION]... [NAME VALUE]...\n"},
		{[]string{"command", "-h"}, "Usage: mavlink command [OPTION]... [COMMAND [PARAM]...]\n"},
		{[]string{"sub", "--help"}, "--target SYS[:COMP]"},
		{[]string{"--version"}, "mavlink "},
	} {
		code, stdout, stderr := runWith(t, nil, tc.args...)
		if code != exitOK || !strings.Contains(stdout, tc.want) || stderr != "" {
			t.Errorf("%q: got %d, %q, %q, want %q", tc.args, code, stdout, stderr, tc.want)
		}
	}
}
