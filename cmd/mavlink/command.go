package main

import (
	"context"
	"fmt"
	"strings"
	"time"

	"github.com/spf13/pflag"
)

// accepted is the result of a command done.
const accepted = "MAV_RESULT_ACCEPTED"

var commandCommand = command{
	name:     "command",
	operands: "[COMMAND [PARAM]...]",
	summary:  "send a command, and write its result",
	about: `Send COMMAND_LONG COMMAND, a MAV_CMD such as MAV_CMD_COMPONENT_ARM_DISARM or its number, with up to 7
PARAMs, 0 if left out, to the target, through mavlinkd, and write the result its COMMAND_ACK carries,
such as MAV_RESULT_ACCEPTED: any other is a failure. A command not acknowledged writes nothing. With
--lines, send once per line of standard input: the COMMAND given, or else the one the line holds, as
[TIME] COMMAND [PARAM]..., TIME first in RFC 3339.

With --max-delay, a line whose time, its first field in RFC 3339 as alarm ring writes it, passed by
more than D is skipped: a command issued too long ago is not sent. Lines skipped are reported on
standard error, which is no failure.`,
	define: defineCommand,
}

// commandOptions are command's own flags.
type commandOptions struct {
	lines    bool
	prefix   bool
	retries  uint8
	maxDelay time.Duration
}

func defineCommand(fs *pflag.FlagSet, s *session) func(context.Context, []string) error {
	var o commandOptions
	fs.BoolVarP(&o.lines, "lines", "l", false, "send once per line of standard input, rather than once")
	fs.BoolVarP(&o.prefix, "prefix", "p", false, "with --lines, write each line read, then a space, before the result")
	fs.Uint8Var(&o.retries, "retries", 0, "send a command not acknowledged again, its confirmation one more, up to `N` times")
	fs.DurationVar(&o.maxDelay, "max-delay", 0, "with --lines, skip a line whose time, first, passed by more than `D`, such as 5s")

	return func(ctx context.Context, operands []string) error { return o.run(ctx, s, operands) }
}

// run sends the command once, or once per line of standard input, until its end or ctx is done.
func (o *commandOptions) run(ctx context.Context, s *session, operands []string) error {
	switch {
	case len(operands) == 0 && !o.lines:
		return usagef("missing COMMAND, without --lines: such as MAV_CMD_COMPONENT_ARM_DISARM 1")
	case o.prefix && !o.lines:
		return usagef("--prefix needs --lines")
	case o.maxDelay < 0:
		return usagef("invalid --max-delay %s: want 0 or more", o.maxDelay)
	case o.maxDelay > 0 && !o.lines:
		return usagef("--max-delay needs --lines")
	}
	if len(operands) > 0 {
		if err := checkCommandFields(operands); err != nil {
			return err
		}
	}
	d := &daemon{path: s.socket}
	defer d.close()

	if !o.lines {
		o.send(ctx, s, d, operands, nil)

		return nil
	}
	l := late{s: s, max: o.maxDelay}
	for line := range s.input(ctx) {
		if !l.keep(line) {
			continue
		}
		fields := operands
		if len(fields) == 0 {
			fields = strings.Fields(string(line))
			if len(fields) > 0 {
				if _, err := time.Parse(time.RFC3339, fields[0]); err == nil {
					fields = fields[1:]
				}
			}
			if len(fields) == 0 {
				continue
			}
			if err := checkCommandFields(fields); err != nil {
				s.warnf("line %q: %v", line, err)

				continue
			}
		}
		if !o.send(ctx, s, d, fields, line) {
			break
		}
	}
	l.flush()

	return nil
}

// send sends the command fields hold, and writes its result after line, with --prefix. It returns false once stdout
// failed.
func (o *commandOptions) send(ctx context.Context, s *session, d *daemon, fields []string, line []byte) bool {
	request := fmt.Appendf(nil, "cmd %s %d %s\n", s.target, o.retries, strings.Join(fields, " "))
	result, ok := s.ask(ctx, d, request)
	if !ok {
		return true
	}
	var out []byte
	if o.prefix {
		out = append(append(out, line...), ' ')
	}
	written := s.write(append(append(out, result...), '\n'))
	if string(result) != accepted {
		s.warnf("%s: %s", fields[0], result)
	}

	return written
}

// checkCommandFields returns a *usageError unless fields are a command and its params.
func checkCommandFields(fields []string) error {
	if err := checkCommand(fields[0]); err != nil {
		return err
	}
	if len(fields)-1 > maxParams {
		return usagef("%d params: want %d at most", len(fields)-1, maxParams)
	}
	for i, param := range fields[1:] {
		if _, err := parseValue(fmt.Sprintf("param %d", i+1), param); err != nil {
			return err
		}
	}

	return nil
}
