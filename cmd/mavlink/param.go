package main

import (
	"bytes"
	"context"
	"fmt"
	"strings"
	"time"

	"github.com/spf13/pflag"
)

var paramGetCommand = command{
	name:     "param get",
	operands: "NAME...",
	summary:  "read parameters, and write them on one line",
	about: `Read the parameters NAME of the target, through mavlinkd, and write them on one line, as NAME=VALUE
separated by a space. A value is the float32 the parameter is sent as: an integer cast to it, as
ArduPilot does. With --lines, read once per line of standard input, such as each time alarm ring
writes: a failed read writes nothing, and the next line reads again.

With --max-delay, a line whose time, its first field in RFC 3339 as alarm ring writes it, passed by
more than D is skipped: one that waited in the pipe while a read was slow. Lines skipped are reported
on standard error, which is no failure.`,
	define: defineParamGet,
}

var paramSetCommand = command{
	name:     "param set",
	operands: "[NAME VALUE]...",
	summary:  "set parameters, and write them as the vehicle took them",
	about: `Set each parameter NAME of the target to VALUE, through mavlinkd, and write them on one line as the
target sent them back, as NAME=VALUE separated by a space. A parameter is set with --type, else the
type it was seen with, read first if never. One sent back with another value than set, as for a
value out of range, is written as it is, and reported. With --lines, set once per line of standard
input: the NAME VALUE pairs, or else the pairs the line holds, such as BATT_LOW_VOLT 10.5.`,
	define: defineParamSet,
}

// paramGetOptions are param get's own flags.
type paramGetOptions struct {
	lines    bool
	prefix   bool
	maxDelay time.Duration
}

// paramSetOptions are param set's own flags.
type paramSetOptions struct {
	lines   bool
	retries uint8
	typ     string
}

// pair is a parameter to set, and its value, as given and as sent.
type pair struct {
	name, text string
	value      float32
}

func defineParamGet(fs *pflag.FlagSet, s *session) func(context.Context, []string) error {
	var o paramGetOptions
	fs.BoolVarP(&o.lines, "lines", "l", false, "read once per line of standard input, such as each time alarm ring writes, rather\nthan once")
	fs.BoolVarP(&o.prefix, "prefix", "p", false, "with --lines, write each line read, then a space, before the values, such as the time\nalarm ring wrote")
	fs.DurationVar(&o.maxDelay, "max-delay", 0, "with --lines, skip a line whose time, first, passed by more than `D`, such as 1s")

	return func(ctx context.Context, operands []string) error { return o.run(ctx, s, operands) }
}

func defineParamSet(fs *pflag.FlagSet, s *session) func(context.Context, []string) error {
	var o paramSetOptions
	fs.BoolVarP(&o.lines, "lines", "l", false, "set once per line of standard input, rather than once")
	fs.Uint8Var(&o.retries, "retries", 0, "send a PARAM_SET not answered again, up to `N` times")
	fs.StringVar(&o.typ, "type", "", "set each parameter as type `T`, such as REAL32 or INT32, rather than the type it has")

	return func(ctx context.Context, operands []string) error { return o.run(ctx, s, operands) }
}

// run reads once, or once per line of standard input, until its end or ctx is done.
func (o *paramGetOptions) run(ctx context.Context, s *session, operands []string) error {
	switch {
	case len(operands) == 0:
		return usagef("missing NAME: such as BATT_CAPACITY")
	case o.prefix && !o.lines:
		return usagef("--prefix needs --lines")
	case o.maxDelay < 0:
		return usagef("invalid --max-delay %s: want 0 or more", o.maxDelay)
	case o.maxDelay > 0 && !o.lines:
		return usagef("--max-delay needs --lines")
	}
	for _, name := range operands {
		if err := checkParamName(name); err != nil {
			return err
		}
	}
	d := &daemon{path: s.socket}
	defer d.close()

	var request, out []byte
	// read reads each parameter, and writes them after prefix, unless one failed. It returns false once stdout failed.
	read := func(prefix []byte) bool {
		out = out[:0]
		if o.prefix {
			out = append(append(out, prefix...), ' ')
		}
		for i, name := range operands {
			request = fmt.Appendf(request[:0], "get %s %s\n", s.target, name)
			answer, ok := s.ask(ctx, d, request)
			if !ok {
				return true
			}
			value, _, _ := bytes.Cut(answer, []byte(" "))
			if i > 0 {
				out = append(out, ' ')
			}
			out = append(append(append(out, name...), '='), value...)
		}

		return s.write(append(out, '\n'))
	}

	if !o.lines {
		read(nil)

		return nil
	}
	l := late{s: s, max: o.maxDelay}
	for line := range s.input(ctx) {
		if l.keep(line) && !read(line) {
			break
		}
	}
	l.flush()

	return nil
}

// run sets once, or once per line of standard input, until its end or ctx is done.
func (o *paramSetOptions) run(ctx context.Context, s *session, operands []string) error {
	pairs, err := parsePairs(operands)
	switch {
	case err != nil:
		return err
	case len(pairs) == 0 && !o.lines:
		return usagef("missing NAME VALUE, without --lines")
	}
	typ := ""
	if o.typ != "" {
		if typ, err = parseParamType(o.typ); err != nil {
			return err
		}
		typ = " " + typ
	}
	d := &daemon{path: s.socket}
	defer d.close()

	if !o.lines {
		o.set(ctx, s, d, pairs, typ)

		return nil
	}
	for line := range s.input(ctx) {
		if len(operands) > 0 {
			if !o.set(ctx, s, d, pairs, typ) {
				break
			}

			continue
		}
		fields := strings.Fields(string(line))
		if len(fields) == 0 {
			continue
		}
		linePairs, err := parsePairs(fields)
		if err != nil {
			s.warnf("line %q: %v", line, err)

			continue
		}
		if !o.set(ctx, s, d, linePairs, typ) {
			break
		}
	}

	return nil
}

// set sets each pair, and writes on one line those the target sent back, then reports those sent back with another
// value. It returns false once stdout failed.
func (o *paramSetOptions) set(ctx context.Context, s *session, d *daemon, pairs []pair, typ string) bool {
	var out []byte
	var notTaken []string
	for _, p := range pairs {
		request := fmt.Appendf(nil, "set %s %d %s %s%s\n", s.target, o.retries, p.name, p.text, typ)
		answer, ok := s.ask(ctx, d, request)
		if !ok {
			continue
		}
		text, _, _ := bytes.Cut(answer, []byte(" "))
		if len(out) > 0 {
			out = append(out, ' ')
		}
		out = append(append(append(out, p.name...), '='), text...)
		if echoed, err := parseValue("value", string(text)); err != nil || !sameValue(echoed, p.value) {
			notTaken = append(notTaken, fmt.Sprintf("parameter %q not set to %s: it is %s", p.name, formatValue(p.value),
				text))
		}
	}
	written := out == nil || s.write(append(out, '\n'))
	for _, msg := range notTaken {
		s.warnf("%s", msg)
	}

	return written
}

// parsePairs parses fields as NAME VALUE pairs.
func parsePairs(fields []string) ([]pair, error) {
	if len(fields)%2 != 0 {
		return nil, usagef("%q without a value: want NAME VALUE pairs", fields[len(fields)-1])
	}
	pairs := make([]pair, 0, len(fields)/2)
	for i := 0; i < len(fields); i += 2 {
		name, text := fields[i], fields[i+1]
		if err := checkParamName(name); err != nil {
			return nil, err
		}
		value, err := parseValue("value of "+name, text)
		if err != nil {
			return nil, err
		}
		pairs = append(pairs, pair{name: name, text: text, value: value})
	}

	return pairs, nil
}
