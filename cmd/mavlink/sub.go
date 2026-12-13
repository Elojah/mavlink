package main

import (
	"bytes"
	"context"
	"errors"
	"fmt"
	"math"
	"strconv"
	"strings"
	"time"

	"github.com/spf13/pflag"
)

// redial is how often sub tries mavlinkd again once it went away.
const redial = time.Second

var (
	// errDone ends sub without a failure: it wrote its --count of messages, or stdout's reader stopped.
	errDone = errors.New("done")
	// errMessage is wrapped by the error for a msg line mavlinkd should not have written.
	errMessage = errors.New("invalid message from mavlinkd")
)

var subCommand = command{
	name:     "sub",
	operands: "MESSAGE...",
	summary:  "write each message received, one per line",
	about: `Write each MESSAGE received from the target, through mavlinkd, on one line: its fields as NAME=VALUE
separated by spaces, or with --json as a JSON object, after its name with --prefix, after the time it
came with --time, in RFC 3339 and UTC. --rate asks the target to send each MESSAGE that often, with
MAV_CMD_SET_MESSAGE_INTERVAL: a refusal is reported, and the messages that come still written. Once
mavlinkd went away, subscribe again every second, until it is back: messages meanwhile are lost.`,
	define: defineSub,
}

// subOptions are sub's own flags.
type subOptions struct {
	rate   float64
	time   bool
	prefix bool
	json   bool
	count  int

	// names are the messages, and ids their IDs.
	names []string
	ids   []uint32
	// written counts the messages written, and out is the last one's line.
	written int
	out     []byte
}

func defineSub(fs *pflag.FlagSet, s *session) func(context.Context, []string) error {
	var o subOptions
	fs.Float64Var(&o.rate, "rate", 0, "ask the target to send each message `HZ` times a second, such as 1 or 0.2; 0 to leave it")
	fs.BoolVar(&o.time, "time", false, "write the time each message came, and a space, first")
	fs.BoolVarP(&o.prefix, "prefix", "p", false, "write each message's name, and a space, before its fields")
	fs.BoolVar(&o.json, "json", false, "write the fields as a JSON object, rather than NAME=VALUE")
	fs.IntVarP(&o.count, "count", "c", 0, "exit after `N` messages; 0 for never")

	return func(ctx context.Context, operands []string) error { return o.run(ctx, s, operands) }
}

// run subscribes, then writes the messages until ctx is done, or --count of them.
func (o *subOptions) run(ctx context.Context, s *session, operands []string) error {
	if err := o.check(operands); err != nil {
		return err
	}
	d := &daemon{path: s.socket}
	defer d.close()

	// Failing to subscribe at first fails: mavlinkd is not there. Once subscribed, mavlinkd going away only stops the
	// messages, for a while.
	if err := o.subscribe(ctx, s, d); err != nil {
		if ctx.Err() != nil || errors.Is(err, errDone) {
			return nil
		}

		return err
	}
	for {
		err := o.receive(s, d)
		if ctx.Err() != nil || errors.Is(err, errDone) {
			return nil
		}
		s.warnf("%v; subscribing again every %s", err, redial)
		for {
			if !sleep(ctx, redial) {
				return nil
			}
			d.close()
			err := o.subscribe(ctx, s, d)
			if err == nil {
				break
			}
			if ctx.Err() != nil || errors.Is(err, errDone) {
				return nil
			}
		}
		s.logf("subscribed again")
	}
}

// check checks the flags and the operands.
func (o *subOptions) check(operands []string) error {
	switch {
	case len(operands) == 0:
		return usagef("missing MESSAGE: such as HEARTBEAT or GLOBAL_POSITION_INT")
	case o.rate < 0 || math.IsNaN(o.rate) || math.IsInf(o.rate, 0):
		return usagef("invalid rate %v: want more than 0, or 0 to leave it", o.rate)
	case o.rate > 0 && 1e6/o.rate < 1:
		return usagef("invalid rate %v: want 1000000 at most", o.rate)
	case o.count < 0:
		return usagef("invalid count %d: want 1 or more, or 0 for never", o.count)
	}
	for _, name := range operands {
		id, err := messageID(name)
		if err != nil {
			return err
		}
		o.ids = append(o.ids, id)
	}
	o.names = operands

	return nil
}

// subscribe subscribes to the messages, then asks their rate, writing the messages coming meanwhile. A rate refused is
// reported, and no failure to subscribe.
func (o *subOptions) subscribe(ctx context.Context, s *session, d *daemon) error {
	format := "text"
	if o.json {
		format = "json"
	}
	handle := func(line []byte) error { return o.handle(s, line) }
	request := fmt.Appendf(nil, "sub %s %s %s\n", s.target, format, strings.Join(o.names, " "))
	if _, err := d.ask(ctx, request, handle); err != nil {
		return err
	}
	if o.rate == 0 {
		return nil
	}
	interval := math.Round(1e6 / o.rate)
	for i, id := range o.ids {
		request = fmt.Appendf(request[:0], "cmd %s 0 MAV_CMD_SET_MESSAGE_INTERVAL %d %s\n", s.target, id,
			strconv.FormatFloat(interval, 'f', -1, 64))
		result, err := d.ask(ctx, request, handle)
		_, refused := errors.AsType[*failure](err)
		switch {
		case refused:
			s.warnf("rate of %s: %v", o.names[i], err)
		case err != nil:
			return err
		case string(result) != "MAV_RESULT_ACCEPTED":
			s.warnf("rate of %s: %s", o.names[i], result)
		}
	}

	return nil
}

// receive writes each message, until mavlinkd goes away, or errDone.
func (o *subOptions) receive(s *session, d *daemon) error {
	for {
		line, err := d.receive()
		if err != nil {
			return err
		}
		if err := o.handle(s, line); err != nil {
			return err
		}
	}
}

// handle writes line's message, or reports how many were dropped. It returns errDone once done.
func (o *subOptions) handle(s *session, line []byte) error {
	if n, ok := bytes.CutPrefix(line, []byte("drop ")); ok {
		s.warnf("mavlinkd dropped %s messages: they came faster than read", n)

		return nil
	}
	// msg TIME SYS:COMP NAME FIELDS
	fields := bytes.SplitN(line, []byte(" "), 5)
	if len(fields) != 5 {
		s.warnf("%v: %.80q", errMessage, line)

		return nil
	}
	o.out = o.out[:0]
	if o.time {
		o.out = append(append(o.out, fields[1]...), ' ')
	}
	if o.prefix {
		o.out = append(append(o.out, fields[3]...), ' ')
	}
	o.out = append(append(o.out, fields[4]...), '\n')
	if !s.write(o.out) {
		return errDone
	}
	if o.written++; o.written == o.count {
		return errDone
	}

	return nil
}

// sleep waits for d, and returns false if ctx is done first.
func sleep(ctx context.Context, d time.Duration) bool {
	timer := time.NewTimer(d)
	defer timer.Stop()
	select {
	case <-timer.C:
		return true
	case <-ctx.Done():
		return false
	}
}
