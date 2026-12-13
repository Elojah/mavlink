package main

import (
	"context"
	"errors"
	"fmt"
	"strconv"

	"github.com/elojah/mavlink/command"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
	"github.com/elojah/mavlink/param"
)

// get reads the parameter r names, and returns its answer.
func (s *server) get(ctx context.Context, r request) ([]byte, error) {
	conn, err := s.link.wait(ctx)
	if err != nil {
		return nil, err
	}
	p, err := param.Read(ctx, conn, r.target.system, r.target.component, r.name)
	if err != nil {
		return nil, s.unanswered(err, 1)
	}

	return appendParam(p), nil
}

// set sets the parameter r names, of the type r gives, else the type it was last seen with, else the type it has,
// read first, and returns its answer: the value as the component echoed it.
func (s *server) set(ctx context.Context, r request) ([]byte, error) {
	conn, err := s.link.wait(ctx)
	if err != nil {
		return nil, err
	}
	typ := r.typ
	if typ == 0 {
		var ok bool
		if typ, ok = s.paramType(r.target.system, r.target.component, r.name); !ok {
			p, err := param.Read(ctx, conn, r.target.system, r.target.component, r.name)
			if err != nil {
				return nil, s.unanswered(err, 1)
			}
			typ = p.Type
		}
	}
	for sent := 1; ; sent++ {
		p, err := param.Set(ctx, conn, r.target.system, r.target.component, r.name, r.value, typ)
		switch {
		case err == nil:
			return appendParam(p), nil
		case !errors.Is(err, context.DeadlineExceeded) || sent > int(r.retries) || ctx.Err() != nil:
			return nil, s.unanswered(err, sent)
		}
	}
}

// command sends r's COMMAND_LONG, again with its confirmation one more while it is not acknowledged, and returns its
// answer: the result its COMMAND_ACK carried.
func (s *server) command(ctx context.Context, r request) ([]byte, error) {
	conn, err := s.link.wait(ctx)
	if err != nil {
		return nil, err
	}
	cmd := ardupilotmega.CommandLong{
		TargetSystem: r.target.system, TargetComponent: r.target.component, Command: r.command,
		Param1: r.params[0], Param2: r.params[1], Param3: r.params[2], Param4: r.params[3],
		Param5: r.params[4], Param6: r.params[5], Param7: r.params[6],
	}
	for sent := 1; ; sent++ {
		err := command.Long(ctx, conn, cmd)
		refused, isRefused := errors.AsType[*command.ResultError](err)
		switch {
		case err == nil:
			return []byte("ok " + ardupilotmega.MavResultAccepted.String() + "\n"), nil
		case isRefused:
			return []byte("ok " + refused.Result.String() + "\n"), nil
		case !errors.Is(err, context.DeadlineExceeded) || sent > int(r.retries) || ctx.Err() != nil:
			return nil, s.unanswered(err, sent)
		}
		cmd.Confirmation++
	}
}

// unanswered returns err, a request's sent times, telling how long it waited if it timed out.
func (s *server) unanswered(err error, sent int) error {
	if !errors.Is(err, context.DeadlineExceeded) || s.timeout == 0 {
		return err
	}
	if sent == 1 {
		return fmt.Errorf("no answer within %s: %w", s.timeout, err)
	}

	return fmt.Errorf("no answer within %s, sent %d times: %w", s.timeout, sent, err)
}

// appendParam returns the answer of p: its value, as the float32 it is sent as, and its type.
func appendParam(p param.Param) []byte {
	b := strconv.AppendFloat([]byte("ok "), float64(p.Value), 'g', -1, 32)

	return append(append(append(b, ' '), p.Type.String()...), '\n')
}

// answer serves the request line holds, and returns the answer's line.
func (s *server) answer(ctx context.Context, c *client, line []byte) []byte {
	r, err := parseRequest(line)
	if err != nil {
		return appendError(nil, err)
	}
	var answer []byte
	switch r.verb {
	case subscribe:
		s.subscribe(c, r)

		return []byte("ok\n")
	case getParam:
		answer, err = s.get(ctx, r)
	case setParam:
		answer, err = s.set(ctx, r)
	case sendCommand:
		answer, err = s.command(ctx, r)
	}
	if err != nil {
		return appendError(nil, err)
	}

	return answer
}
