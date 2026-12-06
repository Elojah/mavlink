// Package command sends MAVLink commands, COMMAND_LONG and COMMAND_INT, and waits for their COMMAND_ACK: MAVLink's
// command protocol, https://mavlink.io/en/services/command.html.
//
//	err := command.Long(ctx, conn, common.CommandLong{
//		TargetSystem: 1, TargetComponent: 1, Command: common.MavCmdComponentArmDisarm, Param1: 1,
//	})
//	if errors.Is(err, command.ErrDenied) { // not ready to arm
//
// A command goes once: one lost on a UDP or serial link times out, and sending it again, with Confirmation one more,
// is the caller's.
package command

import (
	"context"
	"errors"
	"strings"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

// Sentinels matched by *ResultError, one per result refusing a command.
var (
	ErrTemporarilyRejected = errors.New("command: temporarily rejected")
	ErrDenied              = errors.New("command: denied")
	ErrUnsupported         = errors.New("command: unsupported")
	ErrFailed              = errors.New("command: failed")
	ErrCancelled           = errors.New("command: cancelled")
	ErrCommandLongOnly     = errors.New("command: COMMAND_LONG only")
	ErrCommandIntOnly      = errors.New("command: COMMAND_INT only")
	ErrUnsupportedFrame    = errors.New("command: unsupported frame")
	ErrNotInControl        = errors.New("command: not in control")
)

// refusals maps each result refusing a command to its sentinel.
var refusals = [...]struct {
	result common.MavResult
	err    error
}{
	{common.MavResultTemporarilyRejected, ErrTemporarilyRejected},
	{common.MavResultDenied, ErrDenied},
	{common.MavResultUnsupported, ErrUnsupported},
	{common.MavResultFailed, ErrFailed},
	{common.MavResultCancelled, ErrCancelled},
	{common.MavResultCommandLongOnly, ErrCommandLongOnly},
	{common.MavResultCommandIntOnly, ErrCommandIntOnly},
	{common.MavResultCommandUnsupportedMavFrame, ErrUnsupportedFrame},
	{common.MavResultNotInControl, ErrNotInControl},
}

// ResultError is a command its target acknowledged with a result other than MAV_RESULT_ACCEPTED. It matches the
// sentinel of its result, such as ErrDenied for MAV_RESULT_DENIED.
type ResultError struct {
	Command common.MavCmd
	Result  common.MavResult
	// ResultParam2 is the acknowledgment's, which some commands use to say why.
	ResultParam2 int32
}

func (e *ResultError) Error() string {
	return "command: " + e.Command.String() + " refused: " + strings.TrimPrefix(e.Result.String(), "MAV_RESULT_")
}

func (e *ResultError) Is(target error) bool {
	for _, r := range refusals {
		if r.result == e.Result {
			return target == r.err
		}
	}

	return false
}

// Long sends cmd, and returns once its target acknowledged it: nil for MAV_RESULT_ACCEPTED, else a *ResultError.
// MAV_RESULT_IN_PROGRESS keeps it waiting for the final result. It is bounded by ctx and the Conn's timeout. A target
// system 0 is any, as is a target component 0.
func Long(ctx context.Context, conn *mavlink.Conn, cmd common.CommandLong) error {
	return send(ctx, conn, &cmd, cmd.TargetSystem, cmd.TargetComponent, cmd.Command)
}

// Int sends cmd, a command whose position is integers, and returns as Long.
func Int(ctx context.Context, conn *mavlink.Conn, cmd common.CommandInt) error {
	return send(ctx, conn, &cmd, cmd.TargetSystem, cmd.TargetComponent, cmd.Command)
}

func send(ctx context.Context, conn *mavlink.Conn, m mavlink.Message, system, component uint8, cmd common.MavCmd) error {
	var ack common.CommandAck
	id := ack.ID()
	err := conn.Request(ctx, m, func(f *mavlink.Frame) bool {
		if f.MessageID != id || system != 0 && f.SystemID != system || component != 0 && f.ComponentID != component {
			return false
		}
		var a common.CommandAck
		if f.Decode(&a) != nil || a.Command != cmd || a.Result == common.MavResultInProgress {
			return false
		}
		// An acknowledgment for another ground station, when the target says whom it is for.
		if a.TargetSystem != 0 && a.TargetSystem != conn.SystemID() ||
			a.TargetComponent != 0 && a.TargetComponent != conn.ComponentID() {
			return false
		}
		ack = a

		return true
	})
	if err != nil {
		return err
	}
	if ack.Result != common.MavResultAccepted {
		return &ResultError{Command: cmd, Result: ack.Result, ResultParam2: ack.ResultParam2}
	}

	return nil
}
