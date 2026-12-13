// Command mavlinkd holds a MAVLink link open, to a vehicle or a ground station's router, and serves it to local clients
// on a unix socket: the mavlink command, or anything that writes lines, such as socat. Its pipelines share one link,
// one system and component ID, and one heartbeat, and the link is opened again once it ended.
//
// LINK is a serial port, a path such as /dev/ttyACM0; udp:[HOST]:PORT, or udpin:, to listen on, as a ground station
// does on udp::14550, answering whoever sent last; udpout:HOST:PORT to send to; or tcp:HOST:PORT, such as SITL or
// mavproxy. mavlinkd speaks ardupilotmega, which holds common and every other dialect of the library.
//
// A client writes one request per line, and reads one answer per line, in order. Fields are separated by spaces.
// TARGET is SYS:COMP, the system and component asked, or for sub sending, 0 for any:
//
//	sub TARGET FORMAT NAME...              send the messages NAME from TARGET, as text or json, FORMAT
//	get TARGET NAME                        read the parameter NAME
//	set TARGET RETRIES NAME VALUE [TYPE]   set the parameter NAME to VALUE, a MAV_PARAM_TYPE, else the one it has
//	cmd TARGET RETRIES COMMAND [PARAM]...  send COMMAND_LONG COMMAND, a MAV_CMD or its number, and up to 7 params
//
// The answer is ok, then for get and set the value and its type, as the component sent them back, and for cmd the
// result its COMMAND_ACK carries, or err, then what failed:
//
//	ok 10.5 MAV_PARAM_TYPE_REAL32
//	ok MAV_RESULT_DENIED
//	err param: BATT_FOO: does not exist
//
// A value is a float32, as PARAM_VALUE carries it: an integer is cast to it, as ArduPilot does. set and cmd send again
// a request not answered within --timeout, up to RETRIES times, cmd with its confirmation one more each time.
//
// Between answers, never within a line, come the messages of the connection's subscriptions, once each however many
// match, and how many were lost while it read too slowly, past --queue:
//
//	msg TIME SYS:COMP NAME FIELDS
//	drop N
//
// TIME is when the message came, in RFC 3339 and UTC, to the millisecond, such as 2026-12-12T16:42:04.123Z. FIELDS
// are NAME=VALUE separated by spaces, or a JSON object, as ardupilotmega's AppendText and AppendJSON write them, in the
// format of the first subscription matching.
//
// A request waits for the link at most --timeout. It exits with 1 once something failed, such as a serial port that
// does not open at first, or 2 for a mistake on the command line. SIGINT, SIGTERM or SIGHUP stops it, then the process
// dies of that signal.
package main

import (
	"context"
	"errors"
	"os"
	"os/signal"
	"syscall"
)

// signalError is ctx's cause once a signal stops the daemon.
type signalError struct {
	sig syscall.Signal
}

func (e *signalError) Error() string {
	return e.sig.String()
}

func main() {
	ctx, cancel := context.WithCancelCause(context.Background())
	signals := make(chan os.Signal, 1)
	signal.Notify(signals, syscall.SIGINT, syscall.SIGTERM, syscall.SIGHUP)
	go relay(signals, cancel)

	code := run(ctx, os.Args[1:], env{stdout: os.Stdout, stderr: os.Stderr})

	if signalled, ok := errors.AsType[*signalError](context.Cause(ctx)); ok {
		// Dying of the signal, as relay left it to its default, tells a calling shell or a supervisor it was stopped.
		// The exit status is the fallback.
		_ = syscall.Kill(syscall.Getpid(), signalled.sig)
		code = 128 + int(signalled.sig)
	}
	os.Exit(code)
}

// relay cancels with the first signal, after which the next one kills, in case stopping hangs.
func relay(signals <-chan os.Signal, cancel context.CancelCauseFunc) {
	for sig := range signals {
		if s, ok := sig.(syscall.Signal); ok {
			signal.Reset(syscall.SIGINT, syscall.SIGTERM, syscall.SIGHUP)
			cancel(&signalError{sig: s})

			return
		}
	}
}
