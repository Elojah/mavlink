package main

import (
	"bufio"
	"bytes"
	"context"
	"crypto/sha256"
	"errors"
	"fmt"
	"io"
	"net"
	"os"
	"runtime/debug"
	"strings"
	"sync"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
	"github.com/spf13/pflag"
)

// Exit statuses, as grep and diff use them. main makes a signal's 128 plus its number.
const (
	exitOK      = 0
	exitFailure = 1
	exitUsage   = 2
)

// The kinds of link LINK names.
const (
	serialLink = "serial"
	tcpLink    = "tcp"
	udpInLink  = "udpin"
	udpOutLink = "udpout"
)

// errNoPassphrase is returned for a --signing-key-file whose first line is empty.
var errNoPassphrase = errors.New("no passphrase on the first line")

// env is where the daemon writes.
type env struct {
	stdout io.Writer
	stderr io.Writer
}

// usageError is a mistake on the command line, for which the daemon exits with exitUsage.
type usageError struct {
	msg string
}

// options are the daemon's flags.
type options struct {
	socket         string
	baud           int
	system         uint8
	component      uint8
	heartbeat      time.Duration
	signingKeyFile string
	timeout        time.Duration
	queue          int
}

// endpoint is what LINK names: a kind of link, and its address, a path for a serial port.
type endpoint struct {
	kind    string
	address string
}

// logger writes the daemon's diagnostics to stderr, each on its own line.
type logger struct {
	mu     sync.Mutex
	stderr io.Writer
}

func (e *usageError) Error() string {
	return e.msg
}

// run parses args, serves the link they name until ctx is done, and returns the exit status.
func run(ctx context.Context, args []string, e env) int {
	fs := pflag.NewFlagSet("mavlinkd", pflag.ContinueOnError)
	fs.SortFlags = false
	fs.Usage = func() {} // run writes the help itself, to stdout, or the error to stderr.
	var o options
	o.define(fs)
	help := fs.BoolP("help", "h", false, "write this help and exit")
	version := fs.Bool("version", false, "write the version and exit")
	err := fs.Parse(args)
	switch {
	case err != nil:
		return usage(e, err)
	case *help:
		writeUsage(e.stdout, fs)

		return exitOK
	case *version:
		_, _ = fmt.Fprintln(e.stdout, "mavlinkd", buildVersion())

		return exitOK
	}

	err = o.run(ctx, fs, fs.Args(), &logger{stderr: e.stderr})
	if _, ok := errors.AsType[*usageError](err); ok {
		return usage(e, err)
	}
	if err != nil {
		_, _ = fmt.Fprintf(e.stderr, "mavlinkd: %v\n", err)

		return exitFailure
	}

	return exitOK
}

// writeUsage writes mavlinkd --help to w.
func writeUsage(w io.Writer, fs *pflag.FlagSet) {
	_, _ = fmt.Fprintf(w, `Usage: mavlinkd [OPTION]... LINK
Hold a MAVLink link open, and serve it to local clients, such as mavlink, on a unix socket.

LINK is a serial port, such as /dev/ttyACM0, udp:[HOST]:PORT to listen on, as a ground station does on
udp::14550, udpout:HOST:PORT to send to, or tcp:HOST:PORT, such as SITL or mavproxy. A link that ended
is opened again. A client writes one request per line, such as get 1:1 BATT_CAPACITY, sub 1:1 json
HEARTBEAT, set 1:1 3 NAME VALUE or cmd 1:1 3 MAV_CMD_COMPONENT_ARM_DISARM 1. It reads one answer per
line, ok or err then what failed, and between them the messages it subscribed to: msg TIME SYS:COMP NAME
FIELDS. Exit status is 1 once something failed, 2 for a mistake on the command line.

Options:
%s`, fs.FlagUsages())
}

// buildVersion returns the module's version, "(devel)" when built from a working tree.
func buildVersion() string {
	info, ok := debug.ReadBuildInfo()
	if !ok {
		return "(unknown)"
	}

	return info.Main.Version
}

// usagef returns a *usageError.
func usagef(format string, args ...any) error {
	return &usageError{msg: fmt.Sprintf(format, args...)}
}

// usage writes err to stderr with a pointer to --help, and returns exitUsage.
func usage(e env, err error) int {
	_, _ = fmt.Fprintf(e.stderr, "mavlinkd: %v\nTry 'mavlinkd --help' for more information.\n", err)

	return exitUsage
}

// define defines the flags on fs.
func (o *options) define(fs *pflag.FlagSet) {
	fs.StringVarP(&o.socket, "socket", "s", defaultSocket(), "listen on the unix socket `PATH`, which $MAVLINK_SOCKET sets the default of")
	fs.IntVarP(&o.baud, "baud", "b", 57600, "the serial port's baud rate `N`, such as 57600 for a telemetry radio or 115200")
	fs.Uint8Var(&o.system, "system", 255, "send as the system `ID`, a ground station's by default")
	fs.Uint8Var(&o.component, "component", 190, "send as the component `ID`, MAV_COMP_ID_MISSIONPLANNER by default")
	fs.DurationVar(&o.heartbeat, "heartbeat", time.Second, "send a HEARTBEAT every `D`, so that the vehicle sees a ground station and streams\nto it; 0 for never")
	fs.StringVar(&o.signingKeyFile, "signing-key-file", "", "sign the frames sent with the SHA-256 of the passphrase on `FILE`'s first line,\n"+
		"as MAVProxy makes the key, and drop those read not signed with it")
	fs.DurationVarP(&o.timeout, "timeout", "t", 2*time.Second, "fail a request not answered within `D`, its wait for the link included, or send it\nagain; 0 for never")
	fs.IntVarP(&o.queue, "queue", "q", 1000, "hold `N` messages at most for a client reading slower than they come, and drop the\nnext ones")
}

// run opens the link operands name, and serves it on the socket until ctx is done.
func (o *options) run(ctx context.Context, fs *pflag.FlagSet, operands []string, log *logger) error {
	e, err := o.check(fs, operands)
	if err != nil {
		return err
	}
	s := newServer(o.timeout, o.queue)
	settings, err := o.settings(s)
	if err != nil {
		return err
	}
	open := opener(e, o.baud, settings)
	// A serial port and a UDP socket listened on fail for good, such as a wrong path or a port taken: at once, then.
	var first *mavlink.Conn
	if e.kind == serialLink || e.kind == udpInLink {
		if first, err = open(ctx); err != nil {
			return err
		}
	}

	l, err := listen(ctx, o.socket)
	if err != nil {
		if first != nil {
			_ = first.Close()
		}

		return err
	}
	defer func() { _ = l.Close() }()

	name := e.kind + ":" + e.address
	if e.kind == serialLink {
		name = e.address
	}
	s.link = newLink(name, open, o.timeout, log)
	ctx, cancel := context.WithCancel(ctx)
	defer cancel()
	ran := make(chan struct{})
	go func() {
		defer close(ran)
		s.link.run(ctx, first)
	}()
	err = serve(ctx, l, s)
	cancel()
	<-ran

	return err
}

// check checks the flags and the operands, and returns the link they name.
func (o *options) check(fs *pflag.FlagSet, operands []string) (endpoint, error) {
	switch {
	case len(operands) == 0:
		return endpoint{}, usagef("missing LINK: a serial port, such as /dev/ttyACM0, udp::14550, udpout:HOST:PORT or tcp:HOST:PORT")
	case len(operands) > 1:
		return endpoint{}, usagef("unexpected operand %q", operands[1])
	case o.system == 0:
		return endpoint{}, usagef("invalid system 0: want 1 to 255, 0 being every system")
	case o.component == 0:
		return endpoint{}, usagef("invalid component 0: want 1 to 255, 0 being every component")
	case o.heartbeat < 0:
		return endpoint{}, usagef("invalid heartbeat %s: want 0, never, or more", o.heartbeat)
	case o.timeout < 0:
		return endpoint{}, usagef("invalid timeout %s: want 0, never, or more", o.timeout)
	case o.queue < 1:
		return endpoint{}, usagef("invalid queue %d: want 1 or more", o.queue)
	}
	if err := checkSocket(o.socket); err != nil {
		return endpoint{}, err
	}
	e, err := parseLink(operands[0])
	if err != nil {
		return endpoint{}, err
	}
	if e.kind != serialLink && fs.Changed("baud") {
		return endpoint{}, usagef("--baud is for a serial port, not %s", operands[0])
	}
	if e.kind == serialLink && !validBaud(o.baud) {
		return endpoint{}, usagef("invalid baud rate %d: want a standard one, such as 57600 or 115200", o.baud)
	}

	return e, nil
}

// parseLink returns the link s names.
func parseLink(s string) (endpoint, error) {
	kind, address, found := strings.Cut(s, ":")
	switch {
	case found && (kind == "tcp" || kind == "udpout"):
		host, port, err := net.SplitHostPort(address)
		if err != nil || host == "" || port == "" {
			return endpoint{}, usagef("invalid LINK %q: want %s:HOST:PORT", s, kind)
		}

		return endpoint{kind: kind, address: address}, nil
	case found && (kind == "udp" || kind == "udpin"):
		if _, port, err := net.SplitHostPort(address); err != nil || port == "" {
			return endpoint{}, usagef("invalid LINK %q: want %s:[HOST]:PORT, such as udp::14550", s, kind)
		}

		return endpoint{kind: udpInLink, address: address}, nil
	case strings.Contains(s, "/"):
		return endpoint{kind: serialLink, address: s}, nil
	default:
		return endpoint{}, usagef("invalid LINK %q: want a serial port's path, udp:[HOST]:PORT, udpout:HOST:PORT or tcp:HOST:PORT", s)
	}
}

// settings returns the options of each Conn over the link, reading the signing key.
func (o *options) settings(s *server) ([]mavlink.Option, error) {
	settings := []mavlink.Option{
		mavlink.WithSystemID(o.system), mavlink.WithComponentID(o.component), mavlink.WithTimeout(o.timeout),
		mavlink.WithHandler(s.route),
	}
	if o.heartbeat > 0 {
		settings = append(settings, mavlink.WithHeartbeat(o.heartbeat, &ardupilotmega.Heartbeat{
			Type: ardupilotmega.MavTypeGcs, Autopilot: ardupilotmega.MavAutopilotInvalid,
			SystemStatus: ardupilotmega.MavStateActive, MavlinkVersion: ardupilotmega.Version,
		}))
	}
	if o.signingKeyFile == "" {
		return settings, nil
	}
	key, err := readKey(o.signingKeyFile)
	if err != nil {
		return nil, err
	}
	radioStatus := (&ardupilotmega.RadioStatus{}).ID()

	// A SiK radio sends its RADIO_STATUS unsigned, which ArduPilot lets through too.
	return append(settings, mavlink.WithSigning(key, 0), mavlink.WithUnsigned(func(f *mavlink.Frame) bool {
		return f.MessageID == radioStatus
	})), nil
}

// readKey returns the signing key of the passphrase on path's first line: its SHA-256.
func readKey(path string) ([32]byte, error) {
	b, err := os.ReadFile(path) //nolint:gosec // Reading the file named on the command line is the point.
	if err != nil {
		return [32]byte{}, err
	}
	line, _, _ := bytes.Cut(b, []byte("\n"))
	line = bytes.TrimSuffix(line, []byte("\r"))
	if len(line) == 0 {
		return [32]byte{}, fmt.Errorf("%s: %w", path, errNoPassphrase)
	}

	return sha256.Sum256(line), nil
}

// logf writes a diagnostic to stderr.
func (l *logger) logf(format string, args ...any) {
	l.mu.Lock()
	defer l.mu.Unlock()
	w := bufio.NewWriter(l.stderr)
	_, _ = fmt.Fprintf(w, "mavlinkd: "+format+"\n", args...)
	_ = w.Flush()
}
