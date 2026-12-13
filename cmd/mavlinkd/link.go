package main

import (
	"context"
	"errors"
	"fmt"
	"sync"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
)

// The wait before opening the link again, doubling from first to last while it fails.
const (
	firstBackoff = time.Second
	lastBackoff  = time.Minute
)

// errNoLink is wrapped by a request's error once its time ran out waiting for the link.
var errNoLink = errors.New("no link")

// link holds the Conn over the link, opened again once it ended: a serial port unplugged then plugged back, SITL or
// mavproxy restarted.
type link struct {
	// name is LINK, for the diagnostics.
	name    string
	open    func(ctx context.Context) (*mavlink.Conn, error)
	timeout time.Duration
	log     *logger

	// mu guards conn, connected and lost.
	mu sync.Mutex
	// conn is nil while the link is down. connected is closed once it is set, and replaced once it is lost.
	conn      *mavlink.Conn
	connected chan struct{}
	// lost is why the last Conn, or the last opening, failed.
	lost error
}

// opener returns what opens the link e names, a Conn with settings.
func opener(e endpoint, baud int, settings []mavlink.Option) func(ctx context.Context) (*mavlink.Conn, error) {
	d := ardupilotmega.Dialect
	switch e.kind {
	case serialLink:
		return func(context.Context) (*mavlink.Conn, error) {
			port, err := openSerial(e.address, baud)
			if err != nil {
				return nil, err
			}

			return mavlink.NewConn(port, d, settings...), nil
		}
	case udpInLink:
		return func(context.Context) (*mavlink.Conn, error) {
			socket, err := mavlink.ListenUDP(e.address)
			if err != nil {
				return nil, err
			}

			return mavlink.NewConn(socket, d, settings...), nil
		}
	case udpOutLink:
		return func(ctx context.Context) (*mavlink.Conn, error) {
			return mavlink.Dial(ctx, "udp", e.address, d, settings...)
		}
	default:
		return func(ctx context.Context) (*mavlink.Conn, error) {
			return mavlink.Dial(ctx, "tcp", e.address, d, settings...)
		}
	}
}

// newLink returns the link named name, opened with open, a request waiting for it at most timeout.
func newLink(name string, open func(ctx context.Context) (*mavlink.Conn, error), timeout time.Duration,
	log *logger,
) *link {
	return &link{name: name, open: open, timeout: timeout, log: log, connected: make(chan struct{})}
}

// run holds the link, first, unless nil, then opened again each time it ends, until ctx is done, and then closes it.
func (l *link) run(ctx context.Context, first *mavlink.Conn) {
	conn, backoff, lost := first, firstBackoff, false
	for {
		if conn == nil {
			var err error
			if conn, err = l.dial(ctx); err != nil {
				if ctx.Err() != nil {
					return
				}
				l.disconnect(err)
				l.log.logf("cannot open %s: %v; trying again in %s", l.name, err, backoff)
				if !sleep(ctx, backoff) {
					return
				}
				backoff = min(2*backoff, lastBackoff)

				continue
			}
		}
		if lost {
			l.log.logf("link to %s up again", l.name)
		}
		backoff, lost = firstBackoff, true
		l.mu.Lock()
		l.conn = conn
		close(l.connected)
		l.mu.Unlock()

		select {
		case <-conn.Done():
			l.disconnect(conn.Err())
			l.log.logf("link to %s lost: %v; opening it again in %s", l.name, conn.Err(), backoff)
			conn = nil
			if !sleep(ctx, backoff) {
				return
			}
			backoff = min(2*backoff, lastBackoff)
		case <-ctx.Done():
			l.disconnect(mavlink.ErrClosed)
			_ = conn.Close()

			return
		}
	}
}

// wait returns the Conn once the link is up, or an error wrapping errNoLink once ctx is done, or the timeout passed.
func (l *link) wait(ctx context.Context) (*mavlink.Conn, error) {
	if l.timeout > 0 {
		var cancel context.CancelFunc
		ctx, cancel = context.WithTimeout(ctx, l.timeout)
		defer cancel()
	}
	for {
		l.mu.Lock()
		conn, connected, lost := l.conn, l.connected, l.lost
		l.mu.Unlock()
		if conn != nil {
			return conn, nil
		}
		select {
		case <-connected:
		case <-ctx.Done():
			if lost == nil {
				return nil, fmt.Errorf("%w to %s", errNoLink, l.name)
			}

			return nil, fmt.Errorf("%w to %s: %w", errNoLink, l.name, lost)
		}
	}
}

// dial opens the link, within the timeout. A Conn opened as ctx was done is closed.
func (l *link) dial(ctx context.Context) (*mavlink.Conn, error) {
	opening := ctx
	if l.timeout > 0 {
		var cancel context.CancelFunc
		opening, cancel = context.WithTimeout(ctx, l.timeout)
		defer cancel()
	}
	conn, err := l.open(opening)
	if err == nil && ctx.Err() != nil {
		_ = conn.Close()

		return nil, ctx.Err()
	}

	return conn, err
}

// disconnect forgets the Conn, lost to err.
func (l *link) disconnect(err error) {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.conn != nil {
		l.connected = make(chan struct{})
	}
	l.conn, l.lost = nil, err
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
