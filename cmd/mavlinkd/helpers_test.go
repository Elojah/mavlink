package main

import (
	"bufio"
	"bytes"
	"context"
	"errors"
	"io"
	"net"
	"os"
	"path/filepath"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
	"github.com/elojah/mavlink/vehicle"
)

// wait bounds what a test waits for: a line, the daemon to listen.
const wait = 5 * time.Second

// syncBuffer is a bytes.Buffer safe for concurrent use.
type syncBuffer struct {
	mu sync.Mutex
	b  bytes.Buffer
}

// conn is a client's connection to the daemon.
type conn struct {
	net.Conn

	t *testing.T
	r *bufio.Reader
}

// autopilot is the far end of the daemon's link, over TCP, scripted by the test: it writes frames from any system, and
// reads the daemon's, but its heartbeats.
type autopilot struct {
	address string
	// links holds each link accepted.
	links chan net.Conn
}

// received is a message an autopilot read.
type received struct {
	system, component uint8
	m                 mavlink.Message
}

func (b *syncBuffer) Write(p []byte) (int, error) {
	b.mu.Lock()
	defer b.mu.Unlock()

	return b.b.Write(p)
}

func (b *syncBuffer) String() string {
	b.mu.Lock()
	defer b.mu.Unlock()

	return b.b.String()
}

// runWith runs args until ctx is done, and returns the exit status, stdout and stderr.
func runWith(ctx context.Context, args ...string) (int, string, string) {
	var stdout, stderr syncBuffer
	code := run(ctx, args, env{stdout: &stdout, stderr: &stderr})

	return code, stdout.String(), stderr.String()
}

// socketPath returns a path for a unix socket, short enough for sun_path, which t.TempDir's may not be.
func socketPath(t *testing.T) string {
	t.Helper()
	dir, err := os.MkdirTemp("", "mavlinkd") //nolint:usetesting // t.TempDir's, named for the test, may pass 108 bytes
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { _ = os.RemoveAll(dir) })

	return filepath.Join(dir, "s")
}

// start runs the daemon with args until the test ends, and returns its socket's path once it listens, and its
// stderr. At the end, it checks the daemon exited with 0, removed its socket, and wrote nothing to stdout.
func start(t *testing.T, args ...string) (string, *syncBuffer) {
	t.Helper()
	path := socketPath(t)
	ctx, cancel := context.WithCancel(context.Background())
	var stdout, stderr syncBuffer
	ran := make(chan int, 1)
	go func() { ran <- run(ctx, append([]string{"-s", path}, args...), env{stdout: &stdout, stderr: &stderr}) }()
	t.Cleanup(func() {
		cancel()
		if code := <-ran; code != exitOK || stdout.String() != "" {
			t.Errorf("got %d, stdout %q, stderr %q, want %d and nothing written", code, stdout.String(), stderr.String(),
				exitOK)
		}
		if _, err := os.Stat(path); !os.IsNotExist(err) {
			t.Errorf("the socket is left: %v", err)
		}
	})
	for deadline := time.Now().Add(wait); ; {
		if _, err := os.Stat(path); err == nil {
			return path, &stderr
		}
		select {
		case code := <-ran:
			t.Fatalf("the daemon exited with %d: %s", code, stderr.String())
		default:
		}
		if time.Now().After(deadline) {
			t.Fatal("the daemon does not listen")
		}
		time.Sleep(10 * time.Millisecond)
	}
}

// dial connects to the daemon listening on path.
func dial(t *testing.T, path string) *conn {
	t.Helper()
	var dialer net.Dialer
	c, err := dialer.DialContext(t.Context(), "unix", path)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { _ = c.Close() })

	return &conn{t: t, Conn: c, r: bufio.NewReader(c)}
}

// ask sends request, and returns the answer's line, without its newline.
func (c *conn) ask(request string) string {
	c.t.Helper()
	if _, err := io.WriteString(c, request+"\n"); err != nil {
		c.t.Fatal(err)
	}

	return c.line()
}

// line returns the next line, without its newline.
func (c *conn) line() string {
	c.t.Helper()
	_ = c.SetReadDeadline(time.Now().Add(wait))
	line, err := c.r.ReadString('\n')
	if err != nil {
		c.t.Fatalf("reading a line: %q, %v", line, err)
	}

	return strings.TrimSuffix(line, "\n")
}

// message returns the next line, a msg line, its TIME checked then replaced with T.
func (c *conn) message() string {
	c.t.Helper()
	line := c.line()
	fields := strings.SplitN(line, " ", 3)
	if len(fields) < 3 || fields[0] != "msg" {
		c.t.Fatalf("got %q, want a msg line", line)
	}
	at, err := time.Parse(time.RFC3339, fields[1])
	if err != nil || len(fields[1]) != len("2006-01-02T15:04:05.000Z") || time.Since(at) > time.Minute {
		c.t.Errorf("TIME %q: %v, want now in UTC, to the millisecond", fields[1], err)
	}

	return "msg T " + fields[2]
}

// serveVehicle serves v over TCP on 127.0.0.1, a link at a time, until the test ends, and returns its address. With
// drop, it closes its first link once accepted.
func serveVehicle(t *testing.T, v *vehicle.Vehicle, drop bool) string {
	t.Helper()
	var lc net.ListenConfig
	l, err := lc.Listen(t.Context(), "tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	var served sync.WaitGroup
	t.Cleanup(func() {
		cancel()
		_ = l.Close()
		served.Wait()
	})
	served.Go(func() {
		for first := true; ; first = false {
			c, err := l.Accept()
			if err != nil {
				return
			}
			if first && drop {
				_ = c.Close()

				continue
			}
			if err := v.Serve(ctx, c); err != nil && !errors.Is(err, mavlink.ErrConnectionLost) {
				t.Errorf("Serve returned %v", err)
			}
		}
	})

	return l.Addr().String()
}

// newAutopilot listens on TCP on 127.0.0.1 until the test ends.
func newAutopilot(t *testing.T) *autopilot {
	t.Helper()
	var lc net.ListenConfig
	l, err := lc.Listen(t.Context(), "tcp", "127.0.0.1:0")
	if err != nil {
		t.Fatal(err)
	}
	a := &autopilot{address: l.Addr().String(), links: make(chan net.Conn, 4)}
	var accepted []net.Conn
	done := make(chan struct{})
	go func() {
		defer close(done)
		for {
			c, err := l.Accept()
			if err != nil {
				return
			}
			accepted = append(accepted, c)
			a.links <- c
		}
	}()
	t.Cleanup(func() {
		_ = l.Close()
		<-done
		for _, c := range accepted {
			_ = c.Close()
		}
	})

	return a
}

// accept returns the next link, and the messages it reads.
func (a *autopilot) accept(t *testing.T) (net.Conn, <-chan received) {
	t.Helper()
	select {
	case c := <-a.links:
		frames := make(chan received, 64)
		go func() {
			defer close(frames)
			r := mavlink.NewReader(c, ardupilotmega.Dialect)
			for {
				f, err := r.Read()
				if errors.Is(err, mavlink.ErrInvalidFrame) {
					continue
				}
				if err != nil {
					return
				}
				m, err := f.Message()
				if _, beat := m.(*ardupilotmega.Heartbeat); err != nil || beat {
					continue
				}
				select { // never held up: the daemon would be, writing
				case frames <- received{system: f.SystemID, component: f.ComponentID, m: m}:
				default:
				}
			}
		}()

		return c, frames
	case <-time.After(wait):
		t.Fatal("the daemon does not dial")

		return nil, nil
	}
}

// send writes m to link, from system and component.
func send(t *testing.T, link net.Conn, system, component uint8, m mavlink.Message) {
	t.Helper()
	w := mavlink.NewWriter(link, ardupilotmega.Dialect, mavlink.WithSystemID(system), mavlink.WithComponentID(component))
	if err := w.Write(m); err != nil {
		t.Fatal(err)
	}
}
