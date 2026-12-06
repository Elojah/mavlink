package mavlink

import (
	"context"
	"errors"
	"io"
	"os"
	"slices"
	"sync"
	"sync/atomic"
	"time"
)

// Conn is a MAVLink link: a serial port, a TCP connection or UDP, from NewConn to its end. Frames read go to
// WithHandler's handler, in order, and to the Watches waiting for them; messages are sent with Send, one at a time.
// It is safe for concurrent use.
type Conn struct {
	rwc     io.ReadWriteCloser
	config  config
	reader  *Reader
	writer  *Writer
	stopped context.Context //nolint:containedctx // canceled by Close and at the end, for the heartbeat's sends
	stop    context.CancelFunc

	// sem holds the writer's token: one Send writes at a time, in the order of their sequence numbers.
	sem chan struct{}
	// buf is the frame being written, under sem.
	buf []byte

	mu      sync.Mutex
	watches []*Watch
	// cause is why the link was lost by a write, read once the reader stops.
	cause error

	closed    atomic.Bool
	closeOnce sync.Once
	closeRWC  sync.Once
	// done is closed once the reader stopped, err set before: then nothing reaches the handler any more.
	done  chan struct{}
	err   error
	beats sync.WaitGroup
}

// Watch waits for a frame read on a Conn, from Conn.Watch: see Conn.Request.
type Watch struct {
	conn   *Conn
	accept func(*Frame) bool
	done   chan struct{}
}

// NewConn returns a Conn over rwc, reading and writing d's messages, until Close or rwc's end. Every Option applies.
func NewConn(rwc io.ReadWriteCloser, d Dialect, options ...Option) *Conn {
	cfg := newConfig(options)
	s := cfg.signing()
	stopped, stop := context.WithCancel(context.Background())
	c := &Conn{
		rwc:     rwc,
		config:  cfg,
		reader:  newReader(rwc, d, s),
		writer:  newWriter(rwc, d, &cfg, s),
		stopped: stopped,
		stop:    stop,
		sem:     make(chan struct{}, 1),
		buf:     make([]byte, 0, MaxFrameLen),
		done:    make(chan struct{}),
	}
	c.sem <- struct{}{}
	go c.read()
	if cfg.heartbeat > 0 && cfg.beat != nil {
		c.beats.Add(1)
		go c.heartbeat()
	}

	return c
}

// SystemID returns the system ID of the frames c writes.
func (c *Conn) SystemID() uint8 {
	return c.config.systemID
}

// ComponentID returns the component ID of the frames c writes.
func (c *Conn) ComponentID() uint8 {
	return c.config.componentID
}

// Send writes m's frame, after those sent before, and returns once it is written: on a UDP or serial link, whether
// anything received it is unknown. It is bounded by ctx and WithTimeout's timeout, and fails with a *RequestError,
// before writing, for a message it cannot encode. A write that failed, or timed out in the middle of a frame, ends the
// Conn: the rest of the frame would be read with the next.
func (c *Conn) Send(ctx context.Context, m Message) error {
	return c.send(newBound(ctx, c.config.timeout), m)
}

// Watch starts watching the frames read for one accept returns true for, before a request is sent, so that its
// answer cannot come before. accept runs on the goroutine reading the link, before the handler, holding c's lock: it
// must not block, nor call c, and the frame is valid until it returns. Stop it once done.
func (c *Conn) Watch(accept func(*Frame) bool) *Watch {
	w := &Watch{conn: c, accept: accept, done: make(chan struct{})}
	c.mu.Lock()
	defer c.mu.Unlock()
	c.watches = append(c.watches, w)

	return w
}

// Request sends m, then waits for a frame accept returns true for: Watch, Send, then Wait, within one bound, ctx and
// WithTimeout's timeout. Nothing is sent again: a request lost on a UDP or serial link times out.
func (c *Conn) Request(ctx context.Context, m Message, accept func(*Frame) bool) error {
	b := newBound(ctx, c.config.timeout)
	w := c.Watch(accept)
	defer w.Stop()
	if err := c.send(b, m); err != nil {
		return err
	}

	return w.wait(b)
}

// Done returns a channel closed once c ended: closed, or lost.
func (c *Conn) Done() <-chan struct{} {
	return c.done
}

// Err returns nil until c ended, then ErrClosed if closed, or an error matching ErrConnectionLost, which wraps the
// cause.
func (c *Conn) Err() error {
	select {
	case <-c.done:
		return c.err
	default:
		return nil
	}
}

// Close closes the link, and returns once the goroutines reading it and sending heartbeats are done: the handler is
// not called after. The handler must not call it. Then every method returns ErrClosed.
func (c *Conn) Close() error {
	var err error
	c.closeOnce.Do(func() {
		c.closed.Store(true)
		c.stop()
		err = c.closeLink()
		<-c.done
		c.beats.Wait()
	})

	return err
}

// Wait returns once a frame read since Watch was accepted, or fails with ctx's error, context.DeadlineExceeded after
// WithTimeout's timeout, or the Conn's error once it ended. It may be called again after a timeout: frames are watched
// until Stop.
func (w *Watch) Wait(ctx context.Context) error {
	return w.wait(newBound(ctx, w.conn.config.timeout))
}

// Stop stops watching. A frame accepted before stays accepted.
func (w *Watch) Stop() {
	c := w.conn
	c.mu.Lock()
	defer c.mu.Unlock()
	if i := slices.Index(c.watches, w); i >= 0 {
		c.watches = slices.Delete(c.watches, i, i+1)
	}
}

func (w *Watch) wait(b bound) error {
	select {
	case <-w.done:
		return nil
	default:
	}
	if err := b.err(); err != nil {
		return err
	}
	t, stop := b.timer()
	defer stop()
	select {
	case <-w.done:
		return nil
	case <-b.ctx.Done():
		return b.ctx.Err()
	case <-t:
		return context.DeadlineExceeded
	case <-w.conn.done:
		select {
		case <-w.done: // accepted by the last frame read
			return nil
		default:
			return w.conn.endErr()
		}
	}
}

func (c *Conn) send(b bound, m Message) error {
	if c.closed.Load() {
		return ErrClosed
	}
	if err := c.acquire(b); err != nil {
		return err
	}
	defer func() { c.sem <- struct{}{} }()
	select {
	case <-c.done:
		return c.endErr()
	default:
	}

	frame, err := c.writer.Append(c.buf[:0], m)
	if err != nil {
		return err
	}
	c.buf = frame[:0]
	stop := watchWrite(b, c.rwc)
	n, err := c.rwc.Write(frame)
	stop()
	switch {
	case err == nil:
		return nil
	case c.closed.Load():
		return ErrClosed
	case n == 0 && errors.Is(err, os.ErrDeadlineExceeded):
		// Nothing written: the link is still in step.
		if berr := b.err(); berr != nil {
			return berr
		}

		return context.DeadlineExceeded
	default:
		c.lose(err)

		return &lostError{cause: err}
	}
}

// acquire takes the writer's token, within b, or fails once c ended.
func (c *Conn) acquire(b bound) error {
	if err := b.err(); err != nil {
		return err
	}
	select {
	case <-c.sem:
		return nil
	default:
	}
	t, stop := b.timer()
	defer stop()
	select {
	case <-c.sem:
		return nil
	case <-b.ctx.Done():
		return b.ctx.Err()
	case <-t:
		return context.DeadlineExceeded
	case <-c.done:
		return c.endErr()
	}
}

// read reads frames until the link ends, handing each to the watches, then to the handler.
func (c *Conn) read() {
	for {
		f, err := c.reader.Read()
		if err != nil {
			if errors.Is(err, ErrInvalidFrame) {
				if c.config.invalid != nil {
					c.config.invalid(err)
				}

				continue
			}
			c.end(err)

			return
		}
		c.offer(f)
		if c.config.handler != nil {
			c.config.handler(f)
		}
	}
}

// offer hands f to each watch, and ends those that accept it.
func (c *Conn) offer(f *Frame) {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.watches = slices.DeleteFunc(c.watches, func(w *Watch) bool {
		if w.accept(f) {
			close(w.done)

			return true
		}

		return false
	})
}

// end records why the reader stopped, closes the link, and closes done.
func (c *Conn) end(readErr error) {
	c.mu.Lock()
	cause := c.cause
	c.mu.Unlock()
	switch {
	case c.closed.Load():
		c.err = ErrClosed
	case cause != nil:
		c.err = &lostError{cause: cause}
	default:
		c.err = &lostError{cause: readErr}
	}
	c.stop()
	_ = c.closeLink()
	close(c.done)
}

// lose ends c for cause, a write's error: closing the link stops the reader, which reports cause.
func (c *Conn) lose(cause error) {
	c.mu.Lock()
	if c.cause == nil {
		c.cause = cause
	}
	c.mu.Unlock()
	_ = c.closeLink()
}

// closeLink closes rwc once, whoever comes first: Close, a write lost, or the reader's end.
func (c *Conn) closeLink() error {
	var err error
	c.closeRWC.Do(func() { err = c.rwc.Close() })

	return err
}

// endErr is a method's error once c ended: ErrClosed after Close, else why it ended.
func (c *Conn) endErr() error {
	if c.closed.Load() {
		return ErrClosed
	}
	<-c.done

	return c.err
}

// heartbeat sends the heartbeat every period, from now until c ends.
func (c *Conn) heartbeat() {
	defer c.beats.Done()
	t := time.NewTicker(c.config.heartbeat)
	defer t.Stop()
	for {
		_ = c.send(newBound(c.stopped, c.config.timeout), c.config.beat)
		select {
		case <-t.C:
		case <-c.done:
			return
		}
	}
}
