package mavlink_test

import (
	"context"
	"errors"
	"io"
	"net"
	"reflect"
	"sync"
	"testing"
	"testing/synctest"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

func TestConn_Send(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		var in inbox
		a, _ := pipe(t, nil, []mavlink.Option{in.handler()})
		want := make([]mavlink.Message, 0, 3)
		for i := range 3 {
			m := &common.Heartbeat{CustomMode: uint32(i)}
			if err := a.Send(t.Context(), m); err != nil {
				t.Fatal(err)
			}
			want = append(want, m)
		}
		synctest.Wait()
		if got := in.got(); !reflect.DeepEqual(got, want) {
			t.Errorf("got %+v, want %+v", got, want)
		}
	})
}

// Sends from many goroutines are written whole, one at a time, their sequence numbers in the order written.
func TestConn_Send_Concurrent(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		var (
			mu  sync.Mutex
			seq []uint8
		)
		a, _ := pipe(t, nil, []mavlink.Option{mavlink.WithHandler(func(f *mavlink.Frame) {
			mu.Lock()
			defer mu.Unlock()
			seq = append(seq, f.Sequence)
		})})
		var wg sync.WaitGroup
		for range 8 {
			wg.Go(func() {
				for range 40 {
					if err := a.Send(t.Context(), &heartbeat); err != nil {
						t.Error(err)
					}
				}
			})
		}
		wg.Wait()
		synctest.Wait()
		mu.Lock()
		defer mu.Unlock()
		if len(seq) != 320 {
			t.Fatalf("got %d frames, want 320", len(seq))
		}
		for i, s := range seq {
			if s != uint8(i) {
				t.Fatalf("frame %d: sequence %d", i, s)
			}
		}
	})
}

// A ground station asks a vehicle for a parameter, which answers from its handler.
func TestConn_Request(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		var vehicle *mavlink.Conn
		gcs, vehicle := pipe(t, nil, []mavlink.Option{
			mavlink.WithSystemID(1), mavlink.WithComponentID(1),
			mavlink.WithHandler(func(f *mavlink.Frame) {
				var req common.ParamRequestRead
				if f.Decode(&req) == nil {
					_ = vehicle.Send(context.Background(), &common.ParamValue{ParamId: req.ParamId, ParamValue: 1.5})
				}
			}),
		})
		var got common.ParamValue
		err := gcs.Request(t.Context(), &common.ParamRequestRead{TargetSystem: 1, ParamId: "RATE", ParamIndex: -1},
			func(f *mavlink.Frame) bool {
				return f.SystemID == 1 && f.Decode(&got) == nil && got.ParamId == "RATE"
			})
		if err != nil || got.ParamValue != 1.5 {
			t.Errorf("got %+v, %v", got, err)
		}
	})
}

// A request unanswered times out after WithTimeout's timeout, and a watch can be waited for again.
func TestConn_Request_Timeout(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		a, b := pipe(t, []mavlink.Option{mavlink.WithTimeout(2 * time.Second)}, nil)
		start := time.Now()
		err := a.Request(t.Context(), &heartbeat, func(*mavlink.Frame) bool { return true })
		if !errors.Is(err, context.DeadlineExceeded) || time.Since(start) != 2*time.Second {
			t.Errorf("got %v after %v, want a timeout after 2s", err, time.Since(start))
		}

		w := a.Watch(func(f *mavlink.Frame) bool { return f.MessageID == 30 })
		defer w.Stop()
		if err := w.Wait(t.Context()); !errors.Is(err, context.DeadlineExceeded) {
			t.Errorf("got %v, want a timeout", err)
		}
		go func() { _ = b.Send(context.Background(), &common.Attitude{Roll: 1}) }()
		if err := w.Wait(t.Context()); err != nil {
			t.Errorf("got %v, want the attitude", err)
		}

		ctx, cancel := context.WithCancel(t.Context())
		cancel()
		if err := a.Request(ctx, &heartbeat, func(*mavlink.Frame) bool { return true }); !errors.Is(err, context.Canceled) {
			t.Errorf("got %v, want context.Canceled", err)
		}
	})
}

func TestWithHeartbeat(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		var in inbox
		_, _ = pipe(t, []mavlink.Option{mavlink.WithHeartbeat(time.Second, &heartbeat)}, []mavlink.Option{in.handler()})
		time.Sleep(3500 * time.Millisecond)
		synctest.Wait()
		if got := len(in.got()); got != 4 {
			t.Errorf("got %d heartbeats in 3.5s, want 4: at 0, 1, 2 and 3s", got)
		}
	})
}

func TestConn_Close(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		calls := 0
		a, b := pipe(t, []mavlink.Option{mavlink.WithHeartbeat(time.Second, &heartbeat)},
			[]mavlink.Option{mavlink.WithHandler(func(*mavlink.Frame) { calls++ })})
		synctest.Wait() // the heartbeat at 0 is received
		if err := a.Close(); err != nil {
			t.Fatal(err)
		}
		if err := a.Send(t.Context(), &heartbeat); !errors.Is(err, mavlink.ErrClosed) {
			t.Errorf("Send: got %v, want ErrClosed", err)
		}
		if err := a.Request(t.Context(), &heartbeat, nil); !errors.Is(err, mavlink.ErrClosed) {
			t.Errorf("Request: got %v, want ErrClosed", err)
		}
		if err := a.Err(); !errors.Is(err, mavlink.ErrClosed) {
			t.Errorf("Err: got %v, want ErrClosed", err)
		}
		<-b.Done()
		if err := b.Err(); !errors.Is(err, mavlink.ErrConnectionLost) || !errors.Is(err, io.EOF) {
			t.Errorf("other end: got %v, want lost to io.EOF", err)
		}
		if err := b.Send(t.Context(), &heartbeat); !errors.Is(err, mavlink.ErrConnectionLost) {
			t.Errorf("other end: got %v, want lost", err)
		}
		_ = b.Close()
		if calls != 1 {
			t.Errorf("handler called %d times, want once: the heartbeat at 0", calls)
		}
	})
}

// A write that blocks past the timeout, nothing written, leaves the Conn in step.
func TestConn_Send_Timeout(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		x, y := net.Pipe()
		c := mavlink.NewConn(x, common.Dialect, mavlink.WithTimeout(time.Second))
		defer func() { _ = c.Close() }()
		if err := c.Send(t.Context(), &heartbeat); !errors.Is(err, context.DeadlineExceeded) {
			t.Fatalf("got %v, want a timeout", err)
		}
		r := mavlink.NewReader(y, common.Dialect)
		go func() { _ = c.Send(context.Background(), &heartbeat) }()
		f, err := r.Read()
		if err != nil || f.Sequence != 1 {
			t.Errorf("got %+v, %v, want the next frame, whole", f, err)
		}
		_ = y.Close()
	})
}

// Frames dropped go to WithInvalid, and those after them to the handler.
func TestWithInvalid(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		x, y := net.Pipe()
		var in inbox
		var invalid []error
		c := mavlink.NewConn(x, common.Dialect, in.handler(), mavlink.WithInvalid(func(err error) {
			if errors.Is(err, mavlink.ErrIncompatible) {
				invalid = append(invalid, err)
			}
		}))
		defer func() { _ = c.Close() }()
		if _, err := y.Write(frame(frameF + frameA)); err != nil {
			t.Fatal(err)
		}
		synctest.Wait()
		if len(invalid) != 1 || len(in.got()) != 1 {
			t.Errorf("got %v and %d frames, want frame F dropped, then frame A", invalid, len(in.got()))
		}
		_ = y.Close()
	})
}

func TestConn_Signing(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		var signed, open inbox
		var refused []error
		a, b := pipe(t,
			[]mavlink.Option{mavlink.WithSigning(key, 1), signed.handler(), mavlink.WithInvalid(func(err error) {
				refused = append(refused, err)
			})},
			[]mavlink.Option{open.handler()},
		)
		if err := a.Send(t.Context(), &heartbeat); err != nil {
			t.Fatal(err)
		}
		if err := b.Send(t.Context(), &heartbeat); err != nil {
			t.Fatal(err)
		}
		synctest.Wait()
		if len(open.got()) != 1 {
			t.Errorf("without a key: got %d frames, want the signed one", len(open.got()))
		}
		if len(signed.got()) != 0 || len(refused) != 1 || !errors.Is(refused[0], mavlink.ErrUnsigned) {
			t.Errorf("with a key: got %d frames and %v, want the unsigned one refused", len(signed.got()), refused)
		}
	})
}
