package bench_test

import (
	"bytes"
	"context"
	"errors"
	"io"
	"math/rand/v2"
	"net"
	"testing"

	"github.com/bluenviron/gomavlib/v4"
	gardupilotmega "github.com/bluenviron/gomavlib/v4/pkg/dialects/ardupilotmega"
	gcommon "github.com/bluenviron/gomavlib/v4/pkg/dialects/common"
	"github.com/bluenviron/gomavlib/v4/pkg/frame"
	"github.com/bluenviron/gomavlib/v4/pkg/message"
	"github.com/bluenviron/gomavlib/v4/pkg/streamwriter"
	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
	"github.com/elojah/mavlink/dialect/common"
)

// pair is a message in both libraries, holding the same values.
type pair struct {
	name   string
	ours   mavlink.Message
	theirs message.Message
	// decode decodes a frame of the message into a value it reuses, as a caller reading a stream of it would.
	decode func(*mavlink.Frame) error
}

var (
	heartbeat = pair{"HEARTBEAT",
		&common.Heartbeat{Type: common.MavTypeQuadrotor, Autopilot: common.MavAutopilotArdupilotmega,
			BaseMode: common.MavModeFlagCustomModeEnabled | common.MavModeFlagSafetyArmed, CustomMode: 4,
			SystemStatus: common.MavStateActive, MavlinkVersion: 3},
		&gcommon.MessageHeartbeat{Type: gcommon.MAV_TYPE_QUADROTOR, Autopilot: gcommon.MAV_AUTOPILOT_ARDUPILOTMEGA,
			BaseMode: gcommon.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | gcommon.MAV_MODE_FLAG_SAFETY_ARMED, CustomMode: 4,
			SystemStatus: gcommon.MAV_STATE_ACTIVE, MavlinkVersion: 3},
		decoder[common.Heartbeat]()}
	sysStatus = pair{"SYS_STATUS",
		&common.SysStatus{VoltageBattery: 12600, CurrentBattery: 1520, BatteryRemaining: 87, Load: 312},
		&gcommon.MessageSysStatus{VoltageBattery: 12600, CurrentBattery: 1520, BatteryRemaining: 87, Load: 312},
		decoder[common.SysStatus]()}
	attitude = pair{"ATTITUDE",
		&common.Attitude{TimeBootMs: 123456, Roll: 0.01, Pitch: -0.02, Yaw: 1.57, Rollspeed: 0.001},
		&gcommon.MessageAttitude{TimeBootMs: 123456, Roll: 0.01, Pitch: -0.02, Yaw: 1.57, Rollspeed: 0.001},
		decoder[common.Attitude]()}
	globalPosition = pair{"GLOBAL_POSITION_INT",
		&common.GlobalPositionInt{TimeBootMs: 123456, Lat: 473977420, Lon: 85455940, Alt: 488000, RelativeAlt: 20000, Hdg: 9000},
		&gcommon.MessageGlobalPositionInt{TimeBootMs: 123456, Lat: 473977420, Lon: 85455940, Alt: 488000, RelativeAlt: 20000, Hdg: 9000},
		decoder[common.GlobalPositionInt]()}
	vfrHud = pair{"VFR_HUD",
		&common.VfrHud{Airspeed: 12.5, Groundspeed: 12.1, Heading: 90, Throttle: 45, Alt: 488.2, Climb: 0.3},
		&gcommon.MessageVfrHud{Airspeed: 12.5, Groundspeed: 12.1, Heading: 90, Throttle: 45, Alt: 488.2, Climb: 0.3},
		decoder[common.VfrHud]()}
	gpsRawInt = pair{"GPS_RAW_INT",
		&common.GpsRawInt{TimeUsec: 123456789, FixType: common.GpsFixType3dFix, Lat: 473977420, Lon: 85455940, Alt: 488000,
			SatellitesVisible: 14, HAcc: 800},
		&gcommon.MessageGpsRawInt{TimeUsec: 123456789, FixType: gcommon.GPS_FIX_TYPE_3D_FIX, Lat: 473977420, Lon: 85455940,
			Alt: 488000, SatellitesVisible: 14, HAcc: 800},
		decoder[common.GpsRawInt]()}
	statustext = pair{"STATUSTEXT",
		&common.Statustext{Severity: common.MavSeverityInfo, Text: "PreArm: Battery 1 low voltage"},
		&gcommon.MessageStatustext{Severity: gcommon.MAV_SEVERITY_INFO, Text: "PreArm: Battery 1 low voltage"},
		decoder[common.Statustext]()}
	paramValue = pair{"PARAM_VALUE",
		&common.ParamValue{ParamId: "BATT_CAPACITY", ParamValue: 5200, ParamType: common.MavParamTypeReal32, ParamCount: 900, ParamIndex: 42},
		&gcommon.MessageParamValue{ParamId: "BATT_CAPACITY", ParamValue: 5200, ParamType: gcommon.MAV_PARAM_TYPE_REAL32,
			ParamCount: 900, ParamIndex: 42},
		decoder[common.ParamValue]()}

	// single is what Encode and Decode measure, one message at a time: a heartbeat, the smallest; a message with
	// extensions; one with a string, long or short.
	single = []pair{heartbeat, attitude, gpsRawInt, statustext, paramValue}
	// telemetry is what an autopilot streams, as Stream parses it.
	telemetry = []pair{heartbeat, sysStatus, attitude, globalPosition, vfrHud, gpsRawInt}
)

func decoder[T any, PT interface {
	*T
	mavlink.Message
}]() func(*mavlink.Frame) error {
	m := PT(new(T))

	return func(f *mavlink.Frame) error { return f.Decode(m) }
}

// Both libraries encode each pair into the same bytes, and parse the same frames from the stream.
func TestPairs(t *testing.T) {
	t.Parallel()
	rw := newRW(t, gcommon.Dialect)
	for _, p := range append(single, telemetry...) {
		for _, signed := range []bool{false, true} {
			var options []mavlink.Option
			if signed {
				options = append(options, mavlink.WithSigning(key, 1))
			}
			o, th := ours(t, common.Dialect, p.ours, options...), theirs(t, rw, p.theirs, streamwriter.V2, signed)
			if signed { // the timestamp, from the clock, differs: the signature too
				o, th = o[:len(o)-13], th[:len(th)-13]
			}
			if !bytes.Equal(o, th) {
				t.Errorf("%s, signed %t:\n mavlink  % x\n gomavlib % x", p.name, signed, o, th)
			}
		}
	}
	b := stream(t)
	o := parseOurs(t, mavlink.NewReader(bytes.NewReader(b), common.Dialect))
	th := parseTheirs(t, newFrameReader(t, bytes.NewReader(b), rw, false))
	if o != th || o != 64*len(telemetry) {
		t.Errorf("stream: mavlink parsed %d frames, gomavlib %d, want %d", o, th, 64*len(telemetry))
	}
}

// Encoding a message into a frame and writing it, as Conn.Send and Node.WriteMessageAll do on their link.
func BenchmarkEncode(b *testing.B) {
	rw := newRW(b, gcommon.Dialect)
	for _, signed := range []bool{false, true} {
		var options []mavlink.Option
		name := "frame=v2"
		if signed {
			options, name = append(options, mavlink.WithSigning(key, 1)), "frame=signed"
		}
		for _, p := range single {
			b.Run(name+"/msg="+p.name+"/lib=mavlink", func(b *testing.B) {
				w := mavlink.NewWriter(io.Discard, common.Dialect, options...)
				b.ReportAllocs()
				for b.Loop() {
					if err := w.Write(p.ours); err != nil {
						b.Fatal(err)
					}
				}
			})
			b.Run(name+"/msg="+p.name+"/lib=gomavlib", func(b *testing.B) {
				w := newStreamWriter(b, io.Discard, rw, streamwriter.V2, signed)
				b.ReportAllocs()
				for b.Loop() {
					if err := w.Write(p.theirs); err != nil {
						b.Fatal(err)
					}
				}
			})
		}
	}
}

// Reading a frame and decoding it into its message, from a stream of the same message, checksum checked: into a value
// reused by the library, which can, into a new one by gomavlib, which cannot.
func BenchmarkDecode(b *testing.B) {
	rw := newRW(b, gcommon.Dialect)
	for _, p := range single {
		var s bytes.Buffer
		w := mavlink.NewWriter(&s, common.Dialect)
		for range 64 {
			if err := w.Write(p.ours); err != nil {
				b.Fatal(err)
			}
		}
		b.Run("msg="+p.name+"/lib=mavlink", func(b *testing.B) {
			src := bytes.NewReader(s.Bytes())
			r := mavlink.NewReader(src, common.Dialect)
			b.ReportAllocs()
			for b.Loop() {
				f, err := r.Read()
				if errors.Is(err, io.EOF) {
					src.Reset(s.Bytes())
					f, err = r.Read()
				}
				if err != nil {
					b.Fatal(err)
				}
				if err := p.decode(f); err != nil {
					b.Fatal(err)
				}
			}
		})
		b.Run("msg="+p.name+"/lib=gomavlib", func(b *testing.B) {
			src := bytes.NewReader(s.Bytes())
			r := newFrameReader(b, src, rw, false)
			b.ReportAllocs()
			for b.Loop() {
				f, err := r.Read()
				if errors.Is(err, io.EOF) {
					src.Reset(s.Bytes())
					r.BufByteReader.Reset(src)
					f, err = r.Read()
				}
				if err != nil {
					b.Fatal(err)
				}
				if _, raw := f.GetMessage().(*message.MessageRaw); raw {
					b.Fatal("not decoded")
				}
			}
		})
	}
}

// Parsing a stream of telemetry, with noise between frames, each frame decoded into a new message: the library's
// Frame.Message, which allocates, as gomavlib does.
func BenchmarkStream(b *testing.B) {
	rw := newRW(b, gcommon.Dialect)
	s := stream(b)
	b.Run("lib=mavlink", func(b *testing.B) {
		src := bytes.NewReader(s)
		r := mavlink.NewReader(src, common.Dialect)
		b.SetBytes(int64(len(s)))
		b.ReportAllocs()
		for b.Loop() {
			src.Reset(s)
			parseOurs(b, r)
		}
	})
	b.Run("lib=gomavlib", func(b *testing.B) {
		src := bytes.NewReader(s)
		r := newFrameReader(b, src, rw, false)
		b.SetBytes(int64(len(s)))
		b.ReportAllocs()
		for b.Loop() {
			src.Reset(s)
			r.BufByteReader.Reset(src)
			parseTheirs(b, r)
		}
	})
}

// A message sent from one end of net.Pipe until received at the other, decoded: Conn.Send to a handler, against
// Node.WriteMessageAll to Node.Events.
func BenchmarkRoundTrip(b *testing.B) {
	b.Run("lib=mavlink", func(b *testing.B) {
		x, y := net.Pipe()
		received := make(chan struct{})
		var att common.Attitude
		gcs := mavlink.NewConn(x, common.Dialect)
		vehicle := mavlink.NewConn(y, common.Dialect, mavlink.WithHandler(func(f *mavlink.Frame) {
			if f.Decode(&att) == nil {
				received <- struct{}{}
			}
		}))
		b.Cleanup(func() {
			_ = gcs.Close()
			_ = vehicle.Close()
		})
		b.ReportAllocs()
		for b.Loop() {
			if err := gcs.Send(context.Background(), attitude.ours); err != nil {
				b.Fatal(err)
			}
			<-received
		}
	})
	b.Run("lib=gomavlib", func(b *testing.B) {
		x, y := net.Pipe()
		gcs, vehicle := newNode(b, x), newNode(b, y)
		go func() {
			for range gcs.Events() { //nolint:revive // drained, so that the node never blocks
			}
		}()
		b.ReportAllocs()
		for b.Loop() {
			if err := gcs.WriteMessageAll(attitude.theirs); err != nil {
				b.Fatal(err)
			}
			for e := range vehicle.Events() {
				if f, ok := e.(*gomavlib.EventFrame); ok {
					if _, ok := f.Message().(*gcommon.MessageAttitude); !ok {
						b.Fatalf("got %T", f.Message())
					}

					break
				}
			}
		}
	})
}

// Getting ready to read and write ardupilotmega: gomavlib builds an encoder of each message by reflection, the library
// has none to build.
func BenchmarkSetup(b *testing.B) {
	b.Run("lib=mavlink", func(b *testing.B) {
		b.ReportAllocs()
		for b.Loop() {
			_ = mavlink.NewReader(bytes.NewReader(nil), ardupilotmega.Dialect)
			_ = mavlink.NewWriter(io.Discard, ardupilotmega.Dialect)
		}
	})
	b.Run("lib=gomavlib", func(b *testing.B) {
		b.ReportAllocs()
		for b.Loop() {
			rw := newRW(b, gardupilotmega.Dialect)
			_ = newFrameReader(b, bytes.NewReader(nil), rw, false)
			_ = newStreamWriter(b, io.Discard, rw, streamwriter.V2, false)
		}
	})
}

// stream returns 64 rounds of telemetry, from a random system, with up to 8 bytes of noise between frames. The noise
// holds no start of frame, so that both libraries find every frame: TestResync shows what one does to gomavlib.
func stream(tb testing.TB) []byte {
	tb.Helper()
	rng := rand.New(rand.NewPCG(3, 4)) //nolint:gosec // A test needs no cryptographic randomness.
	var s bytes.Buffer
	w := mavlink.NewWriter(&s, common.Dialect, mavlink.WithSystemID(1), mavlink.WithComponentID(1))
	for range 64 {
		for _, p := range telemetry {
			if err := w.Write(p.ours); err != nil {
				tb.Fatal(err)
			}
			for range rng.IntN(9) {
				s.WriteByte(byte(rng.IntN(0xFD))) //nolint:gosec // below 0xFD
			}
		}
	}

	return s.Bytes()
}

// parseOurs reads frames until the stream ends, decodes each, and returns how many it read.
func parseOurs(tb testing.TB, r *mavlink.Reader) int {
	tb.Helper()
	n := 0
	for {
		f, err := r.Read()
		switch {
		case errors.Is(err, io.EOF), errors.Is(err, io.ErrUnexpectedEOF): // the stream ends in noise
			return n
		case errors.Is(err, mavlink.ErrInvalidFrame):
			continue
		case err != nil:
			tb.Fatal(err)
		}
		if _, err := f.Message(); err != nil {
			tb.Fatal(err)
		}
		n++
	}
}

// parseTheirs reads frames until the stream ends, decoded, and returns how many it read.
func parseTheirs(tb testing.TB, r *frame.Reader) int {
	tb.Helper()
	n := 0
	for {
		f, err := r.Read()
		var re frame.ReadError
		switch {
		case errors.Is(err, io.EOF), errors.Is(err, io.ErrUnexpectedEOF): // the stream ends in noise
			return n
		case errors.As(err, &re):
			continue
		case err != nil:
			tb.Fatal(err)
		}
		if _, raw := f.GetMessage().(*message.MessageRaw); raw {
			tb.Fatal("not decoded")
		}
		n++
	}
}

// newNode returns a gomavlib Node of common over conn, heartbeats off, once its channel is open.
func newNode(tb testing.TB, conn net.Conn) *gomavlib.Node {
	tb.Helper()
	connected := make(chan struct{})
	n := &gomavlib.Node{
		Endpoints: []gomavlib.Endpoint{&gomavlib.EndpointCustomClient{Connect: func(ctx context.Context) (net.Conn, error) {
			select {
			case <-connected: // once
				<-ctx.Done()

				return nil, ctx.Err()
			default:
				close(connected)

				return conn, nil
			}
		}}},
		Dialect:          gcommon.Dialect,
		OutVersion:       gomavlib.V2,
		OutSystemID:      255,
		HeartbeatDisable: true,
	}
	if err := n.Initialize(); err != nil {
		tb.Fatal(err)
	}
	tb.Cleanup(n.Close)
	if _, ok := (<-n.Events()).(*gomavlib.EventChannelOpen); !ok {
		tb.Fatal("channel not open")
	}

	return n
}
