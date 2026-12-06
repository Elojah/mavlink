package mavlink_test

import (
	"bytes"
	"errors"
	"io"
	"testing"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

// telemetry is what an autopilot streams, a frame of each, as bench/ compares with gomavlib.
var telemetry = []mavlink.Message{
	&heartbeat,
	&common.SysStatus{VoltageBattery: 12600, CurrentBattery: 1520, BatteryRemaining: 87, Load: 312},
	&common.Attitude{TimeBootMs: 123456, Roll: 0.01, Pitch: -0.02, Yaw: 1.57, Rollspeed: 0.001},
	&common.GlobalPositionInt{TimeBootMs: 123456, Lat: 473977420, Lon: 85455940, Alt: 488000, RelativeAlt: 20000, Hdg: 9000},
	&common.VfrHud{Airspeed: 12.5, Groundspeed: 12.1, Heading: 90, Throttle: 45, Alt: 488.2, Climb: 0.3},
	&common.GpsRawInt{TimeUsec: 123456789, FixType: common.GpsFixType3dFix, Lat: 473977420, Lon: 85455940, Alt: 488000, SatellitesVisible: 14, HAcc: 800},
	&common.Statustext{Severity: common.MavSeverityInfo, Text: "PreArm: Battery 1 low voltage"},
	&common.ParamValue{ParamId: "BATT_CAPACITY", ParamValue: 5200, ParamType: common.MavParamTypeReal32, ParamCount: 900, ParamIndex: 42},
}

func BenchmarkWriter(b *testing.B) {
	for _, tt := range []struct {
		name    string
		options []mavlink.Option
	}{
		{"v2", nil},
		{"v1", []mavlink.Option{mavlink.WithVersion(mavlink.V1)}},
		{"signed", []mavlink.Option{mavlink.WithSigning(key, 1)}},
	} {
		b.Run(tt.name, func(b *testing.B) {
			w := mavlink.NewWriter(io.Discard, common.Dialect, tt.options...)
			b.ReportAllocs()
			for b.Loop() {
				for _, m := range telemetry {
					if err := w.Write(m); err != nil {
						b.Fatal(err)
					}
				}
			}
		})
	}
}

// Reading a stream of telemetry, and decoding each frame into its message, allocated or not.
func BenchmarkReader(b *testing.B) {
	var stream bytes.Buffer
	w := mavlink.NewWriter(&stream, common.Dialect)
	for range 64 {
		for _, m := range telemetry {
			if err := w.Write(m); err != nil {
				b.Fatal(err)
			}
		}
	}
	for _, tt := range []struct {
		name   string
		decode func(*mavlink.Frame) error
	}{
		{"frames", func(*mavlink.Frame) error { return nil }},
		{"decode", func(f *mavlink.Frame) error {
			var hb common.Heartbeat
			if f.MessageID == hb.ID() {
				return f.Decode(&hb)
			}

			return nil
		}},
		{"message", func(f *mavlink.Frame) error {
			_, err := f.Message()

			return err
		}},
	} {
		b.Run(tt.name, func(b *testing.B) {
			src := bytes.NewReader(stream.Bytes())
			r := mavlink.NewReader(src, common.Dialect)
			b.SetBytes(int64(stream.Len() / 64 / len(telemetry)))
			b.ReportAllocs()
			for b.Loop() {
				f, err := r.Read()
				if errors.Is(err, io.EOF) {
					src.Reset(stream.Bytes())
					f, err = r.Read()
				}
				if err != nil {
					b.Fatal(err)
				}
				if err := tt.decode(f); err != nil {
					b.Fatal(err)
				}
			}
		})
	}
}

// A message sent on a Conn, until the other end's handler received it, over net.Pipe.
func BenchmarkConn(b *testing.B) {
	received := make(chan struct{}, 1)
	a, _ := pipe(b, nil, []mavlink.Option{mavlink.WithHandler(func(*mavlink.Frame) { received <- struct{}{} })})
	m := telemetry[2]
	b.ReportAllocs()
	for b.Loop() {
		if err := a.Send(b.Context(), m); err != nil {
			b.Fatal(err)
		}
		<-received
	}
}
