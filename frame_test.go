package mavlink_test

import (
	"bytes"
	"errors"
	"io"
	"reflect"
	"strings"
	"testing"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

// Frames as the specification lays them out, their checksums computed apart from the library. Each is from system 255,
// component 190, a ground station's, with the sequence number shown.
const (
	// A heartbeat: fd, length, incompatibility and compatibility flags, sequence 0, system, component, message ID 0
	// on 3 bytes, then the payload, custom_mode first, being the largest field, then the checksum.
	frameA = "fd 09 00 00 00 ff be 00 00 00 04 00 00 00 02 03 51 03 03 49 ea"
	// A heartbeat but its type zero, sequence 1: its 4 trailing zeros truncated.
	frameB = "fd 05 00 00 01 ff be 00 00 00 00 00 00 00 02 e2 8a"
	// A heartbeat all zero, sequence 2: one byte of payload stays.
	frameC = "fd 01 00 00 02 ff be 00 00 00 00 31 c9"
	// COMMAND_ACK (77) in MAVLink 1, for MAV_CMD_COMPONENT_ARM_DISARM (400), accepted: its 4 extensions left out.
	frameD = "fe 03 00 ff be 4d 90 01 00 d0 98"
	// Frame A signed with key 00 01 .. 1f, on link 1, at timestamp 1: incompatibility flag 01, then the link, the
	// timestamp on 6 bytes, and the signature.
	frameE = "fd 09 01 00 00 ff be 00 00 00 04 00 00 00 02 03 51 03 03 ae 12 01 01 00 00 00 00 00 99 ec 45 94 15 ac"
	// Frame A from 1/1 with incompatibility flag 02, unknown, its checksum valid.
	frameF = "fd 09 02 00 00 01 01 00 00 00 04 00 00 00 02 03 51 03 03 a1 db"
	// Message 9999, unknown to common, from 1/1.
	frameG = "fd 03 00 00 00 01 01 0f 27 00 01 02 03 8f f1"
)

func TestCRC(t *testing.T) {
	t.Parallel()
	// CRC-16/MCRF4XX's check value, from the catalogue of parametrised CRC algorithms.
	if got := mavlink.CRC([]byte("123456789")); got != 0x6F91 {
		t.Errorf("got %#04x, want 0x6f91", got)
	}
}

// CRC_EXTRA of well-known messages, as MAVLink's C library defines them (MAVLINK_MSG_ID_*_CRC).
func TestDialect_CRCExtra(t *testing.T) {
	t.Parallel()
	for _, tt := range []struct {
		id    uint32
		extra uint8
	}{
		{0, 50}, {1, 124}, {20, 214}, {21, 159}, {22, 220}, {23, 168}, {24, 24}, {30, 39}, {33, 104}, {74, 20},
		{76, 152}, {77, 143}, {253, 83},
	} {
		info, ok := common.Dialect.Info(tt.id)
		if !ok || info.CRCExtra != tt.extra {
			t.Errorf("message %d: got %+v, %t, want CRC_EXTRA %d", tt.id, info, ok, tt.extra)
		}
	}
}

func TestWriter(t *testing.T) {
	t.Parallel()
	var b bytes.Buffer
	w := mavlink.NewWriter(&b, common.Dialect)
	for i, m := range []mavlink.Message{&heartbeat, &common.Heartbeat{Type: common.MavTypeQuadrotor}, &common.Heartbeat{}} {
		if err := w.Write(m); err != nil {
			t.Fatal(err)
		}
		want := frame([]string{frameA, frameB, frameC}[i])
		if got := b.Next(b.Len()); !bytes.Equal(got, want) {
			t.Errorf("message %d: got % x, want % x", i, got, want)
		}
	}
}

func TestWriter_V1(t *testing.T) {
	t.Parallel()
	var b bytes.Buffer
	w := mavlink.NewWriter(&b, common.Dialect, mavlink.WithVersion(mavlink.V1))
	ack := common.CommandAck{Command: common.MavCmdComponentArmDisarm, Result: common.MavResultAccepted, Progress: 50}
	if err := w.Write(&ack); err != nil {
		t.Fatal(err)
	}
	if got, want := b.Bytes(), frame(frameD); !bytes.Equal(got, want) {
		t.Errorf("got % x, want % x", got, want)
	}

	// MAVLink 1 IDs end at 255.
	err := w.Write(&common.Odometry{})
	if !errors.Is(err, mavlink.ErrInvalidRequest) || err == nil || !strings.Contains(err.Error(), "MAVLink 1") {
		t.Errorf("got %v, want an invalid request", err)
	}
}

func TestWriter_Sequence(t *testing.T) {
	t.Parallel()
	var b bytes.Buffer
	w := mavlink.NewWriter(&b, common.Dialect)
	for i := range 300 {
		if err := w.Write(&heartbeat); err != nil {
			t.Fatal(err)
		}
		if got := b.Next(b.Len())[4]; got != uint8(i) {
			t.Fatalf("frame %d: sequence %d", i, got)
		}
	}
}

func TestWriter_Refused(t *testing.T) {
	t.Parallel()
	var b bytes.Buffer
	w := mavlink.NewWriter(&b, common.Dialect)
	for _, m := range []mavlink.Message{
		&common.Statustext{Text: strings.Repeat("x", 51)}, // char[50]
		&unknown{},
	} {
		if err := w.Write(m); !errors.Is(err, mavlink.ErrInvalidRequest) {
			t.Errorf("%T: got %v, want an invalid request", m, err)
		}
	}
	if b.Len() != 0 {
		t.Errorf("wrote % x", b.Bytes())
	}
	// Refusals take no sequence number.
	if err := w.Write(&heartbeat); err != nil {
		t.Fatal(err)
	}
	if got, want := b.Bytes(), frame(frameA); !bytes.Equal(got, want) {
		t.Errorf("got % x, want % x", got, want)
	}
}

func TestReader(t *testing.T) {
	t.Parallel()
	stream := strings.Join([]string{frameA, frameB, frameC, frameD}, " ")
	r := mavlink.NewReader(bytes.NewReader(frame(stream)), common.Dialect)
	for i, want := range []mavlink.Message{
		&heartbeat,
		&common.Heartbeat{Type: common.MavTypeQuadrotor},
		&common.Heartbeat{},
		&common.CommandAck{Command: common.MavCmdComponentArmDisarm, Result: common.MavResultAccepted},
	} {
		f, err := r.Read()
		if err != nil {
			t.Fatalf("frame %d: %v", i, err)
		}
		if f.SystemID != 255 || f.ComponentID != 190 {
			t.Errorf("frame %d: from %d/%d", i, f.SystemID, f.ComponentID)
		}
		got, err := f.Message()
		if err != nil {
			t.Fatal(err)
		}
		if !reflect.DeepEqual(got, want) {
			t.Errorf("frame %d: got %+v, want %+v", i, got, want)
		}
	}
	if _, err := r.Read(); !errors.Is(err, io.EOF) {
		t.Errorf("got %v, want io.EOF", err)
	}
}

// A frame read is appended back byte for byte, whatever its version, truncation or signature.
func TestFrame_AppendBinary(t *testing.T) {
	t.Parallel()
	for _, s := range []string{frameA, frameB, frameC, frameD, frameE} {
		f, err := mavlink.NewReader(bytes.NewReader(frame(s)), common.Dialect).Read()
		if err != nil {
			t.Fatal(err)
		}
		got, err := f.AppendBinary(nil)
		if err != nil {
			t.Fatal(err)
		}
		if want := frame(s); !bytes.Equal(got, want) {
			t.Errorf("got % x, want % x", got, want)
		}
	}
}

func TestFrame_Decode(t *testing.T) {
	t.Parallel()
	f, err := mavlink.NewReader(bytes.NewReader(frame(frameA)), common.Dialect).Read()
	if err != nil {
		t.Fatal(err)
	}
	var hb common.Heartbeat
	if err := f.Decode(&hb); err != nil || hb != heartbeat {
		t.Errorf("got %+v, %v, want %+v", hb, err, heartbeat)
	}
	if err := f.Decode(&common.Attitude{}); !errors.Is(err, mavlink.ErrInvalidRequest) {
		t.Errorf("got %v, want an invalid request", err)
	}
	if _, err := (&mavlink.Frame{}).Message(); !errors.Is(err, mavlink.ErrInvalidRequest) {
		t.Errorf("got %v, want an invalid request", err)
	}
}

// Noise before, between and after frames, false starts among it, and frames dropped: each frame whole is read.
func TestReader_Resync(t *testing.T) {
	t.Parallel()
	stream := strings.Join([]string{
		"00 fd fe 11",          // noise, with starts of frames
		frameA,                 //
		"fd 09 00",             // a false start: frame B starts within what it takes for a frame
		frameB,                 //
		frameG,                 // unknown message
		frameF,                 // unknown incompatibility flag
		"fd 09 00 00 00 ff be", // a frame cut short...
		frameC,                 // ...by a frame
		"fe 03 00 ff be 4d 90", // a start at the end: io.ErrUnexpectedEOF
	}, " ")
	r := mavlink.NewReader(bytes.NewReader(frame(stream)), common.Dialect)
	var got []string
	for {
		f, err := r.Read()
		if errors.Is(err, mavlink.ErrInvalidFrame) {
			var fe *mavlink.FrameError
			// Noise makes false starts, dropped as checksum mismatches or unknown messages: only frames G and F count.
			if errors.As(err, &fe) && (fe.MessageID == 9999 || errors.Is(err, mavlink.ErrIncompatible)) {
				got = append(got, fe.Err.Error())
			}

			continue
		}
		if err != nil {
			got = append(got, err.Error())

			break
		}
		got = append(got, string(rune('A'+f.Sequence)))
	}
	want := []string{"A", "B", "mavlink: unknown message", "mavlink: unknown incompatibility flag", "C",
		"unexpected EOF"}
	if !reflect.DeepEqual(got, want) {
		t.Errorf("got %q, want %q", got, want)
	}
}

// errTimeout is a stream's error, as a deadline passed.
var errTimeout = errors.New("timeout")

// A stream that fails is read again after its error: a deadline passed, then more data.
func TestReader_Retry(t *testing.T) {
	t.Parallel()
	r := mavlink.NewReader(&script{reads: []read{
		{b: frame(frameA)[:7]}, {err: errTimeout}, {b: frame(frameA)[7:]},
	}}, common.Dialect)
	if _, err := r.Read(); !errors.Is(err, errTimeout) {
		t.Fatalf("got %v, want the stream's error", err)
	}
	if f, err := r.Read(); err != nil || f.Sequence != 0 {
		t.Fatalf("got %v, want frame A", err)
	}
}

// unknown is a message no dialect defines.
type unknown struct{}

func (*unknown) ID() uint32                            { return 9999 }
func (*unknown) AppendBinary(b []byte) ([]byte, error) { return b, nil }
func (*unknown) UnmarshalBinary([]byte) error          { return nil }

// script is a stream returning its reads in turn, then io.EOF.
type script struct {
	reads []read
}

type read struct {
	b   []byte
	err error
}

func (s *script) Read(p []byte) (int, error) {
	if len(s.reads) == 0 {
		return 0, io.EOF
	}
	r := s.reads[0]
	s.reads = s.reads[1:]

	return copy(p, r.b), r.err
}
