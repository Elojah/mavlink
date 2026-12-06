package mavlink_test

import (
	"bytes"
	"crypto/sha256"
	"encoding/binary"
	"errors"
	"testing"
	"testing/synctest"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

// key is frame E's.
var key = [32]byte{
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31,
}

// In a synctest bubble, the clock is before 2015, so that the first timestamp is 1, as in frame E.
func TestWriter_Signing(t *testing.T) {
	t.Parallel()
	synctest.Test(t, func(t *testing.T) {
		var b bytes.Buffer
		w := mavlink.NewWriter(&b, common.Dialect, mavlink.WithSigning(key, 1))
		if err := w.Write(&heartbeat); err != nil {
			t.Fatal(err)
		}
		if got, want := b.Bytes(), frame(frameE); !bytes.Equal(got, want) {
			t.Errorf("got % x, want % x", got, want)
		}
		// One more per frame, within the same 10µs.
		if err := w.Write(&heartbeat); err != nil {
			t.Fatal(err)
		}
		r := mavlink.NewReader(&b, common.Dialect)
		if _, err := r.Read(); err != nil {
			t.Fatal(err)
		}
		if f, err := r.Read(); err != nil || f.Timestamp != 2 || f.LinkID != 1 {
			t.Errorf("got %+v, %v, want timestamp 2 on link 1", f, err)
		}
	})
}

func TestReader_Signing(t *testing.T) {
	t.Parallel()
	other := key
	other[0] = 0xFF
	for _, tt := range []struct {
		name    string
		options []mavlink.Option
		stream  []byte
		want    []error // per frame
	}{
		{"signed", []mavlink.Option{mavlink.WithSigning(key, 0)}, frame(frameE), []error{nil}},
		{"replayed", []mavlink.Option{mavlink.WithSigning(key, 0)}, frame(frameE + frameE), []error{nil, mavlink.ErrSignature}},
		{"other key", []mavlink.Option{mavlink.WithSigning(other, 0)}, frame(frameE), []error{mavlink.ErrSignature}},
		{"unsigned", []mavlink.Option{mavlink.WithSigning(key, 0)}, frame(frameA), []error{mavlink.ErrUnsigned}},
		{"let through", []mavlink.Option{
			mavlink.WithSigning(key, 0),
			mavlink.WithUnsigned(func(f *mavlink.Frame) bool { return f.MessageID == 0 }),
		}, frame(frameA), []error{nil}},
		{"no key", nil, frame(frameE + frameE), []error{nil, nil}},
		// Streams are system/component/link. 1/1/1 sets the local timestamp to 10,000,000: a new stream may start a
		// minute before, at 4,000,000, and an old one only after its last.
		{"new stream", []mavlink.Option{mavlink.WithSigning(key, 0)}, cat(
			sign(1, 1, 1, 10_000_000), sign(2, 1, 1, 4_000_000), sign(3, 1, 1, 3_999_999), sign(1, 1, 1, 9_999_999),
			sign(1, 1, 2, 9_999_999),
		), []error{nil, nil, mavlink.ErrSignature, mavlink.ErrSignature, nil}},
	} {
		t.Run(tt.name, func(t *testing.T) {
			t.Parallel()
			synctest.Test(t, func(t *testing.T) {
				r := mavlink.NewReader(bytes.NewReader(tt.stream), common.Dialect, tt.options...)
				for i, want := range tt.want {
					_, err := r.Read()
					if want == nil && err != nil || want != nil && !errors.Is(err, want) {
						t.Errorf("frame %d: got %v, want %v", i, err, want)
					}
				}
			})
		})
	}
}

// sign returns a heartbeat from system and component, on link, signed with key at timestamp, apart from the library:
// the SHA-256 of the key, then the frame from its start to the timestamp, cut to 6 bytes.
func sign(system, component, link uint8, timestamp uint64) []byte {
	b := frame(frameA)
	b[2] = mavlink.IncompatSigned
	b[5], b[6] = system, component
	crc := mavlink.CRC(append(b[1:len(b)-2:len(b)-2], 50))
	binary.LittleEndian.PutUint16(b[len(b)-2:], crc)
	b = append(b, link)
	b = binary.LittleEndian.AppendUint64(b, timestamp)[:len(b)+6]
	sum := sha256.Sum256(append(key[:len(key):len(key)], b...))

	return append(b, sum[:6]...)
}

func cat(frames ...[]byte) []byte {
	return bytes.Join(frames, nil)
}
