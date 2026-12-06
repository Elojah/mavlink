package mavlink_test

import (
	"bytes"
	"errors"
	"reflect"
	"testing"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
)

// FuzzReader checks that any bytes read as frames give frames that append back into bytes read as the same frames.
func FuzzReader(f *testing.F) {
	for _, s := range []string{frameA, frameB + frameC, frameD, frameE, frameF + frameG, "00 fd fe" + frameA} {
		f.Add(frame(s))
	}
	f.Fuzz(func(t *testing.T, b []byte) {
		r := mavlink.NewReader(bytes.NewReader(b), ardupilotmega.Dialect)
		for {
			fr, err := r.Read()
			if errors.Is(err, mavlink.ErrInvalidFrame) {
				continue
			}
			if err != nil {
				return
			}
			out, err := fr.AppendBinary(nil)
			if err != nil {
				t.Fatal(err)
			}
			again, err := mavlink.NewReader(bytes.NewReader(out), ardupilotmega.Dialect).Read()
			if err != nil {
				t.Fatalf("% x: read back % x: %v", b, out, err)
			}
			if !reflect.DeepEqual(frameFields(again), frameFields(fr)) {
				t.Fatalf("% x: read %+v, then %+v", b, fr, again)
			}
			if _, err := fr.Message(); err != nil {
				t.Fatalf("% x: %v", b, err)
			}
		}
	})
}

// FuzzUnmarshal checks that any payload of any message decodes, and encodes into a payload that decodes and encodes
// into the same: strings past a NUL, and bytes past the payload, are what the first decoding drops.
func FuzzUnmarshal(f *testing.F) {
	f.Add(uint16(0), frame("04 00 00 00 02 03 51 03 03"))
	f.Add(uint16(1), []byte("Hello"))
	ids := ardupilotmega.Dialect.IDs()
	f.Fuzz(func(t *testing.T, which uint16, payload []byte) {
		id := ids[int(which)%len(ids)]
		once := encode(t, id, payload)
		if twice := encode(t, id, once); !bytes.Equal(once, twice) {
			t.Fatalf("message %d, % x: encoded % x, then % x", id, payload, once, twice)
		}
	})
}

// frameFields returns f's fields, but its dialect, which a frame read twice shares.
func frameFields(f *mavlink.Frame) []any {
	return []any{f.Version, f.IncompatFlags, f.CompatFlags, f.Sequence, f.SystemID, f.ComponentID, f.MessageID,
		string(f.Payload), f.Checksum, f.LinkID, f.Timestamp, f.Signature}
}

func encode(t *testing.T, id uint32, payload []byte) []byte {
	t.Helper()
	m := ardupilotmega.Dialect.New(id)
	if err := m.UnmarshalBinary(payload); err != nil {
		t.Fatal(err)
	}
	out, err := m.AppendBinary(nil)
	if err != nil {
		t.Fatalf("message %d, % x: %v", id, payload, err)
	}

	return out
}
