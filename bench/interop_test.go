package bench_test

import (
	"bytes"
	"errors"
	"io"
	"math/rand/v2"
	"reflect"
	"testing"

	gdialect "github.com/bluenviron/gomavlib/v4/pkg/dialect"
	gardupilotmega "github.com/bluenviron/gomavlib/v4/pkg/dialects/ardupilotmega"
	"github.com/bluenviron/gomavlib/v4/pkg/message"
	"github.com/bluenviron/gomavlib/v4/pkg/streamwriter"
	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
)

// Every message of ardupilotmega both libraries define alike, with the same CRC_EXTRA, as MAVLink 2, MAVLink 1 when
// its ID allows, and signed: random values the library frames, gomavlib reads and frames again into the same bytes,
// and the reverse.
func TestInterop(t *testing.T) {
	t.Parallel()
	rw := newRW(t, gardupilotmega.Dialect)
	rng := rand.New(rand.NewPCG(1, 2)) //nolint:gosec // A test needs no cryptographic randomness.
	var shared, differ []string
	for _, id := range ardupilotmega.Dialect.IDs() {
		info, _ := ardupilotmega.Dialect.Info(id)
		mp := rw.GetMessage(id)
		if mp == nil || mp.CRCExtra() != info.CRCExtra {
			differ = append(differ, info.Name)

			continue
		}
		shared = append(shared, info.Name)
		kinds := []kind{{"v2", streamwriter.V2, false, nil}, {"signed", streamwriter.V2, true, []mavlink.Option{
			mavlink.WithSigning(key, 1),
		}}}
		if id <= 255 {
			kinds = append(kinds, kind{"v1", streamwriter.V1, false, []mavlink.Option{mavlink.WithVersion(mavlink.V1)}})
		}
		for _, k := range kinds {
			for range 8 {
				toTheirs(t, rw, k, randomOurs(rng, ardupilotmega.Dialect, id))
				m := newTheirs(id)
				randomTheirs(rng, m)
				toOurs(t, rw, k, m)
			}
		}
	}
	if len(shared) < 300 {
		t.Errorf("%d messages shared, want more than 300", len(shared))
	}
	t.Logf("%d messages shared, %d differ or are gomavlib's own: %v", len(shared), len(differ), differ)
}

// kind is a kind of frame, in both libraries.
type kind struct {
	name    string
	version streamwriter.Version
	signed  bool
	options []mavlink.Option
}

// toTheirs checks that gomavlib reads m's frame, written by the library, and writes it again into the same bytes.
func toTheirs(t *testing.T, rw *gdialect.ReadWriter, k kind, m mavlink.Message) {
	t.Helper()
	b := ours(t, ardupilotmega.Dialect, m, k.options...)
	fr, err := newFrameReader(t, bytes.NewReader(b), rw, k.signed).Read()
	if err != nil {
		t.Fatalf("%s %T: gomavlib read % x: %v", k.name, m, b, err)
	}
	if _, raw := fr.GetMessage().(*message.MessageRaw); raw {
		t.Fatalf("%s %T: gomavlib did not decode it", k.name, m)
	}
	if k.signed { // the timestamp, from the clock, differs: the signature too
		return
	}
	if again := theirs(t, rw, fr.GetMessage(), k.version, false); !bytes.Equal(again, b) {
		t.Errorf("%s %T %+v:\n mavlink  % x\n gomavlib % x", k.name, m, m, b, again)
	}
}

// toOurs checks that the library reads m's frame, written by gomavlib, and writes it again into the same bytes.
func toOurs(t *testing.T, rw *gdialect.ReadWriter, k kind, m message.Message) {
	t.Helper()
	b := theirs(t, rw, m, k.version, k.signed)
	r := mavlink.NewReader(bytes.NewReader(b), ardupilotmega.Dialect, k.options...)
	f, err := r.Read()
	if err != nil {
		t.Fatalf("%s %T: read % x: %v", k.name, m, b, err)
	}
	if _, err := r.Read(); !errors.Is(err, io.EOF) {
		t.Fatalf("%s %T: read % x: then %v, want io.EOF", k.name, m, b, err)
	}
	if k.signed {
		return
	}
	got, err := f.Message()
	if err != nil {
		t.Fatal(err)
	}
	if again := ours(t, ardupilotmega.Dialect, got, k.options...); !bytes.Equal(again, b) {
		t.Errorf("%s %T %+v:\n gomavlib % x\n mavlink  % x", k.name, m, m, b, again)
	}
}

// newTheirs returns a new gomavlib message of ardupilotmega with ID id.
func newTheirs(id uint32) message.Message { //nolint:ireturn // gomavlib's message of ID id
	for _, m := range gardupilotmega.Dialect.Messages {
		if m.GetID() == id {
			return reflect.New(reflect.TypeOf(m).Elem()).Interface().(message.Message) //nolint:forcetypeassert // a message
		}
	}
	panic(id)
}
