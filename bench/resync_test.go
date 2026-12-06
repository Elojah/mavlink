package bench_test

import (
	"bytes"
	"testing"

	gcommon "github.com/bluenviron/gomavlib/v4/pkg/dialects/common"
	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

// A start of frame in noise, as a serial line picks up: the library takes it for a frame, finds its checksum wrong,
// and looks again from the byte after it, so that it finds every frame. gomavlib drops the bytes it took for the
// frame, the frames after among them: its count is logged, not checked, so that a fix of its own passes too.
func TestResync(t *testing.T) {
	t.Parallel()
	rw := newRW(t, gcommon.Dialect)
	for _, noise := range []string{"", "00 55", "fd", "fd 00", "fe", "fe 09 00"} {
		var s bytes.Buffer
		w := mavlink.NewWriter(&s, common.Dialect)
		for range 10 {
			if err := w.Write(heartbeat.ours); err != nil {
				t.Fatal(err)
			}
			s.Write(hexBytes(t, noise))
		}
		o := parseOurs(t, mavlink.NewReader(bytes.NewReader(s.Bytes()), common.Dialect))
		th := parseTheirs(t, newFrameReader(t, bytes.NewReader(s.Bytes()), rw, false))
		if o != 10 {
			t.Errorf("noise %q: mavlink found %d frames of 10", noise, o)
		}
		t.Logf("noise %q after each of 10 frames: mavlink found %d, gomavlib %d", noise, o, th)
	}
}
