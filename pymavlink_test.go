package mavlink_test

import (
	"bufio"
	"bytes"
	"encoding/hex"
	"errors"
	"io/fs"
	"math"
	"os"
	"reflect"
	"slices"
	"strconv"
	"strings"
	"testing"
	"testing/synctest"
	"unicode"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
)

// TestPymavlink reads the frames pymavlink, MAVLink's reference implementation, wrote of random messages of every
// dialect, in testdata/pymavlink.txt, which `make vectors` writes: each passes its checksum, and its signature when
// signed, so that CRC_EXTRA and signing agree; its fields hold the values pymavlink encoded, so that the wire order
// agrees; and the library encodes them into the same payload, truncated alike.
//
// It runs in a synctest bubble, whose clock starts in 2000, before signing's epoch: the signed vectors, from 2024, are
// then new streams ahead of the local timestamp, rather than more than a minute behind it, which a Reader refuses as
// replayed.
func TestPymavlink(t *testing.T) {
	t.Parallel()
	synctest.Test(t, testPymavlink)
}

func testPymavlink(t *testing.T) {
	t.Helper()
	f, err := os.Open("testdata/pymavlink.txt")
	if errors.Is(err, fs.ErrNotExist) {
		t.Skip("no testdata/pymavlink.txt: make vectors writes it")
	}
	if err != nil {
		t.Fatal(err)
	}
	defer func() { _ = f.Close() }()

	s := bufio.NewScanner(f)
	s.Buffer(nil, 1<<20)
	n := 0
	for s.Scan() {
		line := s.Text()
		if strings.HasPrefix(line, "#") {
			continue
		}
		n++
		fields := strings.Fields(line)
		if len(fields) < 3 || !slices.Contains([]string{"v1", "v2", "signed"}, fields[0]) {
			t.Fatalf("line %q: not a vector", line)
		}
		b, err := hex.DecodeString(fields[1])
		if err != nil {
			t.Fatalf("line %q: %v", line, err)
		}
		checkVector(t, fields[0], b, fields[2], fields[3:])
	}
	if err := s.Err(); err != nil {
		t.Fatal(err)
	}
	if n == 0 {
		t.Fatal("no vector")
	}
}

func checkVector(t *testing.T, kind string, b []byte, name string, values []string) {
	t.Helper()
	var options []mavlink.Option
	if kind == "signed" {
		options = append(options, mavlink.WithSigning(key, 0))
	}
	f, err := mavlink.NewReader(bytes.NewReader(b), ardupilotmega.Dialect, options...).Read()
	if err != nil {
		t.Errorf("%s %s: %v", kind, name, err)

		return
	}
	info, _ := ardupilotmega.Dialect.Info(f.MessageID)
	if info.Name != name || (f.Version == mavlink.V1) != (kind == "v1") || f.Signed() != (kind == "signed") {
		t.Errorf("%s %s: read as %s, version %d, signed %t", kind, name, info.Name, f.Version, f.Signed())

		return
	}
	m, err := f.Message()
	if err != nil {
		t.Fatal(err)
	}
	v := reflect.ValueOf(m).Elem()
	for _, nv := range values {
		field, value, _ := strings.Cut(nv, "=")
		fv := v.FieldByName(goName(field))
		if !fv.IsValid() {
			t.Errorf("%s: no field %s", name, field)

			continue
		}
		if !equal(fv, value) {
			t.Errorf("%s %s.%s: got %v, want %s", kind, name, field, fv.Interface(), value)
		}
	}

	payload, err := m.AppendBinary(nil)
	if err != nil {
		t.Fatal(err)
	}
	n := len(payload)
	if kind == "v1" {
		n = int(info.BaseLen)
	} else {
		for n > 1 && payload[n-1] == 0 {
			n--
		}
	}
	want := payload[:n]
	if !bytes.Equal(f.Payload, want) {
		t.Errorf("%s %s: payload % x, encoded % x", kind, name, f.Payload, want)
	}
	if again, err := f.AppendBinary(nil); err != nil || !bytes.Equal(again, b) {
		t.Errorf("%s %s: appended % x, %v, want % x", kind, name, again, err, b)
	}
}

// equal reports whether fv holds value, as tools/vectors/gen.py writes it.
func equal(fv reflect.Value, value string) bool {
	switch fv.Kind() { //nolint:exhaustive // the kinds of a message's fields
	case reflect.String:
		b, err := hex.DecodeString(value)

		return err == nil && fv.String() == string(b)
	case reflect.Array:
		elems := strings.Split(value, ",")
		if len(elems) != fv.Len() {
			return false
		}
		for i, e := range elems {
			if !equal(fv.Index(i), e) {
				return false
			}
		}

		return true
	case reflect.Float32:
		bits, err := strconv.ParseUint(value, 16, 32)

		return err == nil && math.Float32bits(float32(fv.Float())) == uint32(bits)
	case reflect.Float64:
		bits, err := strconv.ParseUint(value, 16, 64)

		return err == nil && math.Float64bits(fv.Float()) == bits
	case reflect.Int8, reflect.Int16, reflect.Int32, reflect.Int64:
		i, err := strconv.ParseInt(value, 10, 64)

		return err == nil && fv.Int() == i
	case reflect.Uint8, reflect.Uint16, reflect.Uint32, reflect.Uint64:
		u, err := strconv.ParseUint(value, 10, 64)

		return err == nil && fv.Uint() == u
	default:
		return false
	}
}

// goName is tools/mavgen's name of a field: custom_mode is CustomMode, an underscore between digits kept.
func goName(s string) string {
	var b strings.Builder
	for part := range strings.SplitSeq(s, "_") {
		if part == "" {
			continue
		}
		r := []rune(strings.ToLower(part))
		if out := b.String(); out != "" && unicode.IsDigit(rune(out[len(out)-1])) && unicode.IsDigit(r[0]) {
			b.WriteByte('_')
		}
		r[0] = unicode.ToUpper(r[0])
		b.WriteString(string(r))
	}

	return b.String()
}
