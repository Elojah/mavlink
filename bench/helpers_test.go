package bench_test

import (
	"bufio"
	"bytes"
	"encoding/hex"
	"io"
	"math"
	"math/rand/v2"
	"reflect"
	"strconv"
	"strings"
	"testing"

	"github.com/bluenviron/gomavlib/v4/pkg/dialect"
	"github.com/bluenviron/gomavlib/v4/pkg/frame"
	"github.com/bluenviron/gomavlib/v4/pkg/message"
	"github.com/bluenviron/gomavlib/v4/pkg/streamwriter"
	"github.com/elojah/mavlink"
)

// key signs frames in both libraries.
var key = [32]byte{'k', 'e', 'y'}

// letters make the strings of random messages.
const letters = "abcdefghijklmnopqrstuvwxyz"

// newRW returns gomavlib's encoder and decoder of d.
func newRW(tb testing.TB, d *dialect.Dialect) *dialect.ReadWriter {
	tb.Helper()
	rw := &dialect.ReadWriter{Dialect: d}
	if err := rw.Initialize(); err != nil {
		tb.Fatal(err)
	}

	return rw
}

// newStreamWriter returns gomavlib's writer of frames from 255/190, as Node writes them, signed with key on link 1
// if signed.
func newStreamWriter(tb testing.TB, w io.Writer, rw *dialect.ReadWriter, v streamwriter.Version, signed bool) *streamwriter.Writer {
	tb.Helper()
	fw := &frame.Writer{ByteWriter: w, DialectRW: rw}
	if err := fw.Initialize(); err != nil {
		tb.Fatal(err)
	}
	sw := &streamwriter.Writer{FrameWriter: fw, Version: v, SystemID: 255, ComponentID: 190}
	if signed {
		k := frame.V2Key(key)
		sw.Key, sw.SignatureLinkID = &k, 1
	}
	if err := sw.Initialize(); err != nil {
		tb.Fatal(err)
	}

	return sw
}

// newFrameReader returns gomavlib's reader of frames from r, checking signatures with key if signed.
func newFrameReader(tb testing.TB, r io.Reader, rw *dialect.ReadWriter, signed bool) *frame.Reader {
	tb.Helper()
	fr := &frame.Reader{BufByteReader: bufio.NewReader(r), DialectRW: rw}
	if signed {
		k := frame.V2Key(key)
		fr.InKey = &k
	}
	if err := fr.Initialize(); err != nil {
		tb.Fatal(err)
	}

	return fr
}

// ours returns m's frame from 255/190, written by the library, with options.
func ours(tb testing.TB, d mavlink.Dialect, m mavlink.Message, options ...mavlink.Option) []byte {
	tb.Helper()
	var b bytes.Buffer
	if err := mavlink.NewWriter(&b, d, options...).Write(m); err != nil {
		tb.Fatal(err)
	}

	return b.Bytes()
}

// theirs returns m's frame from 255/190, written by gomavlib.
func theirs(tb testing.TB, rw *dialect.ReadWriter, m message.Message, v streamwriter.Version, signed bool) []byte {
	tb.Helper()
	var b bytes.Buffer
	if err := newStreamWriter(tb, &b, rw, v, signed).Write(m); err != nil {
		tb.Fatal(err)
	}

	return b.Bytes()
}

// randomOurs returns message id of d with random values: a random payload decoded, a quarter of its bytes zero, so
// that frames end in zeros, then its floats made finite and its strings letters, which both libraries keep alike.
func randomOurs(rng *rand.Rand, d mavlink.Dialect, id uint32) mavlink.Message { //nolint:ireturn // the dialect's message of ID id
	info, _ := d.Info(id)
	p := make([]byte, info.Len)
	for i := range p {
		if rng.IntN(4) != 0 {
			p[i] = byte(rng.Uint32() & 0xFF)
		}
	}
	m := d.New(id)
	if err := m.UnmarshalBinary(p); err != nil {
		panic(err)
	}
	sanitize(reflect.ValueOf(m).Elem())

	return m
}

func sanitize(v reflect.Value) {
	switch v.Kind() { //nolint:exhaustive // integers are left as they are
	case reflect.Struct:
		for _, f := range v.Fields() {
			sanitize(f)
		}
	case reflect.Array:
		for i := range v.Len() {
			sanitize(v.Index(i))
		}
	case reflect.Float32, reflect.Float64:
		if f := v.Float(); math.IsNaN(f) || math.IsInf(f, 0) {
			v.SetFloat(0)
		}
	case reflect.String:
		b := []byte(v.String())
		for i := range b {
			b[i] = 'a' + b[i]%26
		}
		v.SetString(string(b))
	default:
	}
}

// randomTheirs sets m, a gomavlib message, to random values, each within what its field carries on the wire: an
// enum's mavenum tag, a string's mavlen.
func randomTheirs(rng *rand.Rand, m message.Message) {
	v := reflect.ValueOf(m).Elem()
	for i := range v.NumField() {
		f, sf := v.Field(i), v.Type().Field(i)
		if rng.IntN(4) == 0 {
			continue
		}
		if f.Kind() == reflect.Array {
			for j := range f.Len() {
				randomValue(rng, f.Index(j), sf)
			}

			continue
		}
		randomValue(rng, f, sf)
	}
}

func randomValue(rng *rand.Rand, v reflect.Value, sf reflect.StructField) {
	switch v.Kind() { //nolint:exhaustive // the kinds of a message's fields
	case reflect.String:
		n, _ := strconv.Atoi(sf.Tag.Get("mavlen"))
		b := make([]byte, rng.IntN(n+1))
		for i := range b {
			b[i] = letters[rng.IntN(len(letters))]
		}
		v.SetString(string(b))
	case reflect.Float32:
		v.SetFloat(float64(math.Float32frombits(rng.Uint32() &^ (1 << 30))))
	case reflect.Float64:
		v.SetFloat(math.Float64frombits(rng.Uint64() &^ (1 << 62)))
	case reflect.Int8, reflect.Int16, reflect.Int32, reflect.Int64:
		v.SetInt(int64(rng.Uint64())) //nolint:gosec // reinterprets two's complement bits
	case reflect.Uint8, reflect.Uint16, reflect.Uint32, reflect.Uint64:
		bits := v.Type().Bits()
		switch sf.Tag.Get("mavenum") {
		case "uint8":
			bits = 8
		case "int8": // an enum of a signed field: gomavlib keeps it in a uint64, so only what both read alike
			bits = 7
		case "uint16":
			bits = 16
		case "uint32":
			bits = 32
		}
		v.SetUint(rng.Uint64() >> (64 - bits))
	default:
		panic(v.Kind().String())
	}
}

// hexBytes returns the bytes s spells in hex, spaces between them.
func hexBytes(tb testing.TB, s string) []byte {
	tb.Helper()
	b, err := hex.DecodeString(strings.ReplaceAll(s, " ", ""))
	if err != nil {
		tb.Fatal(err)
	}

	return b
}
