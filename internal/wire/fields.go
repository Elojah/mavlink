package wire

import (
	"math"
	"strconv"
	"unicode/utf8"
)

// Fields appends a message's fields to B, for the generated AppendText and AppendJSON: as NAME=VALUE separated by
// spaces, or with JSON as an object. Each field is Name, then its value, or Open, the values of its elements, then
// Close.
type Fields struct {
	B    []byte
	JSON bool

	// n counts the fields named, and elems the elements of the array open, if open.
	n     int
	elems int
	open  bool
}

// hex is the digits of a \u escape.
const hex = "0123456789abcdef"

// Begin starts the fields.
func (f *Fields) Begin() {
	if f.JSON {
		f.B = append(f.B, '{')
	}
}

// End ends the fields, and returns B.
func (f *Fields) End() []byte {
	if f.JSON {
		f.B = append(f.B, '}')
	}

	return f.B
}

// Name starts the field name.
func (f *Fields) Name(name string) {
	if f.n > 0 {
		if f.JSON {
			f.B = append(f.B, ',')
		} else {
			f.B = append(f.B, ' ')
		}
	}
	f.n++
	if f.JSON {
		f.B = append(append(append(f.B, '"'), name...), '"', ':')
	} else {
		f.B = append(append(f.B, name...), '=')
	}
}

// Open starts an array's elements, after its Name.
func (f *Fields) Open() {
	f.open, f.elems = true, 0
	if f.JSON {
		f.B = append(f.B, '[')
	}
}

// Close ends an array's elements.
func (f *Fields) Close() {
	f.open = false
	if f.JSON {
		f.B = append(f.B, ']')
	}
}

// Uint appends an unsigned integer.
func (f *Fields) Uint(v uint64) {
	f.elem()
	f.B = strconv.AppendUint(f.B, v, 10)
}

// Int appends a signed integer.
func (f *Fields) Int(v int64) {
	f.elem()
	f.B = strconv.AppendInt(f.B, v, 10)
}

// Float32 appends a float, as few digits as read back the same: NaN, +Inf and -Inf as such, or null in JSON, which
// has none of them.
func (f *Fields) Float32(v float32) {
	f.float(float64(v), 32)
}

// Float64 appends a double, as Float32.
func (f *Fields) Float64(v float64) {
	f.float(v, 64)
}

// String appends a string, quoted as in Go, or in JSON.
func (f *Fields) String(s string) {
	f.elem()
	if f.JSON {
		f.B = appendJSONString(f.B, s)
	} else {
		f.B = strconv.AppendQuote(f.B, s)
	}
}

// Enum appends an enum's name, such as MAV_TYPE_QUADROTOR, as it is, or as a string in JSON.
func (f *Fields) Enum(name string) {
	f.elem()
	if f.JSON {
		f.B = appendJSONString(f.B, name)
	} else {
		f.B = append(f.B, name...)
	}
}

// elem separates an element from the one before, in an array.
func (f *Fields) elem() {
	if !f.open {
		return
	}
	if f.elems > 0 {
		f.B = append(f.B, ',')
	}
	f.elems++
}

func (f *Fields) float(v float64, bits int) {
	f.elem()
	if f.JSON && (math.IsNaN(v) || math.IsInf(v, 0)) {
		f.B = append(f.B, "null"...)

		return
	}
	f.B = strconv.AppendFloat(f.B, v, 'g', -1, bits)
}

// appendJSONString appends s as a JSON string: a quote, a backslash and the control characters escaped, and bytes
// that are not UTF-8 as U+FFFD.
func appendJSONString(b []byte, s string) []byte {
	b = append(b, '"')
	for i := 0; i < len(s); {
		c := s[i]
		if c >= utf8.RuneSelf {
			r, size := utf8.DecodeRuneInString(s[i:])
			if r == utf8.RuneError && size == 1 {
				b = append(b, "\\ufffd"...)
			} else {
				b = append(b, s[i:i+size]...)
			}
			i += size

			continue
		}
		switch {
		case c == '"' || c == '\\':
			b = append(b, '\\', c)
		case c == '\n':
			b = append(b, '\\', 'n')
		case c == '\r':
			b = append(b, '\\', 'r')
		case c == '\t':
			b = append(b, '\\', 't')
		case c < 0x20:
			b = append(b, '\\', 'u', '0', '0', hex[c>>4], hex[c&0xF])
		default:
			b = append(b, c)
		}
		i++
	}

	return append(b, '"')
}
