// Package wire holds what the generated dialects share to encode and decode payloads.
package wire

import (
	"strconv"

	"github.com/elojah/mavlink"
)

// String returns a char array's string: up to its first NUL, or all of it if full.
func String(b []byte) string {
	for i, c := range b {
		if c == 0 {
			return string(b[:i])
		}
	}

	return string(b)
}

// PutString writes s into b, the rest zeroed, or reports false if s is longer than b.
func PutString(b []byte, s string) bool {
	if len(s) > len(b) {
		return false
	}
	clear(b[copy(b, s):])

	return true
}

// StringError is the error of a string s too long for field of message, n bytes.
func StringError(message, field, s string, n int) error {
	return &mavlink.RequestError{
		Reason: message + "." + field + " of " + strconv.Itoa(len(s)) + " bytes, more than " + strconv.Itoa(n),
	}
}
