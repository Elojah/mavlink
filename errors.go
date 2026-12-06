package mavlink

import (
	"errors"
	"fmt"
	"strings"
)

// Causes wrapped by a *FrameError, one per reason a Reader drops a frame.
var (
	// ErrChecksum is a frame whose checksum does not match: corrupt, or a false start of frame in noise.
	ErrChecksum = errors.New("mavlink: checksum mismatch")

	// ErrUnknownMessage is a frame of a message the dialect does not define, whose checksum cannot be checked without
	// it.
	ErrUnknownMessage = errors.New("mavlink: unknown message")

	// ErrIncompatible is a frame with an incompatibility flag the library does not know, which MAVLink 2 requires
	// dropping.
	ErrIncompatible = errors.New("mavlink: unknown incompatibility flag")

	// ErrSignature is a signed frame whose signature does not match the key, or whose timestamp is not after the last
	// one of its stream: replayed.
	ErrSignature = errors.New("mavlink: bad signature")

	// ErrUnsigned is a frame without signature, read with a key, which WithUnsigned did not let through.
	ErrUnsigned = errors.New("mavlink: unsigned frame")
)

var (
	// ErrInvalidFrame is matched by *FrameError.
	ErrInvalidFrame = errors.New("mavlink: invalid frame")

	// ErrInvalidRequest is matched by *RequestError.
	ErrInvalidRequest = errors.New("mavlink: invalid request")

	// ErrConnectionLost is matched by the error of a Conn that ended other than by Close, which wraps its cause: io.EOF
	// from a link closed, or the I/O error.
	ErrConnectionLost = errors.New("mavlink: connection lost")

	// ErrClosed is returned by a Conn's methods once Close was called.
	ErrClosed = errors.New("mavlink: connection closed")
)

// FrameError is a frame a Reader dropped. It matches ErrInvalidFrame, and wraps why: ErrChecksum, ErrUnknownMessage,
// ErrIncompatible, ErrSignature or ErrUnsigned. Reading goes on after it.
type FrameError struct {
	Err         error
	SystemID    uint8
	ComponentID uint8
	MessageID   uint32
}

func (e *FrameError) Error() string {
	return fmt.Sprintf("mavlink: invalid frame, message %d from %d/%d: %s", e.MessageID, e.SystemID, e.ComponentID,
		strings.TrimPrefix(e.Err.Error(), "mavlink: "))
}

func (e *FrameError) Is(target error) bool {
	return target == ErrInvalidFrame
}

func (e *FrameError) Unwrap() error {
	return e.Err
}

// RequestError is a message or a frame refused before it is written, such as a string longer than its field, or a
// message MAVLink 1 cannot carry. It matches ErrInvalidRequest.
type RequestError struct {
	Reason string
}

func (e *RequestError) Error() string {
	return "mavlink: invalid request: " + e.Reason
}

func (e *RequestError) Is(target error) bool {
	return target == ErrInvalidRequest
}

// lostError is the error of a connection lost to its cause.
type lostError struct {
	cause error
}

func (e *lostError) Error() string {
	return "mavlink: connection lost: " + strings.TrimPrefix(e.cause.Error(), "mavlink: ")
}

func (e *lostError) Is(target error) bool {
	return target == ErrConnectionLost
}

func (e *lostError) Unwrap() error {
	return e.cause
}

// requestErrorf returns a *RequestError.
func requestErrorf(format string, args ...any) error {
	return &RequestError{Reason: fmt.Sprintf(format, args...)}
}
