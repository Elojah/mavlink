package mavlink

import (
	"crypto/sha256"
	"crypto/subtle"
	"sync"
	"time"
)

const (
	// signingEpoch is when signing timestamps start: 2015-01-01 UTC, in Unix seconds. They count units of 10µs.
	signingEpoch = 1420070400
	// signingWindow is how far, a minute, the first timestamp of a stream may be behind the local one.
	signingWindow = 6_000_000
)

// signing is a link's signing: the key, the link ID sent with it, and the timestamps, shared by a Conn's reader and
// writer. MAVLink 2's signing, from the specification and its C library (mavlink_signature_check): a frame's
// signature is the first 6 bytes of the SHA-256 of the key, then the frame from STX to the timestamp.
type signing struct {
	key      [32]byte
	link     uint8
	unsigned func(*Frame) bool

	mu sync.Mutex
	// timestamp is the local timestamp: the latest of those sent, those received and the clock.
	timestamp uint64
	// streams holds the last timestamp of each stream received, by system, component and link.
	streams map[uint32]uint64
}

func newSigning(key [32]byte, link uint8, unsigned func(*Frame) bool) *signing {
	return &signing{key: key, link: link, unsigned: unsigned, streams: map[uint32]uint64{}}
}

// clock returns the time as a signing timestamp, 0 before 2015.
func clock() uint64 {
	t := time.Now().UnixMicro()/10 - signingEpoch*100_000
	if t < 0 {
		return 0
	}

	return uint64(t)
}

// next returns the timestamp of the next frame sent: the clock's, or one more than the last, so that each is after
// the one before, even within 10µs, and never behind one received.
func (s *signing) next() uint64 {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.timestamp = max(clock(), s.timestamp+1)

	return s.timestamp
}

// sign returns the signature of frame, from STX to the timestamp.
func (s *signing) sign(frame []byte) [6]byte {
	var buf [32 + MaxFrameLen]byte
	n := copy(buf[:], s.key[:])
	n += copy(buf[n:], frame)
	sum := sha256.Sum256(buf[:n])

	return [6]byte(sum[:6])
}

// check returns why f, read as raw, is refused, or nil: an unsigned frame unless let through, a signature that does
// not match, or a timestamp not after its stream's last, or, for a new stream, more than a minute behind the local
// timestamp.
func (s *signing) check(f *Frame, raw []byte) error {
	if !f.Signed() {
		if s.unsigned != nil && s.unsigned(f) {
			return nil
		}

		return ErrUnsigned
	}
	want := s.sign(raw[:len(raw)-len(f.Signature)])
	if subtle.ConstantTimeCompare(want[:], f.Signature[:]) != 1 {
		return ErrSignature
	}

	s.mu.Lock()
	defer s.mu.Unlock()
	stream := uint32(f.SystemID)<<16 | uint32(f.ComponentID)<<8 | uint32(f.LinkID)
	last, ok := s.streams[stream]
	switch {
	case ok && f.Timestamp <= last:
		return ErrSignature
	case !ok && f.Timestamp+signingWindow < max(clock(), s.timestamp):
		return ErrSignature
	}
	s.streams[stream] = f.Timestamp
	s.timestamp = max(s.timestamp, f.Timestamp)

	return nil
}
