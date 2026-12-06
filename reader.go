package mavlink

import (
	"errors"
	"io"
)

// readBufferLen is a Reader's buffer: room for a UDP datagram of an Ethernet MTU, with a frame begun before it.
const readBufferLen = 4096

// Reader reads frames from a stream: a serial line, a TCP connection, UDP datagrams, a file. It is not safe for
// concurrent use.
type Reader struct {
	r       io.Reader
	dialect Dialect
	signing *signing
	buf     []byte
	// start is where the next frame is looked for, end where buffered bytes end.
	start, end int
	err        error
	frame      Frame
}

// NewReader returns a Reader of the frames of d's messages from r. WithSigning and WithUnsigned apply.
func NewReader(r io.Reader, d Dialect, options ...Option) *Reader {
	c := newConfig(options)

	return newReader(r, d, c.signing())
}

func newReader(r io.Reader, d Dialect, s *signing) *Reader {
	return &Reader{r: r, dialect: d, signing: s, buf: make([]byte, readBufferLen), frame: Frame{dialect: d}}
}

// Read returns the next frame, valid until the next Read. A frame dropped is a *FrameError, after which reading goes
// on: noise, an unknown message, a bad signature. Any other error is the stream's, io.EOF at its end, or
// io.ErrUnexpectedEOF if it ended within a frame.
//
// A start of frame is a byte 0xFD or 0xFE, which payloads hold too. Once a frame's checksum fails, or its message is
// unknown, so that its checksum cannot be checked, the next is looked for from the byte after its start: a false start
// in noise must not swallow the frames after it. Once its checksum passes, it is a frame, and the next starts after
// it, whether it is then dropped or not.
func (r *Reader) Read() (*Frame, error) {
	eof, partial := false, false
	for {
		for r.start < r.end && r.buf[r.start] != stxV2 && r.buf[r.start] != stxV1 {
			r.start++
		}
		header := headerV2
		if r.start < r.end && r.buf[r.start] == stxV1 {
			header = headerV1
		}
		total := header + checksumLen
		if r.end-r.start > 2 {
			total += int(r.buf[r.start+1])
			if header == headerV2 && r.buf[r.start+2]&IncompatSigned != 0 {
				total += signatureLen
			}
		}
		if r.start == r.end || r.end-r.start < total {
			if !eof {
				err := r.fill()
				if err == nil {
					continue
				}
				if !errors.Is(err, io.EOF) {
					return nil, err
				}
				eof = true
			}
			if r.start == r.end {
				if partial {
					return nil, io.ErrUnexpectedEOF
				}

				return nil, io.EOF
			}
			// The stream ended within what started like a frame: a false start, after which a frame may be whole, or
			// a frame cut short.
			partial = true
			r.start++

			continue
		}

		raw := r.buf[r.start : r.start+total]
		f := r.parse(raw, header)
		info, ok := r.dialect.Info(f.MessageID)
		if !ok {
			r.start++

			return nil, &FrameError{Err: ErrUnknownMessage, SystemID: f.SystemID, ComponentID: f.ComponentID, MessageID: f.MessageID}
		}
		if checksum(raw[1:header+len(f.Payload)], info.CRCExtra) != f.Checksum {
			r.start++

			return nil, &FrameError{Err: ErrChecksum, SystemID: f.SystemID, ComponentID: f.ComponentID, MessageID: f.MessageID}
		}
		r.start += total
		if f.IncompatFlags&^incompatKnown != 0 {
			return nil, &FrameError{Err: ErrIncompatible, SystemID: f.SystemID, ComponentID: f.ComponentID, MessageID: f.MessageID}
		}
		if r.signing != nil {
			if err := r.signing.check(f, raw); err != nil {
				return nil, &FrameError{Err: err, SystemID: f.SystemID, ComponentID: f.ComponentID, MessageID: f.MessageID}
			}
		}

		return f, nil
	}
}

// parse decodes raw, a whole frame, into r's frame, its payload a slice of raw.
func (r *Reader) parse(raw []byte, header int) *Frame {
	f := &r.frame
	n := int(raw[1])
	if header == headerV1 {
		f.Version = V1
		f.IncompatFlags, f.CompatFlags = 0, 0
		f.Sequence, f.SystemID, f.ComponentID = raw[2], raw[3], raw[4]
		f.MessageID = uint32(raw[5])
	} else {
		f.Version = V2
		f.IncompatFlags, f.CompatFlags = raw[2], raw[3]
		f.Sequence, f.SystemID, f.ComponentID = raw[4], raw[5], raw[6]
		f.MessageID = uint32(raw[7]) | uint32(raw[8])<<8 | uint32(raw[9])<<16
	}
	f.Payload = raw[header : header+n]
	c := raw[header+n:]
	f.Checksum = uint16(c[0]) | uint16(c[1])<<8
	f.LinkID, f.Timestamp, f.Signature = 0, 0, [6]byte{}
	if f.Signed() {
		s := c[checksumLen:]
		f.LinkID = s[0]
		f.Timestamp = uint64(s[1]) | uint64(s[2])<<8 | uint64(s[3])<<16 | uint64(s[4])<<24 | uint64(s[5])<<32 |
			uint64(s[6])<<40
		f.Signature = [6]byte(s[7:13])
	}

	return f
}

// fill reads more into the buffer, after moving what is left to its start. It returns the stream's error once, after
// which a Read reads the stream again.
func (r *Reader) fill() error {
	if r.err != nil {
		err := r.err
		r.err = nil

		return err
	}
	if r.start > 0 {
		r.end = copy(r.buf, r.buf[r.start:r.end])
		r.start = 0
	}
	n, err := r.r.Read(r.buf[r.end:])
	r.end += n
	if err != nil {
		if n > 0 {
			r.err = err

			return nil
		}

		return err
	}

	return nil
}
