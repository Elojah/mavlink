package mavlink

import (
	"encoding/binary"
	"io"
)

// Writer writes messages as frames. It is not safe for concurrent use: a Conn is.
type Writer struct {
	w       io.Writer
	dialect Dialect
	version Version
	system  uint8
	comp    uint8
	signing *signing
	seq     uint8
	buf     []byte
}

// NewWriter returns a Writer of the messages of d to w, one Write each. WithSystemID, WithComponentID, WithVersion and
// WithSigning apply.
func NewWriter(w io.Writer, d Dialect, options ...Option) *Writer {
	c := newConfig(options)

	return newWriter(w, d, &c, c.signing())
}

func newWriter(w io.Writer, d Dialect, c *config, s *signing) *Writer {
	return &Writer{
		w:       w,
		dialect: d,
		version: c.version,
		system:  c.systemID,
		comp:    c.componentID,
		signing: s,
		buf:     make([]byte, 0, MaxFrameLen),
	}
}

// Write writes m's frame, in one Write.
func (w *Writer) Write(m Message) error {
	b, err := w.Append(w.buf[:0], m)
	if err != nil {
		return err
	}
	w.buf = b[:0]
	_, err = w.w.Write(b)

	return err
}

// Append appends m's frame to b, as Write writes it, and moves to the next sequence number. It fails with a
// *RequestError for a message the dialect does not define, one MAVLink 1 cannot carry, or a value its field cannot
// hold, and leaves b as it was.
//
// MAVLink 2 truncates the payload's trailing zeros, but its first byte; MAVLink 1 leaves extensions out.
func (w *Writer) Append(b []byte, m Message) ([]byte, error) {
	id := m.ID()
	info, ok := w.dialect.Info(id)
	if !ok {
		return b, requestErrorf("message %d not in the dialect", id)
	}
	start := len(b)
	header := headerV2
	if w.version == V1 {
		if id > 0xFF {
			return b, requestErrorf("%s (%d) in MAVLink 1, whose IDs end at 255", info.Name, id)
		}
		header = headerV1
		b = append(b, stxV1, 0, w.seq, w.system, w.comp, byte(id))
	} else {
		var incompat uint8
		if w.signing != nil {
			incompat = IncompatSigned
		}
		b = append(b, stxV2, 0, incompat, 0, w.seq, w.system, w.comp)
		b = appendUint24(b, id)
	}
	b, err := m.AppendBinary(b)
	if err != nil {
		return b[:start], err
	}
	if n := len(b) - start - header; n != int(info.Len) {
		return b[:start], requestErrorf("%s (%d) of %d bytes, not %d", info.Name, id, n, info.Len)
	}
	n := info.Len
	if w.version == V1 {
		n = info.BaseLen
	} else {
		for n > 1 && b[start+header+int(n)-1] == 0 {
			n--
		}
	}
	b = b[:start+header+int(n)]
	b[start+1] = n
	b = binary.LittleEndian.AppendUint16(b, checksum(b[start+1:], info.CRCExtra))
	if w.signing != nil && w.version == V2 {
		var none [6]byte
		b = appendSignature(b, w.signing.link, w.signing.next(), none)
		sig := w.signing.sign(b[start : len(b)-len(none)])
		copy(b[len(b)-len(none):], sig[:])
	}
	w.seq++

	return b, nil
}
