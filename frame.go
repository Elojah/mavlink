package mavlink

import "encoding/binary"

// Version is a MAVLink version, as its frames' start byte tells.
type Version uint8

// The versions of MAVLink's wire format.
const (
	V1 Version = 1
	V2 Version = 2
)

// The incompatibility flags of MAVLink 2: a frame with another set is dropped, since it cannot be read safely.
const (
	// IncompatSigned marks a signed frame, its signature after the checksum.
	IncompatSigned uint8 = 0x01

	incompatKnown = IncompatSigned
)

// The frame layout. MAVLink 1: STX 0xFE, length, sequence, system, component, message ID, payload, checksum. MAVLink
// 2: STX 0xFD, length, incompatibility flags, compatibility flags, sequence, system, component, message ID on 3 bytes,
// payload, checksum, then 13 bytes of signature if signed. The checksum is little-endian, and covers the frame from
// after STX to the end of the payload, then the message's CRC_EXTRA.
const (
	stxV1        = 0xFE
	stxV2        = 0xFD
	headerV1     = 6
	headerV2     = 10
	checksumLen  = 2
	signatureLen = 13

	// MaxFrameLen is the length of the longest frame: MAVLink 2, 255 bytes of payload, signed.
	MaxFrameLen = headerV2 + 255 + checksumLen + signatureLen
)

// Frame is a MAVLink frame: a header, a message's payload, its checksum, and a signature.
//
// One a Reader returns is reused: it and its Payload are valid until the Reader's next Read, or until the handler it
// went to returns.
type Frame struct {
	Version Version
	// IncompatFlags and CompatFlags are MAVLink 2's, zero in MAVLink 1. IncompatSigned marks a signed frame.
	IncompatFlags uint8
	CompatFlags   uint8
	Sequence      uint8
	SystemID      uint8
	ComponentID   uint8
	MessageID     uint32
	// Payload is the message's payload as on the wire: without trailing zeros in MAVLink 2, which truncates them, and
	// without extensions in MAVLink 1. Decode reads it as if zero-extended.
	Payload  []byte
	Checksum uint16
	// LinkID, Timestamp and Signature are a signed frame's signature: the link it was sent on, when, in units of 10µs
	// since 2015-01-01 UTC, and the first 6 bytes of the SHA-256 of the key and the frame.
	LinkID    uint8
	Timestamp uint64
	Signature [6]byte

	// dialect is the one the frame was read with, for Message.
	dialect Dialect
}

// Signed reports whether f carries a signature.
func (f *Frame) Signed() bool {
	return f.Version == V2 && f.IncompatFlags&IncompatSigned != 0
}

// Decode decodes f's payload into m, which must be the message f carries: a *RequestError otherwise.
func (f *Frame) Decode(m Message) error {
	if id := m.ID(); id != f.MessageID {
		return requestErrorf("frame of message %d decoded into message %d", f.MessageID, id)
	}

	return m.UnmarshalBinary(f.Payload)
}

// Message returns the message f carries, decoded into a new one of the dialect f was read with. It fails with a
// *RequestError for a frame that no Reader returned.
func (f *Frame) Message() (Message, error) { //nolint:ireturn // the dialect's message of the frame's ID
	if f.dialect == nil {
		return nil, requestErrorf("frame of message %d read without a dialect", f.MessageID)
	}
	m := f.dialect.New(f.MessageID)
	if m == nil {
		return nil, requestErrorf("message %d not in the dialect", f.MessageID)
	}
	if err := m.UnmarshalBinary(f.Payload); err != nil {
		return nil, err
	}

	return m, nil
}

// AppendBinary appends f as it is, byte for byte: for a frame a Reader returned, the bytes it read, so that a frame
// is forwarded with its signature still valid. Nothing is checked or computed again, the checksum included. A payload
// longer than 255 bytes is a *RequestError.
func (f *Frame) AppendBinary(b []byte) ([]byte, error) {
	n := len(f.Payload)
	if n > 255 {
		return b, requestErrorf("payload of %d bytes, more than 255", n)
	}
	switch f.Version {
	case V1:
		if f.MessageID > 0xFF {
			return b, requestErrorf("message %d in MAVLink 1, whose IDs end at 255", f.MessageID)
		}
		b = append(b, stxV1, byte(n), f.Sequence, f.SystemID, f.ComponentID, byte(f.MessageID))
	case V2:
		if f.MessageID > 0xFFFFFF {
			return b, requestErrorf("message %d, more than 24 bits", f.MessageID)
		}
		b = append(b, stxV2, byte(n), f.IncompatFlags, f.CompatFlags, f.Sequence, f.SystemID, f.ComponentID)
		b = appendUint24(b, f.MessageID)
	default:
		return b, requestErrorf("version %d", f.Version)
	}
	b = append(b, f.Payload...)
	b = binary.LittleEndian.AppendUint16(b, f.Checksum)
	if f.Signed() {
		b = appendSignature(b, f.LinkID, f.Timestamp, f.Signature)
	}

	return b, nil
}

// appendSignature appends a signature: the link ID, the timestamp on 6 bytes, little-endian, then the signature.
func appendSignature(b []byte, link uint8, timestamp uint64, signature [6]byte) []byte {
	b = append(b, link)
	n := len(b)
	b = binary.LittleEndian.AppendUint64(b, timestamp)[:n+6]

	return append(b, signature[:]...)
}

// appendUint24 appends v's low 24 bits, little-endian: a MAVLink 2 message ID.
func appendUint24(b []byte, v uint32) []byte {
	n := len(b)

	return binary.LittleEndian.AppendUint32(b, v)[:n+3]
}
