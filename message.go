package mavlink

import "encoding"

// Message is a MAVLink message: a struct of package dialect/..., generated from MAVLink's definitions, such as
// common.Heartbeat.
type Message interface {
	// ID returns the message's ID.
	ID() uint32
	// AppendBinary appends the message's payload, Info.Len bytes: its fields in wire order, extensions included, none
	// truncated. It fails only for a value its field cannot hold, such as a string too long, with a *RequestError.
	encoding.BinaryAppender
	// UnmarshalBinary decodes a payload. One shorter than Info.Len is read as if zero-extended, as MAVLink 2 truncates
	// trailing zeros and MAVLink 1 drops extensions, and bytes past it are ignored, as a later version's extensions:
	// it never fails.
	encoding.BinaryUnmarshaler
}

// Info describes a message of a dialect.
type Info struct {
	ID   uint32
	Name string
	// CRCExtra is the checksum of the message's definition, which a frame's checksum covers too: both ends must agree
	// on the definition for a frame to pass.
	CRCExtra uint8
	// Len is the payload's length, extensions included. BaseLen leaves them out: MAVLink 1 carries those bytes only.
	Len     uint8
	BaseLen uint8
}

// Dialect is a set of messages: Dialect in a package of dialect/..., its messages and those of the dialects it
// includes.
type Dialect interface {
	// Info returns the message id's description, or false if the dialect has no such message.
	Info(id uint32) (Info, bool)
	// New returns a new zero message id, or nil if the dialect has no such message.
	New(id uint32) Message
	// IDs returns the IDs of the dialect's messages, in order.
	IDs() []uint32
}
