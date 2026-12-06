// Package mavlink speaks MAVLink, the protocol of drones and their ground stations, versions 1 and 2, signing
// included, with the standard library only.
//
//	conn, err := mavlink.Dial(ctx, "tcp", "127.0.0.1:5760", common.Dialect, mavlink.WithHandler(func(f *mavlink.Frame) {
//		var att common.Attitude
//		if f.Decode(&att) == nil {
//			fmt.Printf("roll %.2f, pitch %.2f\n", att.Roll, att.Pitch)
//		}
//	}))
//	defer conn.Close()
//	err = command.Long(ctx, conn, common.CommandLong{TargetSystem: 1, Command: common.MavCmdComponentArmDisarm, Param1: 1})
//
// # Messages
//
// The messages and enums are the packages of dialect/..., generated from MAVLink's definitions: common.Heartbeat, for
// one, with ID, AppendBinary and UnmarshalBinary, which encode and decode it without reflection, nor allocation but
// for strings. A Dialect, such as common.Dialect, is a set of them, by ID, for a Reader to decode what it reads.
//
// # Frames
//
// A Writer writes messages as frames, from its system and component, numbered in sequence: MAVLink 2 by default,
// payloads cut of their trailing zeros, or MAVLink 1. A Reader reads frames from a stream, a serial line, a TCP
// connection or UDP datagrams, finding each start again after noise; Frame.Decode decodes one into a message, and
// Frame.Message into a new one.
//
// # Conn
//
// A Conn is a link: Dial connects over TCP or UDP, ListenUDP listens as a ground station does on port 14550, and
// NewConn takes any io.ReadWriteCloser, a serial port or net.Pipe. Frames read go to WithHandler's handler, in order;
// Send sends a message, and Request sends one then waits for its answer, each bounded by its ctx and WithTimeout's
// timeout. WithHeartbeat sends a HEARTBEAT every second, as every component must. Packages command and param speak
// the command and parameter protocols over a Conn, and vehicle is a vehicle in memory to test against.
//
// # Signing
//
// WithSigning signs frames with a key shared beforehand, on a link ID, and refuses those read that are not signed
// with it: unsigned, forged, or replayed. Signing authenticates, it does not encrypt.
//
// # Errors
//
// A frame dropped by a Reader, for noise, an unknown message or a bad signature, is a *FrameError matching
// ErrInvalidFrame, and wrapping why: ErrChecksum, ErrUnknownMessage, ErrIncompatible, ErrSignature or ErrUnsigned.
// Reading goes on after it. A message that cannot be sent, too long a string or MAVLink 1 past ID 255, is a
// *RequestError matching ErrInvalidRequest, before anything is written. A link lost makes the Conn's calls fail with an
// error matching ErrConnectionLost, which wraps its cause, and ErrClosed once closed. A timeout is
// context.DeadlineExceeded.
package mavlink
