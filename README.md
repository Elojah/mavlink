# mavlink

[![CI](https://github.com/Elojah/mavlink/actions/workflows/ci.yml/badge.svg)](https://github.com/Elojah/mavlink/actions/workflows/ci.yml)
[![Go Reference](https://pkg.go.dev/badge/github.com/elojah/mavlink.svg)](https://pkg.go.dev/github.com/elojah/mavlink)

MAVLink in Go, the protocol of drones and their ground stations: versions 1 and 2, signing, the dialects of ArduPilot
and PX4, with `context` everywhere, and a vehicle in memory to test against.

- **Generated dialects**: minimal, standard, common, ardupilotmega and those it includes, from MAVLink's definitions
  at a pinned commit. Messages encode and decode without reflection, and without allocation but for strings.
- **Frames**: MAVLink 1 and 2, payload truncation, signing, and a reader that finds every frame again after noise.
- **Links**: `Conn` over TCP, UDP, a serial port or `net.Pipe`, heartbeats, and the command and parameter protocols,
  each request bounded by its `ctx` and a timeout.
- **Testing without a vehicle**: `vehicle` answers heartbeats, parameters and commands, in memory.
- **TinyGo**: the library, its dialects and its examples run on a microcontroller.
- No dependency: the standard library only.

It follows [mqtt](https://github.com/elojah/mqtt) and [modbus](https://github.com/elojah/modbus)'s layout and
conventions.

```sh
go get github.com/elojah/mavlink
```

## Quick start

```go
// SITL, or mavproxy, on TCP; ListenUDP for a vehicle sending to :14550.
conn, err := mavlink.Dial(ctx, "tcp", "127.0.0.1:5760", common.Dialect, mavlink.WithHandler(func(f *mavlink.Frame) {
	var att common.Attitude
	if f.Decode(&att) == nil { // in order, from the goroutine reading the link
		fmt.Printf("%d: roll %.2f, pitch %.2f\n", f.SystemID, att.Roll, att.Pitch)
	}
}), mavlink.WithHeartbeat(time.Second, &common.Heartbeat{Type: common.MavTypeGcs, Autopilot: common.MavAutopilotInvalid}))
if err != nil {
	return err
}
defer conn.Close()

err = command.Long(ctx, conn, common.CommandLong{
	TargetSystem: 1, TargetComponent: 1, Command: common.MavCmdComponentArmDisarm, Param1: 1,
})
if errors.Is(err, command.ErrDenied) { // the vehicle refused: not ready to arm
	...
}
p, err := param.Set(ctx, conn, 1, 1, "BATT_CAPACITY", 5200, common.MavParamTypeReal32)
```

## Frames

```go
w := mavlink.NewWriter(serial, ardupilotmega.Dialect, mavlink.WithSystemID(1), mavlink.WithComponentID(1))
err := w.Write(&common.Heartbeat{Type: common.MavTypeQuadrotor, Autopilot: common.MavAutopilotArdupilotmega})

r := mavlink.NewReader(serial, ardupilotmega.Dialect)
for {
	f, err := r.Read()
	if errors.Is(err, mavlink.ErrInvalidFrame) { // noise, a bad checksum, an unknown message: reading goes on
		continue
	}
	...
	m, err := f.Message() // a new *common.Heartbeat, ..., or f.Decode(&hb) into one of yours
}
```

A `Writer` numbers its frames, writes MAVLink 2 with the payload cut of its trailing zeros, or MAVLink 1 with
`WithVersion(mavlink.V1)`, and each frame in one `Write`. A `Reader` reads any stream, finding each frame again after
noise, a false start byte included; a frame read is valid until the next `Read`. `Frame.AppendBinary` gives back the
frame read, byte for byte, for routing it.

## Conn

| Method | Returns |
| --- | --- |
| `Dial(ctx, network, address, dialect, ...)` | A `*Conn` over TCP, or UDP sending to address. |
| `ListenUDP(address)` | A UDP socket answering whoever sent to it last, as a ground station on `:14550`, for `NewConn`. |
| `NewConn(rwc, dialect, ...)` | A `*Conn` over any `io.ReadWriteCloser`: a serial port, `net.Pipe`. |
| `Send(ctx, message)` | Once written, after those sent before. |
| `Request(ctx, message, accept)` | Once a frame `accept` returns true for was read, after sending. |
| `Watch(accept)` | A `*Watch`, to `Wait` for frames before sending what they answer. |
| `Close()` | Once the goroutines reading and sending heartbeats are done. |
| `Done()`, `Err()` | Once the link ended, and why. |

| Option | Sets |
| --- | --- |
| `WithSystemID(id)`, `WithComponentID(id)` | 255 and 190 by default, a ground station's. |
| `WithVersion(v)` | `mavlink.V2` by default, or `mavlink.V1`. |
| `WithSigning(key, linkID)` | Signs the frames sent, and refuses those read unsigned, forged or replayed. |
| `WithUnsigned(accept)` | Lets the unsigned frames `accept` returns true for through, as a radio's RADIO_STATUS. |
| `WithTimeout(d)` | 5s by default, on each `Send`, and each request's wait. |
| `WithHandler(f)` | What receives the frames read, in order. |
| `WithInvalid(f)` | What receives the frames dropped, as `*FrameError`. |
| `WithHeartbeat(period, m)` | A HEARTBEAT sent every period, as every component must. |

Requests are in flight together, and nothing is sent again: on UDP or a radio, a request lost times out.

### Protocols

| Function | Returns |
| --- | --- |
| `command.Long(ctx, conn, cmd)`, `command.Int` | Once COMMAND_ACK accepted it, through `MAV_RESULT_IN_PROGRESS`, else a `*command.ResultError`. |
| `param.Read(ctx, conn, system, component, name)`, `param.ReadIndex` | The parameter, from PARAM_VALUE, or a `*param.Error` from PARAM_ERROR. |
| `param.Set(ctx, conn, system, component, name, value, type)` | The value the component took. |
| `param.List(ctx, conn, system, component)` | Every parameter, by index, or those that came and a `*param.ListError` with those missing. |

### Vehicle

```go
v := vehicle.New(vehicle.WithParam("BATT_CAPACITY", 5200, common.MavParamTypeReal32),
	vehicle.WithCommand(common.MavCmdNavTakeoff, func(c common.CommandLong) common.MavResult { ... }))
client, server := net.Pipe()
go v.Serve(ctx, server)
conn := mavlink.NewConn(client, common.Dialect)
```

It sends a HEARTBEAT every second, answers the parameter protocol, arms and disarms, and answers the commands given
`WithCommand`, others unsupported. `WithLink` passes options to its `Conn`, such as `mavlink.WithSigning`.

## Dialects

| Package | Holds |
| --- | --- |
| `dialect/minimal` | HEARTBEAT and its enums. |
| `dialect/standard` | minimal, and what every system should support. |
| `dialect/common` | standard, and what most autopilots and ground stations share. |
| `dialect/ardupilotmega` | common, ArduPilot's own, and uavionix, icarous, loweheiser, cubepilot, csairlink. |

Generated by `tools/mavgen` from [mavlink/mavlink](https://github.com/mavlink/mavlink) at the commit in
`tools/mavgen/xml/REF`; `make dialects DIALECTS_REF=...` moves it. A dialect aliases what it includes, so that
`common.Heartbeat` is `minimal.Heartbeat`, and one import is enough. Enums have a `String`, MAVLink's name, and
bitmasks join theirs with `|`.

## Errors

| Error | When |
| --- | --- |
| `*mavlink.FrameError` | A frame dropped, reading goes on. Matches `mavlink.ErrInvalidFrame`, wraps `ErrChecksum`, `ErrUnknownMessage`, `ErrIncompatible`, `ErrSignature` or `ErrUnsigned`. |
| `*mavlink.RequestError` | A message that cannot be sent: too long a string, MAVLink 1 past ID 255, a message not in the dialect. Matches `mavlink.ErrInvalidRequest`. |
| `*command.ResultError` | A command refused. Matches `command.ErrDenied`, `ErrUnsupported`, `ErrTemporarilyRejected`, `ErrFailed`, ... |
| `*param.Error` | PARAM_ERROR. Matches `param.ErrDoesNotExist`, `ErrReadOnly`, `ErrValueOutOfRange`, ... |
| `*param.ListError` | Parameters missing from a list. Matches `param.ErrIncomplete`, and wraps why. |
| `mavlink.ErrConnectionLost` | The link ended other than by `Close`. Wraps its cause. |
| `mavlink.ErrClosed` | After `Close`. |
| `context.DeadlineExceeded` | No answer before the timeout. |

## Examples

Each runs with `go run ./examples/NN-name`, against a `vehicle` in process.

| Example | Shows |
| --- | --- |
| [`01-heartbeat`](examples/01-heartbeat) | A ground station waiting for a vehicle's heartbeat. |
| [`02-params`](examples/02-params) | Listing parameters, setting one, and one missing. |
| [`03-command`](examples/03-command) | Commands accepted, denied and unsupported. |
| [`04-signing`](examples/04-signing) | A signed link: commands without the key dropped. |
| [`05-stream`](examples/05-stream) | Reading a recorded stream, with noise, a corrupted frame and MAVLink 1. |

## Correctness

- Frames in the tests are computed outside the library, as the specification lays them out: MAVLink 1 and 2,
  truncated, signed.
- `make vectors` frames random values of every message with pymavlink, MAVLink's reference implementation, from the
  same definitions, into `testdata/pymavlink.txt`: `TestPymavlink` reads its 600 frames, MAVLink 1, 2 and signed,
  finds the values pymavlink encoded, and writes them back byte for byte.
- `bench/TestInterop` checks every message of ardupilotmega against gomavlib, both ways, MAVLink 1, 2 and signed: the
  326 messages agree.
- `make fuzz` fuzzes the reader, each message's decoding, and the vehicle.

## Performance

Against [gomavlib](https://github.com/bluenviron/gomavlib) v4.0.2, the median of 10 runs of `make compare` (Go 1.26.1,
Intel Core Ultra 5 226V, 8 cores). Both encode the same messages into the same bytes (`bench/TestPairs`), from
255/190, through gomavlib's `streamwriter` and `frame.Reader`, which its `Node` uses.

| Case | mavlink | gomavlib | Allocations |
| --- | --- | --- | --- |
| Encode HEARTBEAT | 36 ns | 311 ns (8.6×) | 0, 3 |
| Encode ATTITUDE | 57 ns | 410 ns (7.1×) | 0, 3 |
| Encode GPS_RAW_INT, with extensions | 92 ns | 624 ns (6.8×) | 0, 3 |
| Encode STATUSTEXT, a string of 50 | 93 ns | 491 ns (5.3×) | 0, 3 |
| Encode PARAM_VALUE | 64 ns | 390 ns (6.1×) | 0, 3 |
| Encode HEARTBEAT, signed | 157 ns | 509 ns (3.2×) | 0, 5 |
| Encode GPS_RAW_INT, signed | 229 ns | 820 ns (3.6×) | 0, 5 |
| Decode HEARTBEAT | 38 ns | 636 ns (16.7×) | 0, 8 |
| Decode ATTITUDE | 56 ns | 844 ns (15.0×) | 0, 10 |
| Decode GPS_RAW_INT | 86 ns | 1.29 µs (15.0×) | 0, 10 |
| Decode STATUSTEXT | 122 ns | 1.16 µs (9.4×) | 1, 13 |
| Parse a stream of telemetry with noise, 384 frames | 48.5 µs, 301 MiB/s | 688 µs, 21 MiB/s (14.2×) | 384, 8580 |
| Round trip over `net.Pipe`, `Conn` and `Node` | 3.1 µs | 8.0 µs (2.6×) | 2, 18 |
| Set up ardupilotmega to read and write | 2.5 µs | 9.3 ms | 7, 55233 |

- Encoding is generated code writing each field at its offset, where gomavlib walks the message by reflection,
  field by field, into a new buffer. Signing is SHA-256 for both, which narrows the gap.
- Decode reads into a message the caller reuses (`Frame.Decode`); gomavlib allocates a new one, by reflection, and
  re-encodes the frame when the message holds a string. The stream case decodes each frame into a new message on both
  sides (`Frame.Message`), its 384 allocations the messages themselves.
- gomavlib builds an encoder per message by reflection before reading anything: 3.9 MiB in 55,000 allocations for
  ardupilotmega. The library has nothing to build: a `Dialect` is a switch.
- Noise holding a start byte, as a serial line picks up, makes gomavlib lose the frames after it: with a `0xFD` after
  each of 10 frames, it finds 1 (`bench/TestResync`). The Reader finds all 10, looking again from the byte after a
  false start. The stream benchmark's noise holds none, so that both parse the same frames.

Every one of ardupilotmega's 326 messages agrees with gomavlib, both ways, in MAVLink 1, 2 and signed
(`bench/TestInterop`).

## TinyGo

The library, its dialects and the vehicle build and run with TinyGo 0.45.0: `make tinygo` runs the tests and the
examples with it, and builds the examples for a Raspberry Pi Pico. An example takes 382 to 431 KB of flash and 9.5 KB
of static RAM, of the Pico's 2 MB and 264 KB: messages, `Info` and enum names are code, in flash, and nothing is built
at startup. For comparison, a gomavlib program writing a HEARTBEAT of common builds to 468 KB of flash and 151 KB of
static RAM, then allocates 3 MiB setting up its dialect (on amd64; not tried on a board).

On a board, `NewConn` takes any `io.ReadWriteCloser`: the UART, given a `Close`, or the `net.Conn` its network driver
gives. `Dial` and `ListenUDP` need Go.

## License

MIT. The generated dialects are MIT too, under MAVLink's notice in `dialect/COPYING`.
