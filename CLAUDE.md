# CLAUDE.md

Commands, fragile invariants and settled decisions. Behaviour is in godoc and the README, plans in TODO.md.

## Overview

`github.com/elojah/mavlink`, MAVLink 1 and 2 with signing, generated dialects, a `Conn`, and a vehicle in memory for
tests and examples. Go 1.26.1, no dependency. Built after `../mqtt` and `../modbus`, whose layout, conventions and
commands it follows.

Package `mavlink`: frames (`frame.go`, `reader.go`, `writer.go`, `crc.go`), signing (`sign.go`), `Conn` (`conn.go`),
TCP and UDP (`net.go`, `!tinygo`), options, errors, and `bound` (`deadline.go`, `../mqtt`'s, with `watchWrite`).
Subpackages, since the root cannot import a dialect, which imports it: `dialect/...` (generated), `command` and
`param` (the command and parameter protocols over a `Conn`), `vehicle` (an autopilot in memory, as `../sunspec`'s
simulator), `internal/wire` (strings, and `Fields`, the text and JSON form, for the generated code).

Nested modules, each with a `replace` to the working tree, so that the library's go.mod lists nothing:
- `tools/mavgen`: the generator, stdlib only, and the vendored definitions in `xml/`, kept out of the library's
  module zip. It does not import the library.
- `bench`: gomavlib v4, compared with the library (`make compare`), and checked against it (`TestInterop`,
  `TestResync`).
- `cmd/mavlinkd` (holds a link, serves it on a unix socket) and `cmd/mavlink` (its client: `sub`, `param get`,
  `param set`, `command`, for pipelines with `../alarm`, `../multicast` and `../mqtt`), with pflag, and x/sys for the
  serial port's termios, without cgo. Their files follow `../mqtt/cmd`'s and `../modbus/cmd`'s; `late.go`,
  `socket.go`, `client.go` and `daemon.go` are theirs. Unlike `mqtt`, `mavlink` imports `dialect/ardupilotmega`, for
  names only (`names.go`), so that a misspelled one is exit 2, which systemd's `RestartPreventExitStatus=2` relies on.

## Commands

```sh
go test -race ./...                 # always -race
go test -race -run TestName ./...
make check                          # golangci-lint + tests (-shuffle=on -cpu 1,4) + each benchmark once, in each module
make generate                       # dialect/ from tools/mavgen/xml
make dialects                       # vendor MAVLink's definitions at DIALECTS_REF, then generate
make vectors                        # testdata/pymavlink.txt, from pymavlink at PYMAVLINK_REF
make fuzz                           # each fuzz target for FUZZ_TIME (30s)
make bench                          # BENCH=regexp
make benchcmp                       # main (BENCH_BASE) vs the working tree, with benchstat
make compare                        # the library vs gomavlib, bench/, with benchstat -col /lib
make tinygo                         # tinygo-test, tinygo-run (examples, output checked), tinygo-build (Pico)
make install                        # mavlinkd and mavlink, in GOBIN
```

`tidy`, `lint` and `test` loop over `MODULES` (`.`, `tools/mavgen`, `bench`, `cmd/mavlinkd`, `cmd/mavlink`);
`go test ./...` from the root skips the nested ones. Never edit `dialect/*/`: change the generator, or the definitions
with `make dialects`, then `make generate`; CI fails if they differ from what it makes.

Lint (`.golangci.yml`, mqtt's) is `default: all` minus a disable list, tests included. Mind `nlreturn`,
`paralleltest` (`t.Parallel()` first), `err113`, `godot`, `funcorder` (exported methods first), `exhaustive`, `thelper`
(a `testing.TB` is `tb`), and `gosec`'s G115: a conversion masked passes, else bound it and `nolint` it.

## Conventions

- Comments are short: invariants, non-obvious whys, the public contract. Wire details that are easy to get wrong get a
  fuller explanation where they are handled.
- Errors are typed structs matching one sentinel with `Is` (`FrameError` matches `ErrInvalidFrame` and wraps its
  cause, `RequestError` `ErrInvalidRequest`, `command.ResultError` its result's, `param.Error` its code's), so
  `errors.Is` works. A lost link's error matches `ErrConnectionLost` and wraps its cause. Every error starts with
  `mavlink: `, or its package's name.
- Options have no prefix: `WithTimeout`, `WithSigning`. One `Option` type serves Writer, Reader and Conn; each option's
  doc says which it applies to.
- Frames are spelled in hex in tests, as the specification lays them out, each computed independently of the library.

## Invariants

- **Wire order is not definition order.** Base fields are sorted by type size, descending, stably; extensions follow
  in definition order, unsorted (`tools/mavgen/model.go`, `newMessage`). CRC_EXTRA covers the base fields only, in
  wire order, `uint8_t_mavlink_version` as `uint8_t`, and array lengths as one byte. `TestDialect_CRCExtra` pins
  known values, `TestInterop` every message against gomavlib, `TestPymavlink` against pymavlink.
- **A payload is as on the wire.** MAVLink 2 cuts trailing zeros but the first byte; `UnmarshalBinary` zero-extends a
  short payload through a local array, and ignores bytes past the message, from a newer definition. `Frame.Payload` is
  the bytes read, so that `Frame.AppendBinary` gives back the frame read, byte for byte.
- **The Reader looks again from the byte after a false start.** A frame whose checksum fails, or whose message is
  unknown, so that it cannot be checked, moves on one byte, not past its length: a 0xFD or 0xFE in noise must not
  swallow the frames after it (`TestReader_Resync`; gomavlib does, `bench/TestResync`). A frame whose checksum passes
  is skipped whole, even if then refused (incompatibility flag, signature).
- **A frame read is valid until the next Read**: its payload is a slice of the Reader's buffer. `Frame.Decode` copies
  into a message; the handler and `accept` must not keep the `*Frame`.
- **Signing** (`sign.go`): the signature is SHA-256(key, frame from STX through link ID and timestamp)[:6]. A
  timestamp, in 10µs since 2015, is the clock's, or one more than the last sent or received, never behind. A stream,
  (system, component, link), must increase strictly; a new one must be within a minute of the local timestamp. One
  `signing` is shared by a Conn's reader and writer. MAVLink 1 frames are refused once signing is on, unless let
  through.
- **One Send writes at a time** (`Conn.sem`, a token): frames are numbered as written, in order, in one `Write` each.
  A write that timed out before writing anything keeps the Conn (the sequence number is lost, which a receiver counts
  as a frame lost); any other failed write ends it: the rest of a frame would be read with the next.
- **Frames reach the handler in order, from the reader**, after the Watches' `accept`, which run under the Conn's
  lock. Neither may block on the Conn: over net.Pipe, a write waits for the other end's reader. `vehicle` answers from
  its Serve goroutine, through a queue, for that reason.
- **Close waits for the reader and the heartbeat**: once it returns, the handler is not called. After Close every
  method returns `ErrClosed`.
- **Generated enums are as wide as their widest field**, and a field narrower than its enum stays an integer, so that
  a value always fits its wire size (`field.typed`). A signed field's enum is decoded through its own signed type, so
  that the sign extends.

### Commands

- **The wire between `mavlink` and `mavlinkd` is a line each way**: `sub TARGET FORMAT NAME...`, `get TARGET NAME`,
  `set TARGET RETRIES NAME VALUE [TYPE]`, `cmd TARGET RETRIES COMMAND [PARAM]...`, each answered `ok ...` or
  `err TEXT`, malformed ones too, in order. `msg TIME SYS:COMP NAME FIELDS` and `drop N` come between answers, never
  within a line. mavlinkd's package doc is its spec. TIME is UTC to the millisecond, so that it sorts as text.
- **`route`, the Conn's handler, only queues**: it never waits on the Conn or a client. One goroutine writes each
  client (`client.write`, mqttd's), and requests run in the client's reading goroutine, not route's. A subscribed
  message is decoded once, and formatted once per format, shared between clients; a client gets it once, in the
  format of its first subscription matching.
- **Retries are mavlinkd's** (RETRIES, on `context.DeadlineExceeded` only), not `command`'s or `param`'s: a command
  sent again has its Confirmation one more. `set` without TYPE takes the type route last saw in a PARAM_VALUE, else
  reads the parameter first. A value is a float32, formatted `'g', -1, 32`, as the scheduler formats it.
- **The link is opened again** (`link.run`), 1s doubling to 1m; a request waits for it at most `--timeout`. A serial
  port and `udp:` open at start, so that a wrong path fails at once, exit 1.
- **`mavlink sub` fails if it cannot subscribe at first**; once subscribed, mavlinkd going away is reported, then it
  subscribes again every second, asking `--rate` again, and exits 1 in the end, as `mqtt sub`.
- **`--max-delay` skips a line by its first field, RFC 3339 only** (`late.go`, `../modbus`'s): a skip is no failure;
  a line without a time is.

## Decisions not to revert

- **No dependency**, and no reflection in the codec: messages encode and decode through generated code, so that
  TinyGo builds them, and nothing is built at startup.
- **A Message is the struct alone**: ID, AppendBinary, UnmarshalBinary. Name, CRC_EXTRA and lengths are the Dialect's
  (`Info`), in a switch, flash only on a microcontroller. No `Info` method: a field named Info would collide.
- **The text form is the dialects'**, generated (`text.go`): `AppendText`, `AppendJSON` and `Lookup` are package
  functions, public, and `checkNames` reserves their names. `Lookup` returns the enum's name too:
  `MAV_CMD_DO_AUX_FUNCTION_SWITCH_LEVEL_HIGH` is an entry of another enum, not a command.
- **Send is synchronous**, no writer goroutine: it returns once written, which is all MAVLink tells, and allocates
  nothing on its own.
- **Unknown messages are dropped** as `ErrUnknownMessage`, their checksum unknown: routing them is TODO.md.
- **No retry** in `command` and `param`: a request lost times out, and `param.List` returns the indexes missing.
- **Dialects alias what they include** (`type Heartbeat = minimal.Heartbeat`): one type per message, one import.
- **pymavlink is the reference**, run by `make vectors` only, never by tests: testdata/pymavlink.txt is its output.

## Tests

- External test packages only (`mavlink_test`, ...); `export_test.go` exports `CRC`.
- Frames in `frame_test.go` and `sign_test.go` were computed outside the library, CRC and SHA-256 by hand.
- `Conn`, `command`, `param` and `vehicle` tests run in `synctest` bubbles over `net.Pipe`, against `vehicle` or an
  autopilot scripted in the test. `TestDial_TCP` and `TestListenUDP` use real sockets on 127.0.0.1:0, `!tinygo`.
- `dialect/dialect_test.go` round trips random values through every message of every dialect, whole and truncated,
  and checks their text and JSON (`TestDialects_Text`).
- `TestPymavlink` skips without testdata/pymavlink.txt. `bench/` checks every shared message against gomavlib, both
  ways, MAVLink 1, 2 and signed.
- Each example has an `Example()` with `// Output:`, which must not depend on scheduling or the clock.
- The commands' tests are package `main`, through `run` with injected IO, over unix sockets in `os.MkdirTemp`
  directories: `t.TempDir`'s may pass sun_path's 108 bytes. `mavlinkd`'s run against `vehicle` on 127.0.0.1:0, TCP
  and UDP, an autopilot scripted in the test, and a pty for the serial port (`TestRun_Serial`, Linux); `mavlink`'s
  against a `fake` mavlinkd, whose reply ending in `hangUp` closes the connection.
