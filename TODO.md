# TODO

The library talks MAVLink from ground stations and companion computers: a Linux box, or a microcontroller with
TinyGo, reading a vehicle's telemetry, setting its parameters and sending it commands. The next steps widen what it
speaks and where it runs, without a dependency. Every change keeps the invariants in CLAUDE.md, a protocol change
comes with frames in hex in its test, from the specification or pymavlink, and a performance change with `benchstat`
against `main` (`make benchcmp`), and against gomavlib (`make compare`) when it touches a case of bench/.

## Short-term: small, no new invariant

- [ ] No allocation per Send on a ctx that can be canceled: `watchWrite`'s `context.AfterFunc` and the deadline it
  sets cost 7 allocations (424 B) over net.Pipe (`BenchmarkConn`).
- [ ] `command.Long` sending again, with Confirmation one more, until acknowledged or the bound ends, as the protocol
  allows, behind an option: a command lost on UDP or a radio now times out.
- [ ] MAVLink 2's incompatibility flags 0x02 and 0x04 (32-bit system and target IDs), in pymavlink's master but not
  the specification yet: frames carrying them are dropped as `ErrIncompatible`.

## Mid-term: more protocols and links

- [ ] Commands, as `../mqtt`'s: `mavlinkd` holds a link (serial, UDP, TCP) open and serves it to local clients on a
  unix socket, and `mavlink` reads telemetry as lines, sets parameters and sends commands through it, for pipelines
  with `../multicast` and `../alarm`. Nested modules with pflag; a serial port without cgo.
- [ ] A reconnecting client over `Conn`, for TCP links to SITL or mavproxy that come and go.
- [ ] The mission protocol: MISSION_COUNT, MISSION_REQUEST_INT and MISSION_ITEM_INT, MISSION_ACK, in a `mission`
  package, against `vehicle`.
- [ ] Routing: a Conn passing on the frames of messages it does not know, unchanged, as a router must; the Reader keeps
  them now only as `ErrUnknownMessage`.
- [ ] A reader and writer of telemetry logs (.tlog: each frame after its 64-bit timestamp).
- [ ] More dialects: development, all, and others' own, through `make dialects DIALECTS=...`.

## Long-term: on board

- [ ] An on-board TinyGo example: a Pico W reading a flight controller's telemetry on its UART, and forwarding it over
  WiFi. `make tinygo` builds the examples for a Pico already.
