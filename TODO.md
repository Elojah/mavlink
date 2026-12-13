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
- [ ] `Lookup` and `String` naming an entry an including dialect adds to an included enum: `common.MavCmd(218)` is
  ardupilotmega's MAV_CMD_DO_AUX_FUNCTION, which `Lookup` finds but `String`, common's, writes as 218.
- [ ] `mavlink param list`, through `param.List`, and `mavlink command --int`, COMMAND_INT, for commands with a
  position: COMMAND_LONG's float32 holds a latitude or longitude to a metre or so.
- [ ] `mavlink sub --rate` asked again once the vehicle restarted, which forgets intervals: it is asked again only
  after mavlinkd went away. mavlinkd could tell, as a HEARTBEAT after none for a while, or `--rate` be mavlinkd's.

## Mid-term: more protocols and links

- [x] Commands, as `../mqtt`'s: `mavlinkd` holds a link (serial, UDP, TCP) open and serves it to local clients on a
  unix socket, and `mavlink` reads telemetry as lines, sets parameters and sends commands through it, for pipelines
  with `../multicast` and `../alarm`. Nested modules with pflag; a serial port without cgo.
- [ ] PX4's parameters, which it encodes bytewise (`MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE`: PARAM_VALUE's
  float holds an int32's bytes), not cast as ArduPilot does: `param` and `mavlinkd` read an INT32 of PX4's as a float.
- [ ] `mavlinkd` routing between its link and a second one, such as a ground station on UDP, as mavproxy's `--out`:
  needs the routing below.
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
