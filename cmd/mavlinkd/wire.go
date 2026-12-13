package main

import (
	"fmt"
	"strconv"
	"strings"
	"sync"

	"github.com/elojah/mavlink/dialect/ardupilotmega"
)

// The longest parameter name, param_id's char[16], and the most params of a COMMAND_LONG.
const (
	maxParamName = 16
	maxParams    = 7
)

// verb is what a request asks.
type verb uint8

const (
	subscribe verb = iota
	getParam
	setParam
	sendCommand
)

// target is a request's system and component, 0 for any.
type target struct {
	system, component uint8
}

// request is a request line, parsed.
type request struct {
	verb   verb
	target target

	// json and ids are sub's: the format, and the messages.
	json bool
	ids  []uint32
	// name is get's and set's, value and typ set's, 0 for the type the parameter has.
	name  string
	value float32
	typ   ardupilotmega.MavParamType
	// retries is set's and cmd's, command and params cmd's.
	retries uint8
	command ardupilotmega.MavCmd
	params  [maxParams]float32
}

// wireError is a request line mavlinkd cannot read.
type wireError struct {
	msg string
}

// messageIDs maps each message's name to its ID, in ardupilotmega.
var messageIDs = sync.OnceValue(func() map[string]uint32 {
	ids := ardupilotmega.Dialect.IDs()
	byName := make(map[string]uint32, len(ids))
	for _, id := range ids {
		info, _ := ardupilotmega.Dialect.Info(id)
		byName[info.Name] = id
	}

	return byName
})

func (e *wireError) Error() string {
	return e.msg
}

// parseRequest parses line, a request, its newline included or not.
func parseRequest(line []byte) (request, error) {
	fields := strings.Fields(string(line))
	if len(fields) == 0 {
		return request{}, wireErrorf("empty request: want sub, get, set or cmd")
	}
	var r request
	switch fields[0] {
	case "sub":
		r.verb = subscribe
		if len(fields) < 4 {
			return r, wireErrorf("missing field: want sub TARGET FORMAT NAME...")
		}

		return r, r.parseSubscription(fields[1:])
	case "get":
		r.verb = getParam
		if len(fields) != 3 {
			return r, wireErrorf("%d fields: want get TARGET NAME", len(fields))
		}

		return r, r.parseGet(fields[1:])
	case "set":
		r.verb = setParam
		if len(fields) != 5 && len(fields) != 6 {
			return r, wireErrorf("%d fields: want set TARGET RETRIES NAME VALUE [TYPE]", len(fields))
		}

		return r, r.parseSet(fields[1:])
	case "cmd":
		r.verb = sendCommand
		if len(fields) < 4 || len(fields) > 4+maxParams {
			return r, wireErrorf("%d fields: want cmd TARGET RETRIES COMMAND [PARAM]..., up to %d params", len(fields),
				maxParams)
		}

		return r, r.parseCommand(fields[1:])
	default:
		return r, wireErrorf("unknown request %q: want sub, get, set or cmd", fields[0])
	}
}

// parseSubscription parses sub's fields: TARGET FORMAT NAME...
func (r *request) parseSubscription(fields []string) error {
	var err error
	if r.target, err = parseTarget(fields[0]); err != nil {
		return err
	}
	switch fields[1] {
	case "text":
	case "json":
		r.json = true
	default:
		return wireErrorf("invalid FORMAT %q: want text or json", fields[1])
	}
	ids := messageIDs()
	for _, name := range fields[2:] {
		id, ok := ids[name]
		if !ok {
			return wireErrorf("unknown message %q: want one of ardupilotmega, such as HEARTBEAT", name)
		}
		r.ids = append(r.ids, id)
	}

	return nil
}

// parseGet parses get's fields: TARGET NAME.
func (r *request) parseGet(fields []string) error {
	var err error
	if r.target, err = parseTarget(fields[0]); err != nil {
		return err
	}
	r.name, err = parseParamName(fields[1])

	return err
}

// parseSet parses set's fields: TARGET RETRIES NAME VALUE [TYPE].
func (r *request) parseSet(fields []string) error {
	var err error
	if r.target, err = parseTarget(fields[0]); err != nil {
		return err
	}
	if r.retries, err = parseRetries(fields[1]); err != nil {
		return err
	}
	if r.name, err = parseParamName(fields[2]); err != nil {
		return err
	}
	if r.value, err = parseFloat("VALUE", fields[3]); err != nil {
		return err
	}
	if len(fields) == 5 {
		enum, v, ok := ardupilotmega.Lookup(fields[4])
		if !ok || enum != "MAV_PARAM_TYPE" {
			return wireErrorf("invalid TYPE %q: want a MAV_PARAM_TYPE, such as MAV_PARAM_TYPE_REAL32", fields[4])
		}
		r.typ = ardupilotmega.MavParamType(v) //nolint:gosec // MAV_PARAM_TYPE's entries are all a byte's
	}

	return nil
}

// parseCommand parses cmd's fields: TARGET RETRIES COMMAND [PARAM]...
func (r *request) parseCommand(fields []string) error {
	var err error
	if r.target, err = parseTarget(fields[0]); err != nil {
		return err
	}
	if r.retries, err = parseRetries(fields[1]); err != nil {
		return err
	}
	if r.command, err = parseMavCmd(fields[2]); err != nil {
		return err
	}
	for i, field := range fields[3:] {
		if r.params[i], err = parseFloat(fmt.Sprintf("PARAM %d", i+1), field); err != nil {
			return err
		}
	}

	return nil
}

// parseTarget parses SYS:COMP.
func parseTarget(s string) (target, error) {
	system, component, found := strings.Cut(s, ":")
	sys, sysErr := strconv.ParseUint(system, 10, 8)
	comp, compErr := strconv.ParseUint(component, 10, 8)
	if !found || sysErr != nil || compErr != nil {
		return target{}, wireErrorf("invalid TARGET %q: want SYS:COMP, each 0, any, to 255", s)
	}

	return target{system: uint8(sys), component: uint8(comp)}, nil
}

// parseRetries parses RETRIES: how many times a request goes again, unanswered.
func parseRetries(s string) (uint8, error) {
	n, err := strconv.ParseUint(s, 10, 8)
	if err != nil {
		return 0, wireErrorf("invalid RETRIES %q: want 0 to 255", s)
	}

	return uint8(n), nil
}

// parseParamName checks a parameter's name, which param_id holds.
func parseParamName(s string) (string, error) {
	if len(s) > maxParamName {
		return "", wireErrorf("invalid parameter %q: longer than %d bytes", s, maxParamName)
	}

	return s, nil
}

// parseMavCmd parses a command: a MAV_CMD of ardupilotmega's, or its number.
func parseMavCmd(s string) (ardupilotmega.MavCmd, error) {
	if n, err := strconv.ParseUint(s, 10, 16); err == nil {
		return ardupilotmega.MavCmd(n), nil
	}
	enum, v, ok := ardupilotmega.Lookup(s)
	if !ok || enum != "MAV_CMD" {
		return 0, wireErrorf("unknown COMMAND %q: want a MAV_CMD, such as MAV_CMD_COMPONENT_ARM_DISARM, or its number", s)
	}

	return ardupilotmega.MavCmd(v), nil //nolint:gosec // MAV_CMD's entries are all 16 bits
}

// parseFloat parses a float32 field, which name is.
func parseFloat(name, s string) (float32, error) {
	v, err := strconv.ParseFloat(s, 32)
	if err != nil {
		return 0, wireErrorf("invalid %s %q: want a number", name, s)
	}

	return float32(v), nil
}

// appendTarget appends t as SYS:COMP.
func appendTarget(b []byte, system, component uint8) []byte {
	b = strconv.AppendUint(b, uint64(system), 10)

	return strconv.AppendUint(append(b, ':'), uint64(component), 10)
}

// appendDrop appends the line telling n messages were dropped, with its newline.
func appendDrop(b []byte, n int) []byte {
	return append(strconv.AppendInt(append(b, "drop "...), int64(n), 10), '\n')
}

// appendError appends err's answer line, with its newline: an error's text is one line, but for one that is not.
func appendError(b []byte, err error) []byte {
	b = append(b, "err "...)
	for _, c := range []byte(err.Error()) {
		if c == '\n' || c == '\r' {
			c = ' '
		}
		b = append(b, c)
	}

	return append(b, '\n')
}

// wireErrorf returns a *wireError.
func wireErrorf(format string, args ...any) error {
	return &wireError{msg: fmt.Sprintf(format, args...)}
}
