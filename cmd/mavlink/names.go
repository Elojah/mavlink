package main

import (
	"math"
	"strconv"
	"strings"
	"sync"

	"github.com/elojah/mavlink/dialect/ardupilotmega"
)

const (
	// maxParamName is the longest parameter name, param_id's char[16].
	maxParamName = 16
	// maxParams is how many params a COMMAND_LONG carries.
	maxParams = 7
)

// messageIDs maps each message's name to its ID, in ardupilotmega, which mavlinkd speaks.
var messageIDs = sync.OnceValue(func() map[string]uint32 {
	ids := ardupilotmega.Dialect.IDs()
	byName := make(map[string]uint32, len(ids))
	for _, id := range ids {
		info, _ := ardupilotmega.Dialect.Info(id)
		byName[info.Name] = id
	}

	return byName
})

// messageID returns the ID of the message name, or a *usageError.
func messageID(name string) (uint32, error) {
	id, ok := messageIDs()[name]
	if !ok {
		return 0, usagef("unknown message %q: want one of ardupilotmega's, such as HEARTBEAT or GLOBAL_POSITION_INT", name)
	}

	return id, nil
}

// checkCommand returns a *usageError unless s is a MAV_CMD of ardupilotmega's, or a number from 0 to 65535.
func checkCommand(s string) error {
	if _, err := strconv.ParseUint(s, 10, 16); err == nil {
		return nil
	}
	if enum, _, ok := ardupilotmega.Lookup(s); !ok || enum != "MAV_CMD" {
		return usagef("unknown command %q: want a MAV_CMD, such as MAV_CMD_COMPONENT_ARM_DISARM, or its number", s)
	}

	return nil
}

// parseParamType parses --type: a MAV_PARAM_TYPE, such as MAV_PARAM_TYPE_REAL32, or what follows its prefix, REAL32.
func parseParamType(s string) (string, error) {
	name := s
	if !strings.HasPrefix(name, "MAV_PARAM_TYPE_") {
		name = "MAV_PARAM_TYPE_" + name
	}
	if enum, _, ok := ardupilotmega.Lookup(name); !ok || enum != "MAV_PARAM_TYPE" {
		return "", usagef("invalid type %q: want a MAV_PARAM_TYPE, such as REAL32 or MAV_PARAM_TYPE_INT32", s)
	}

	return name, nil
}

// checkParamName returns a *usageError for a name param_id cannot hold.
func checkParamName(name string) error {
	switch {
	case name == "":
		return usagef("empty parameter name")
	case len(name) > maxParamName:
		return usagef("invalid parameter %q: longer than %d bytes", name, maxParamName)
	case strings.ContainsFunc(name, func(r rune) bool { return r <= ' ' || r == 0x7F }):
		return usagef("invalid parameter %q: holds a space or a control character", name)
	default:
		return nil
	}
}

// parseValue parses a number, which what is, as the float32 it is sent as.
func parseValue(what, s string) (float32, error) {
	v, err := strconv.ParseFloat(s, 32)
	if err != nil {
		return 0, usagef("invalid %s %q: want a number", what, s)
	}

	return float32(v), nil
}

// formatValue formats v as mavlinkd does: as few digits as read back the same float32.
func formatValue(v float32) string {
	return strconv.FormatFloat(float64(v), 'g', -1, 32)
}

// sameValue reports whether a and b are the same value: NaN as NaN too.
func sameValue(a, b float32) bool {
	return a == b || math.IsNaN(float64(a)) && math.IsNaN(float64(b))
}
