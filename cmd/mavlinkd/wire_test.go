package main

import (
	"math"
	"reflect"
	"testing"

	"github.com/elojah/mavlink/dialect/ardupilotmega"
)

func TestParseRequest(t *testing.T) {
	t.Parallel()
	heartbeat, attitude := (&ardupilotmega.Heartbeat{}).ID(), (&ardupilotmega.Attitude{}).ID()
	for _, tt := range []struct {
		line string
		want request
	}{
		{"sub 1:1 text HEARTBEAT ATTITUDE\n", request{
			verb: subscribe, target: target{1, 1}, ids: []uint32{heartbeat, attitude},
		}},
		{"sub 0:0 json HEARTBEAT\r\n", request{verb: subscribe, json: true, ids: []uint32{heartbeat}}},
		{"get 1:1 BATT_CAPACITY", request{verb: getParam, target: target{1, 1}, name: "BATT_CAPACITY"}},
		{"set 2:1 3 BATT_LOW_VOLT 10.5", request{
			verb: setParam, target: target{2, 1}, retries: 3, name: "BATT_LOW_VOLT", value: 10.5,
		}},
		{"set 1:1 0 BATT_CAPACITY 5000 MAV_PARAM_TYPE_INT32", request{
			verb: setParam, target: target{1, 1}, name: "BATT_CAPACITY", value: 5000, typ: ardupilotmega.MavParamTypeInt32,
		}},
		{"cmd 1:0 1 MAV_CMD_DO_AUX_FUNCTION 7 2", request{
			verb: sendCommand, target: target{1, 0}, retries: 1, command: ardupilotmega.MavCmdDoAuxFunction,
			params: [maxParams]float32{7, 2},
		}},
		{"cmd 1:1 0 400 1 2 3 4 5 6 7", request{
			verb: sendCommand, target: target{1, 1}, command: ardupilotmega.MavCmdComponentArmDisarm,
			params: [maxParams]float32{1, 2, 3, 4, 5, 6, 7},
		}},
	} {
		got, err := parseRequest([]byte(tt.line))
		if err != nil || !reflect.DeepEqual(got, tt.want) {
			t.Errorf("%q: got %+v, %v, want %+v", tt.line, got, err, tt.want)
		}
	}

	// NaN, for a command's "unchanged".
	r, err := parseRequest([]byte("cmd 1:1 0 MAV_CMD_DO_REPOSITION -1 0 0 NaN 1 2 3"))
	if err != nil || !math.IsNaN(float64(r.params[3])) {
		t.Errorf("got %v, %v, want NaN in param 4", r.params, err)
	}
}

func TestParseRequest_Invalid(t *testing.T) {
	t.Parallel()
	for _, tt := range []struct {
		line, want string
	}{
		{"", "empty request: want sub, get, set or cmd"},
		{"pub 1:1 x", `unknown request "pub": want sub, get, set or cmd`},
		{"sub 1:1 text", "missing field: want sub TARGET FORMAT NAME..."},
		{"sub 1:1 xml HEARTBEAT", `invalid FORMAT "xml": want text or json`},
		{"sub 1:1 text heartbeat", `unknown message "heartbeat": want one of ardupilotmega, such as HEARTBEAT`},
		{"sub 256:1 text HEARTBEAT", `invalid TARGET "256:1": want SYS:COMP, each 0, any, to 255`},
		{"sub 1: text HEARTBEAT", `invalid TARGET "1:": want SYS:COMP, each 0, any, to 255`},
		{"get 1:1", "2 fields: want get TARGET NAME"},
		{"get 1:1 A B", "4 fields: want get TARGET NAME"},
		{"get 1:1 ABCDEFGHIJKLMNOPQ", `invalid parameter "ABCDEFGHIJKLMNOPQ": longer than 16 bytes`},
		{"set 1:1 0 A", "4 fields: want set TARGET RETRIES NAME VALUE [TYPE]"},
		{"set 1:1 -1 A 1", `invalid RETRIES "-1": want 0 to 255`},
		{"set 1:1 256 A 1", `invalid RETRIES "256": want 0 to 255`},
		{"set 1:1 0 A one", `invalid VALUE "one": want a number`},
		{"set 1:1 0 A 1 REAL32", `invalid TYPE "REAL32": want a MAV_PARAM_TYPE, such as MAV_PARAM_TYPE_REAL32`},
		{"set 1:1 0 A 1 MAV_TYPE_QUADROTOR", `invalid TYPE "MAV_TYPE_QUADROTOR": want a MAV_PARAM_TYPE, such as MAV_PARAM_TYPE_REAL32`},
		{"cmd 1:1 0", "3 fields: want cmd TARGET RETRIES COMMAND [PARAM]..., up to 7 params"},
		{"cmd 1:1 0 400 1 2 3 4 5 6 7 8", "12 fields: want cmd TARGET RETRIES COMMAND [PARAM]..., up to 7 params"},
		{"cmd 1:1 0 MAV_CMD_FOO", `unknown COMMAND "MAV_CMD_FOO": want a MAV_CMD, such as MAV_CMD_COMPONENT_ARM_DISARM, or its number`},
		// An entry of another enum, though its name starts as a command's.
		{
			"cmd 1:1 0 MAV_CMD_DO_AUX_FUNCTION_SWITCH_LEVEL_HIGH",
			`unknown COMMAND "MAV_CMD_DO_AUX_FUNCTION_SWITCH_LEVEL_HIGH": want a MAV_CMD, such as MAV_CMD_COMPONENT_ARM_DISARM, or its number`,
		},
		{"cmd 1:1 0 65536", `unknown COMMAND "65536": want a MAV_CMD, such as MAV_CMD_COMPONENT_ARM_DISARM, or its number`},
		{"cmd 1:1 0 400 x", `invalid PARAM 1 "x": want a number`},
	} {
		if _, err := parseRequest([]byte(tt.line)); err == nil || err.Error() != tt.want {
			t.Errorf("%q: got %v, want %q", tt.line, err, tt.want)
		}
	}
}
