package dialect_test

import (
	"encoding/json"
	"errors"
	"math"
	"math/rand/v2"
	"reflect"
	"strings"
	"testing"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
	"github.com/elojah/mavlink/dialect/common"
	"github.com/elojah/mavlink/dialect/csairlink"
	"github.com/elojah/mavlink/dialect/cubepilot"
	"github.com/elojah/mavlink/dialect/icarous"
	"github.com/elojah/mavlink/dialect/loweheiser"
	"github.com/elojah/mavlink/dialect/minimal"
	"github.com/elojah/mavlink/dialect/standard"
	"github.com/elojah/mavlink/dialect/uavionix"
)

var dialects = map[string]mavlink.Dialect{
	"minimal": minimal.Dialect, "standard": standard.Dialect, "common": common.Dialect,
	"ardupilotmega": ardupilotmega.Dialect, "uavionix": uavionix.Dialect, "icarous": icarous.Dialect,
	"loweheiser": loweheiser.Dialect, "cubepilot": cubepilot.Dialect, "csairlink": csairlink.Dialect,
}

// appends are each dialect's AppendText and AppendJSON.
var appends = map[string][2]func([]byte, mavlink.Message) ([]byte, bool){
	"minimal": {minimal.AppendText, minimal.AppendJSON}, "standard": {standard.AppendText, standard.AppendJSON},
	"common": {common.AppendText, common.AppendJSON}, "ardupilotmega": {ardupilotmega.AppendText, ardupilotmega.AppendJSON},
	"uavionix": {uavionix.AppendText, uavionix.AppendJSON}, "icarous": {icarous.AppendText, icarous.AppendJSON},
	"loweheiser": {loweheiser.AppendText, loweheiser.AppendJSON},
	"cubepilot":  {cubepilot.AppendText, cubepilot.AppendJSON}, "csairlink": {csairlink.AppendText, csairlink.AppendJSON},
}

// A dialect includes what it includes: one type, from each package.
var (
	_ *minimal.Heartbeat  = (*common.Heartbeat)(nil)
	_ *common.CommandLong = (*ardupilotmega.CommandLong)(nil)
	_ common.MavCmd       = ardupilotmega.MavCmdDoMotorTest
	_ common.MavCmd       = ardupilotmega.MavCmdLoweheiserSetState
)

// Every message of every dialect: its Info agrees with its encoding, and random values round trip, through the
// payload whole, and truncated of its trailing zeros.
func TestDialects(t *testing.T) {
	t.Parallel()
	for name, d := range dialects {
		t.Run(name, func(t *testing.T) {
			t.Parallel()
			rng := rand.New(rand.NewPCG(1, 2)) //nolint:gosec // A test needs no cryptographic randomness.
			ids := d.IDs()
			if len(ids) == 0 {
				t.Fatal("no message")
			}
			for _, id := range ids {
				info, ok := d.Info(id)
				m := d.New(id)
				if !ok || m == nil || m.ID() != id || info.ID != id || info.BaseLen > info.Len || info.BaseLen == 0 {
					t.Fatalf("message %d: %+v, %T", id, info, m)
				}
				for range 8 {
					randomize(rng, reflect.ValueOf(m).Elem())
					p, err := m.AppendBinary([]byte{0xAA})
					if err != nil {
						t.Fatalf("%s: %v", info.Name, err)
					}
					if len(p) != 1+int(info.Len) {
						t.Fatalf("%s: %d bytes, want %d", info.Name, len(p)-1, info.Len)
					}
					n := len(p)
					for n > 2 && p[n-1] == 0 {
						n--
					}
					for _, payload := range [][]byte{p[1:], p[1:n]} {
						got := d.New(id)
						if err := got.UnmarshalBinary(payload); err != nil || !reflect.DeepEqual(got, m) {
							t.Fatalf("%s: got %+v, %v, want %+v", info.Name, got, err, m)
						}
					}
				}
			}
			if _, ok := d.Info(1 << 23); ok || d.New(1<<23) != nil {
				t.Error("unknown message found")
			}
		})
	}
}

// Every message of every dialect has a text form and a JSON one, each holding every field: random values, strings
// empty, so that no field holds a space.
func TestDialects_Text(t *testing.T) {
	t.Parallel()
	for name, d := range dialects {
		t.Run(name, func(t *testing.T) {
			t.Parallel()
			rng := rand.New(rand.NewPCG(3, 4)) //nolint:gosec // A test needs no cryptographic randomness.
			appendText, appendJSON := appends[name][0], appends[name][1]
			for _, id := range d.IDs() {
				info, _ := d.Info(id)
				m := d.New(id)
				randomize(rng, reflect.ValueOf(m).Elem())
				n := reflect.TypeOf(m).Elem().NumField()

				text, ok := appendText([]byte("x"), m)
				fields := strings.Fields(string(text[1:]))
				if !ok || string(text[:1]) != "x" || len(fields) != n {
					t.Fatalf("%s: text %q, %t, want %d fields", info.Name, text, ok, n)
				}
				for _, f := range fields {
					if name, _, found := strings.Cut(f, "="); !found || name == "" {
						t.Fatalf("%s: field %q, want NAME=VALUE", info.Name, f)
					}
				}

				js, ok := appendJSON(nil, m)
				var object map[string]any
				if err := json.Unmarshal(js, &object); !ok || err != nil || len(object) != n {
					t.Fatalf("%s: JSON %s, %t: %v, want %d fields", info.Name, js, ok, err, n)
				}
			}
		})
	}
	// A message of no dialect.
	if b, ok := minimal.AppendText([]byte("x"), &common.Statustext{}); ok || string(b) != "x" {
		t.Errorf("minimal formatted STATUSTEXT: %q, %t", b, ok)
	}
}

func TestAppendText(t *testing.T) {
	t.Parallel()
	nan, inf := float32(math.NaN()), float32(math.Inf(1))
	for _, tt := range []struct {
		m          mavlink.Message
		text, json string
	}{
		{
			&common.Heartbeat{
				Type: common.MavTypeQuadrotor, Autopilot: common.MavAutopilotArdupilotmega,
				BaseMode: common.MavModeFlagSafetyArmed | common.MavModeFlagCustomModeEnabled, CustomMode: 4,
				SystemStatus: common.MavStateActive, MavlinkVersion: 3,
			},
			"type=MAV_TYPE_QUADROTOR autopilot=MAV_AUTOPILOT_ARDUPILOTMEGA " +
				"base_mode=MAV_MODE_FLAG_SAFETY_ARMED|MAV_MODE_FLAG_CUSTOM_MODE_ENABLED custom_mode=4 " +
				"system_status=MAV_STATE_ACTIVE mavlink_version=3",
			`{"type":"MAV_TYPE_QUADROTOR","autopilot":"MAV_AUTOPILOT_ARDUPILOTMEGA",` +
				`"base_mode":"MAV_MODE_FLAG_SAFETY_ARMED|MAV_MODE_FLAG_CUSTOM_MODE_ENABLED","custom_mode":4,` +
				`"system_status":"MAV_STATE_ACTIVE","mavlink_version":3}`,
		},
		{
			&common.Statustext{Severity: common.MavSeverityWarning, Text: "say \"hi\"\n\x01\xff", Id: 7},
			`severity=MAV_SEVERITY_WARNING text="say \"hi\"\n\x01\xff" id=7 chunk_seq=0`,
			`{"severity":"MAV_SEVERITY_WARNING","text":"say \"hi\"\n\u0001\ufffd","id":7,"chunk_seq":0}`,
		},
		{
			&common.SetAttitudeTarget{
				TimeBootMs: 1, TargetSystem: 1, TargetComponent: 1, Q: [4]float32{1, 0, -0.5, 1e-7},
				BodyYawRate: inf, Thrust: nan, ThrustBody: [3]float32{0.25, 0, 0},
				TypeMask: common.AttitudeTargetTypemaskBodyRollRateIgnore | common.AttitudeTargetTypemaskThrottleIgnore,
			},
			"time_boot_ms=1 target_system=1 target_component=1 " +
				"type_mask=ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE|ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE " +
				"q=1,0,-0.5,1e-07 body_roll_rate=0 body_pitch_rate=0 body_yaw_rate=+Inf thrust=NaN thrust_body=0.25,0,0",
			`{"time_boot_ms":1,"target_system":1,"target_component":1,` +
				`"type_mask":"ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE|ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE",` +
				`"q":[1,0,-0.5,1e-07],"body_roll_rate":0,"body_pitch_rate":0,"body_yaw_rate":null,"thrust":null,` +
				`"thrust_body":[0.25,0,0]}`,
		},
	} {
		// Through ardupilotmega, which passes common's messages on to common.
		text, ok := ardupilotmega.AppendText(nil, tt.m)
		if !ok || string(text) != tt.text {
			t.Errorf("text:\ngot  %s, %t\nwant %s", text, ok, tt.text)
		}
		js, ok := ardupilotmega.AppendJSON(nil, tt.m)
		if !ok || string(js) != tt.json || !json.Valid(js) {
			t.Errorf("JSON:\ngot  %s, %t\nwant %s", js, ok, tt.json)
		}
	}
}

// Lookup finds the entries of a dialect's enums, its includes' included, and those it adds to them, with their enum.
func TestLookup(t *testing.T) {
	t.Parallel()
	for _, tt := range []struct {
		lookup func(string) (string, uint64, bool)
		name   string
		enum   string
		value  uint64
		ok     bool
	}{
		{common.Lookup, "MAV_PARAM_TYPE_REAL32", "MAV_PARAM_TYPE", 9, true},
		{common.Lookup, "MAV_CMD_COMPONENT_ARM_DISARM", "MAV_CMD", 400, true},
		{common.Lookup, "MAV_TYPE_QUADROTOR", "MAV_TYPE", 2, true},
		{common.Lookup, "MAV_CMD_DO_AUX_FUNCTION", "", 0, false},
		{ardupilotmega.Lookup, "MAV_CMD_DO_AUX_FUNCTION", "MAV_CMD", 218, true},
		{ardupilotmega.Lookup, "MAV_CMD_DO_AUX_FUNCTION_SWITCH_LEVEL_HIGH", "MAV_CMD_DO_AUX_FUNCTION_SWITCH_LEVEL", 2, true},
		{ardupilotmega.Lookup, "MAV_CMD_COMPONENT_ARM_DISARM", "MAV_CMD", 400, true},
		{minimal.Lookup, "MAV_CMD_COMPONENT_ARM_DISARM", "", 0, false},
		{ardupilotmega.Lookup, "mav_cmd_component_arm_disarm", "", 0, false},
		{ardupilotmega.Lookup, "", "", 0, false},
	} {
		if enum, value, ok := tt.lookup(tt.name); enum != tt.enum || value != tt.value || ok != tt.ok {
			t.Errorf("%s: got %s, %d, %t, want %s, %d, %t", tt.name, enum, value, ok, tt.enum, tt.value, tt.ok)
		}
	}
}

// A char array holds a string up to its length: NUL-terminated if shorter, not if full.
func TestStrings(t *testing.T) {
	t.Parallel()
	for _, tt := range []struct {
		s    string
		want string
		err  bool
	}{
		{"", "", false},
		{"BATT_CAPACITY", "BATT_CAPACITY\x00\x00\x00", false},
		{"0123456789ABCDEF", "0123456789ABCDEF", false},
		{"0123456789ABCDEFG", "", true},
	} {
		p, err := (&common.ParamValue{ParamId: tt.s}).AppendBinary(nil)
		if tt.err {
			if !errors.Is(err, mavlink.ErrInvalidRequest) || !strings.Contains(err.Error(), "PARAM_VALUE.param_id") {
				t.Errorf("%q: got %v, want a refusal", tt.s, err)
			}

			continue
		}
		// After param_value, param_count and param_index, 8 bytes.
		if err != nil || string(p[8:24]) != tt.want+strings.Repeat("\x00", 16-len(tt.want)) {
			t.Errorf("%q: got %q, %v", tt.s, p[8:24], err)
		}
		var got common.ParamValue
		if err := got.UnmarshalBinary(p); err != nil || got.ParamId != tt.s {
			t.Errorf("%q: decoded %q, %v", tt.s, got.ParamId, err)
		}
	}
}

func TestEnum_String(t *testing.T) {
	t.Parallel()
	for _, tt := range []struct {
		v    interface{ String() string }
		want string
	}{
		{common.MavTypeQuadrotor, "MAV_TYPE_QUADROTOR"},
		{common.MavType(250), "MAV_TYPE(250)"},
		{common.MavModeFlagSafetyArmed | common.MavModeFlagCustomModeEnabled, "MAV_MODE_FLAG_SAFETY_ARMED|MAV_MODE_FLAG_CUSTOM_MODE_ENABLED"},
		{common.MavModeFlag(0), "0"},
		{common.MavCmdComponentArmDisarm, "MAV_CMD_COMPONENT_ARM_DISARM"},
	} {
		if got := tt.v.String(); got != tt.want {
			t.Errorf("got %q, want %q", got, tt.want)
		}
	}
}

// randomize sets v, a message, to random values: a quarter of them zero, so that payloads end in zeros, strings
// empty, which their length would refuse otherwise, and floats finite, which compare equal.
func randomize(rng *rand.Rand, v reflect.Value) {
	switch v.Kind() { //nolint:exhaustive // the kinds of a message's fields
	case reflect.Struct:
		for _, f := range v.Fields() {
			randomize(rng, f)
		}
	case reflect.Array:
		for i := range v.Len() {
			randomize(rng, v.Index(i))
		}
	case reflect.String:
		v.SetString("")
	case reflect.Float32:
		v.SetFloat(float64(math.Float32frombits(rng.Uint32() &^ (1 << 30)))) // exponent never all ones
	case reflect.Float64:
		v.SetFloat(math.Float64frombits(rng.Uint64() &^ (1 << 62)))
	case reflect.Int8, reflect.Int16, reflect.Int32, reflect.Int64:
		v.SetInt(int64(rng.Uint64())) //nolint:gosec // reinterprets two's complement bits
	case reflect.Uint8, reflect.Uint16, reflect.Uint32, reflect.Uint64:
		v.SetUint(rng.Uint64())
	default:
		panic(v.Kind().String())
	}
	if v.CanSet() && rng.IntN(4) == 0 {
		v.SetZero()
	}
}
