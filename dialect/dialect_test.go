package dialect_test

import (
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
