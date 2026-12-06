// Package param reads and writes a component's parameters: MAVLink's parameter protocol,
// https://mavlink.io/en/services/parameter.html.
//
//	params, err := param.List(ctx, conn, 1, 1)
//	p, err := param.Set(ctx, conn, 1, 1, "BATT_CAPACITY", 5200, common.MavParamTypeReal32)
//
// A request goes once: one lost on a UDP or serial link times out, and List returns what came, with the indexes
// missing, for Read to ask for again.
package param

import (
	"context"
	"errors"
	"fmt"
	"maps"
	"math"
	"slices"
	"strings"
	"sync"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

// Sentinels matched by *Error, one per PARAM_ERROR code.
var (
	ErrDoesNotExist      = errors.New("param: does not exist")
	ErrValueOutOfRange   = errors.New("param: value out of range")
	ErrPermissionDenied  = errors.New("param: permission denied")
	ErrComponentNotFound = errors.New("param: component not found")
	ErrReadOnly          = errors.New("param: read only")
	ErrTypeUnsupported   = errors.New("param: type unsupported")
	ErrTypeMismatch      = errors.New("param: type mismatch")
	ErrReadFail          = errors.New("param: read failed")
)

// ErrIncomplete is matched by *ListError.
var ErrIncomplete = errors.New("param: list incomplete")

// codes maps each PARAM_ERROR code to its sentinel.
var codes = [...]struct {
	code common.MavParamError
	err  error
}{
	{common.MavParamErrorDoesNotExist, ErrDoesNotExist},
	{common.MavParamErrorValueOutOfRange, ErrValueOutOfRange},
	{common.MavParamErrorPermissionDenied, ErrPermissionDenied},
	{common.MavParamErrorComponentNotFound, ErrComponentNotFound},
	{common.MavParamErrorReadOnly, ErrReadOnly},
	{common.MavParamErrorTypeUnsupported, ErrTypeUnsupported},
	{common.MavParamErrorTypeMismatch, ErrTypeMismatch},
	{common.MavParamErrorReadFail, ErrReadFail},
}

// Param is a parameter, as PARAM_VALUE carries it.
//
// Value is a float32 whatever Type says: ArduPilot casts an integer to it (C cast), PX4 copies its bytes into it
// (bytewise), as the autopilot's MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_* capability tells.
type Param struct {
	Name  string
	Value float32
	Type  common.MavParamType
	Index uint16
	// Count is how many parameters the component has.
	Count uint16
}

// Error is a component's PARAM_ERROR, refusing a request. It matches the sentinel of its code, such as
// ErrDoesNotExist.
type Error struct {
	Name  string
	Index int16
	Code  common.MavParamError
}

func (e *Error) Error() string {
	name := e.Name
	if name == "" {
		name = fmt.Sprintf("#%d", e.Index)
	}

	return "param: " + name + ": " + strings.ToLower(strings.ReplaceAll(strings.TrimPrefix(e.Code.String(),
		"MAV_PARAM_ERROR_"), "_", " "))
}

func (e *Error) Is(target error) bool {
	for _, c := range codes {
		if c.code == e.Code {
			return target == c.err
		}
	}

	return false
}

// ListError is a List that ended before every parameter came: those missing, by index. It matches ErrIncomplete, and
// wraps why it ended, such as context.DeadlineExceeded.
type ListError struct {
	Missing []uint16
	Err     error
}

func (e *ListError) Error() string {
	return fmt.Sprintf("param: list incomplete, %d missing: %v", len(e.Missing), e.Err)
}

func (e *ListError) Is(target error) bool {
	return target == ErrIncomplete
}

func (e *ListError) Unwrap() error {
	return e.Err
}

// Read returns the parameter name of the component, bounded by ctx and the Conn's timeout.
func Read(ctx context.Context, conn *mavlink.Conn, system, component uint8, name string) (Param, error) {
	req := common.ParamRequestRead{TargetSystem: system, TargetComponent: component, ParamId: name, ParamIndex: -1}

	return request(ctx, conn, &req, system, component, func(p *common.ParamValue) bool { return p.ParamId == name },
		func(e *common.ParamError) bool { return e.ParamId == name })
}

// ReadIndex returns the parameter at index of the component, as Read. PARAM_REQUEST_READ carries an index up to
// 32767: past it, ReadIndex fails with a *mavlink.RequestError.
func ReadIndex(ctx context.Context, conn *mavlink.Conn, system, component uint8, index uint16) (Param, error) {
	if index > math.MaxInt16 {
		return Param{}, &mavlink.RequestError{Reason: fmt.Sprintf("PARAM_REQUEST_READ of index %d, more than %d", index,
			math.MaxInt16)}
	}
	i := int16(index)
	req := common.ParamRequestRead{TargetSystem: system, TargetComponent: component, ParamIndex: i}

	return request(ctx, conn, &req, system, component, func(p *common.ParamValue) bool { return p.ParamIndex == index },
		func(e *common.ParamError) bool { return e.ParamIndex == i })
}

// Set sets the parameter name of the component to value, of type typ, and returns it as the component echoes it: a
// value it did not take, such as one out of range, may come back as it was, rather than as a *Error.
func Set(ctx context.Context, conn *mavlink.Conn, system, component uint8, name string, value float32,
	typ common.MavParamType,
) (Param, error) {
	req := common.ParamSet{
		TargetSystem: system, TargetComponent: component, ParamId: name, ParamValue: value, ParamType: typ,
	}

	return request(ctx, conn, &req, system, component, func(p *common.ParamValue) bool { return p.ParamId == name },
		func(e *common.ParamError) bool { return e.ParamId == name })
}

// List returns every parameter of the component, by index. It waits in turns of the Conn's timeout, as long as each
// brings one, and as ctx lets it: once one brings none, it returns those that came, and a *ListError with the indexes
// missing.
func List(ctx context.Context, conn *mavlink.Conn, system, component uint8) ([]Param, error) {
	var (
		mu       sync.Mutex
		received = map[uint16]Param{}
		count    = -1
	)
	var value common.ParamValue
	id := value.ID()
	w := conn.Watch(func(f *mavlink.Frame) bool {
		var p common.ParamValue
		if f.MessageID != id || f.SystemID != system || f.ComponentID != component || f.Decode(&p) != nil {
			return false
		}
		mu.Lock()
		defer mu.Unlock()
		if p.ParamIndex < p.ParamCount { // not one sent on its own, as after a set, at index 65535
			count = int(p.ParamCount)
			received[p.ParamIndex] = newParam(&p)
		}

		return len(received) == count
	})
	defer w.Stop()

	err := conn.Send(ctx, &common.ParamRequestList{TargetSystem: system, TargetComponent: component})
	seen := 0
	for err == nil {
		err = w.Wait(ctx)
		mu.Lock()
		n := len(received)
		mu.Unlock()
		if !errors.Is(err, context.DeadlineExceeded) || ctx.Err() != nil || n == seen {
			break
		}
		seen, err = n, nil // more came: wait again
	}

	mu.Lock()
	defer mu.Unlock()
	params := make([]Param, 0, len(received))
	for _, i := range slices.Sorted(maps.Keys(received)) {
		params = append(params, received[i])
	}
	if err != nil {
		var missing []uint16
		for i := range max(count, 0) {
			if _, ok := received[uint16(i)]; !ok {
				missing = append(missing, uint16(i))
			}
		}

		return params, &ListError{Missing: missing, Err: err}
	}

	return params, nil
}

func request(ctx context.Context, conn *mavlink.Conn, m mavlink.Message, system, component uint8,
	match func(*common.ParamValue) bool, refused func(*common.ParamError) bool,
) (Param, error) {
	var (
		value     common.ParamValue
		failure   common.ParamError
		gotError  bool
		valueID   = value.ID()
		failureID = failure.ID()
	)
	err := conn.Request(ctx, m, func(f *mavlink.Frame) bool {
		if f.SystemID != system || f.ComponentID != component {
			return false
		}
		switch f.MessageID {
		case valueID:
			var p common.ParamValue
			if f.Decode(&p) == nil && match(&p) {
				value = p

				return true
			}
		case failureID:
			var e common.ParamError
			if f.Decode(&e) == nil && refused(&e) &&
				(e.TargetSystem == 0 || e.TargetSystem == conn.SystemID()) &&
				(e.TargetComponent == 0 || e.TargetComponent == conn.ComponentID()) {
				failure, gotError = e, true

				return true
			}
		}

		return false
	})
	switch {
	case err != nil:
		return Param{}, err
	case gotError:
		return Param{}, &Error{Name: failure.ParamId, Index: failure.ParamIndex, Code: failure.Error}
	default:
		return newParam(&value), nil
	}
}

func newParam(p *common.ParamValue) Param {
	return Param{Name: p.ParamId, Value: p.ParamValue, Type: p.ParamType, Index: p.ParamIndex, Count: p.ParamCount}
}
