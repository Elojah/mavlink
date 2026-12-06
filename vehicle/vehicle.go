// Package vehicle is a MAVLink vehicle in memory: an autopilot that sends heartbeats, holds parameters and answers
// commands, for tests and examples that need neither a vehicle nor a simulator.
//
//	v := vehicle.New(vehicle.WithParam("BATT_CAPACITY", 5200, common.MavParamTypeReal32))
//	client, server := net.Pipe()
//	go v.Serve(ctx, server)
//	conn := mavlink.NewConn(client, common.Dialect)
//
// It sends a HEARTBEAT at once, then every second, its base mode armed or not, and answers on the goroutine of
// Serve:
//   - PARAM_REQUEST_LIST, PARAM_REQUEST_READ and PARAM_SET, with PARAM_VALUE, or PARAM_ERROR for a parameter it does
//     not have;
//   - COMMAND_LONG and COMMAND_INT, with COMMAND_ACK: MAV_CMD_COMPONENT_ARM_DISARM arms and disarms, WithCommand adds
//     others, and the rest are unsupported.
//
// Requests for another system or component are ignored, and so are those coming faster than it answers, past 64.
package vehicle

import (
	"context"
	"errors"
	"io"
	"slices"
	"sync"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/common"
)

// queueLen is how many requests wait to be answered: more are dropped, as by a busy autopilot.
const queueLen = 64

// Vehicle is a vehicle in memory. It is safe for concurrent use, and serves one link at a time.
type Vehicle struct {
	system, component uint8
	kind              common.MavType
	link              []mavlink.Option
	commands          map[common.MavCmd]func(common.CommandLong) common.MavResult

	mu     sync.Mutex
	params []common.ParamValue
	armed  bool
}

// Option configures a Vehicle.
type Option func(*Vehicle)

// WithSystemID sets the vehicle's system ID, 1 by default.
func WithSystemID(id uint8) Option {
	return func(v *Vehicle) { v.system = id }
}

// WithComponentID sets the vehicle's component ID, 1 by default, MAV_COMP_ID_AUTOPILOT1.
func WithComponentID(id uint8) Option {
	return func(v *Vehicle) { v.component = id }
}

// WithType sets the vehicle's type in its heartbeat, MAV_TYPE_QUADROTOR by default.
func WithType(t common.MavType) Option {
	return func(v *Vehicle) { v.kind = t }
}

// WithParam adds a parameter, after those added before, or sets it if added before.
func WithParam(name string, value float32, typ common.MavParamType) Option {
	return func(v *Vehicle) {
		if i := v.param(name); i >= 0 {
			v.params[i].ParamValue, v.params[i].ParamType = value, typ

			return
		}
		v.params = append(v.params, common.ParamValue{ParamId: name, ParamValue: value, ParamType: typ})
	}
}

// WithCommand answers command cmd with what handle returns, from the goroutine of Serve. A COMMAND_INT comes as a
// COMMAND_LONG, its X, Y and Z as Param5, Param6 and Param7.
func WithCommand(cmd common.MavCmd, handle func(common.CommandLong) common.MavResult) Option {
	return func(v *Vehicle) { v.commands[cmd] = handle }
}

// WithLink sets options of the link's mavlink.Conn, such as mavlink.WithSigning.
func WithLink(options ...mavlink.Option) Option {
	return func(v *Vehicle) { v.link = append(v.link, options...) }
}

// New returns a Vehicle.
func New(options ...Option) *Vehicle {
	v := &Vehicle{
		system:    1,
		component: uint8(common.MavCompIdAutopilot1),
		kind:      common.MavTypeQuadrotor,
		commands:  map[common.MavCmd]func(common.CommandLong) common.MavResult{},
	}
	v.commands[common.MavCmdComponentArmDisarm] = v.arm
	for _, o := range options {
		o(v)
	}

	return v
}

// Armed reports whether the vehicle is armed.
func (v *Vehicle) Armed() bool {
	v.mu.Lock()
	defer v.mu.Unlock()

	return v.armed
}

// Param returns the value of the parameter name, or false if the vehicle has none.
func (v *Vehicle) Param(name string) (float32, bool) {
	v.mu.Lock()
	defer v.mu.Unlock()
	if i := v.param(name); i >= 0 {
		return v.params[i].ParamValue, true
	}

	return 0, false
}

// Serve serves rwc until ctx is done, and returns nil, or until the link ends, and returns its error, matching
// mavlink.ErrConnectionLost. It closes rwc.
func (v *Vehicle) Serve(ctx context.Context, rwc io.ReadWriteCloser) error {
	requests := make(chan request, queueLen)
	options := append([]mavlink.Option{
		mavlink.WithSystemID(v.system),
		mavlink.WithComponentID(v.component),
		mavlink.WithHandler(func(f *mavlink.Frame) { v.receive(f, requests) }),
	}, v.link...)
	conn := mavlink.NewConn(rwc, common.Dialect, options...)
	defer func() { _ = conn.Close() }()

	beat := time.NewTicker(time.Second)
	defer beat.Stop()
	if err := v.send(ctx, conn, v.heartbeat()); err != nil {
		return err
	}
	for {
		var err error
		select {
		case <-ctx.Done():
			return nil
		case <-conn.Done():
			return conn.Err()
		case <-beat.C:
			err = v.send(ctx, conn, v.heartbeat())
		case r := <-requests:
			err = v.answer(ctx, conn, r)
		}
		if err != nil {
			return err
		}
	}
}

// request is a request for the vehicle, and who sent it.
type request struct {
	m                 mavlink.Message
	system, component uint8
}

// receive queues a request for the vehicle, from the goroutine reading the link: answering there would block
// reading, which over net.Pipe waits for the other end's reader.
func (v *Vehicle) receive(f *mavlink.Frame, requests chan<- request) {
	m, err := f.Message()
	if err != nil {
		return
	}
	var system, component uint8
	switch r := m.(type) {
	case *common.ParamRequestList:
		system, component = r.TargetSystem, r.TargetComponent
	case *common.ParamRequestRead:
		system, component = r.TargetSystem, r.TargetComponent
	case *common.ParamSet:
		system, component = r.TargetSystem, r.TargetComponent
	case *common.CommandLong:
		system, component = r.TargetSystem, r.TargetComponent
	case *common.CommandInt:
		system, component = r.TargetSystem, r.TargetComponent
	default:
		return
	}
	if system != v.system || component != v.component && component != 0 {
		return
	}
	select {
	case requests <- request{m: m, system: f.SystemID, component: f.ComponentID}:
	default:
	}
}

func (v *Vehicle) answer(ctx context.Context, conn *mavlink.Conn, r request) error {
	switch req := r.m.(type) {
	case *common.ParamRequestList:
		v.mu.Lock()
		params := slices.Clone(v.params)
		v.mu.Unlock()
		for i := range params {
			if err := v.send(ctx, conn, v.value(params, i)); err != nil {
				return err
			}
		}

		return nil
	case *common.ParamRequestRead:
		v.mu.Lock()
		params := slices.Clone(v.params)
		i := int(req.ParamIndex)
		if req.ParamIndex < 0 {
			i = v.param(req.ParamId)
		}
		v.mu.Unlock()
		if i < 0 || i >= len(params) {
			return v.send(ctx, conn, &common.ParamError{
				TargetSystem: r.system, TargetComponent: r.component, ParamId: req.ParamId, ParamIndex: req.ParamIndex,
				Error: common.MavParamErrorDoesNotExist,
			})
		}

		return v.send(ctx, conn, v.value(params, i))
	case *common.ParamSet:
		v.mu.Lock()
		i := v.param(req.ParamId)
		if i >= 0 {
			v.params[i].ParamValue = req.ParamValue
		}
		params := slices.Clone(v.params)
		v.mu.Unlock()
		if i < 0 {
			return v.send(ctx, conn, &common.ParamError{
				TargetSystem: r.system, TargetComponent: r.component, ParamId: req.ParamId, ParamIndex: -1,
				Error: common.MavParamErrorDoesNotExist,
			})
		}

		return v.send(ctx, conn, v.value(params, i))
	case *common.CommandLong:
		return v.acknowledge(ctx, conn, r, *req)
	case *common.CommandInt:
		return v.acknowledge(ctx, conn, r, common.CommandLong{
			TargetSystem: req.TargetSystem, TargetComponent: req.TargetComponent, Command: req.Command,
			Param1: req.Param1, Param2: req.Param2, Param3: req.Param3, Param4: req.Param4,
			Param5: float32(req.X), Param6: float32(req.Y), Param7: req.Z,
		})
	}

	return nil
}

func (v *Vehicle) acknowledge(ctx context.Context, conn *mavlink.Conn, r request, cmd common.CommandLong) error {
	result := common.MavResultUnsupported
	if handle, ok := v.commands[cmd.Command]; ok {
		result = handle(cmd)
	}

	return v.send(ctx, conn, &common.CommandAck{
		Command: cmd.Command, Result: result, TargetSystem: r.system, TargetComponent: r.component,
	})
}

// arm handles MAV_CMD_COMPONENT_ARM_DISARM: Param1 1 arms, 0 disarms.
func (v *Vehicle) arm(cmd common.CommandLong) common.MavResult {
	v.mu.Lock()
	defer v.mu.Unlock()
	switch cmd.Param1 {
	case 0:
		v.armed = false
	case 1:
		v.armed = true
	default:
		return common.MavResultDenied
	}

	return common.MavResultAccepted
}

func (v *Vehicle) heartbeat() *common.Heartbeat {
	v.mu.Lock()
	defer v.mu.Unlock()
	mode := common.MavModeFlagCustomModeEnabled
	if v.armed {
		mode |= common.MavModeFlagSafetyArmed
	}

	return &common.Heartbeat{
		Type: v.kind, Autopilot: common.MavAutopilotArdupilotmega, BaseMode: mode, SystemStatus: common.MavStateStandby,
		MavlinkVersion: common.Version,
	}
}

// value returns the PARAM_VALUE of params[i].
func (v *Vehicle) value(params []common.ParamValue, i int) *common.ParamValue {
	p := params[i]
	p.ParamIndex, p.ParamCount = uint16(i), uint16(len(params)) //nolint:gosec // fewer than 65535 parameters

	return &p
}

// param returns the index of the parameter name, or -1, under v's lock.
func (v *Vehicle) param(name string) int {
	return slices.IndexFunc(v.params, func(p common.ParamValue) bool { return p.ParamId == name })
}

// send sends m, and returns the link's error once it ended, nil for ctx done, so that Serve returns it.
func (v *Vehicle) send(ctx context.Context, conn *mavlink.Conn, m mavlink.Message) error {
	err := conn.Send(ctx, m)
	if err != nil && (errors.Is(err, mavlink.ErrConnectionLost) || errors.Is(err, mavlink.ErrClosed)) {
		return err
	}

	return nil
}
