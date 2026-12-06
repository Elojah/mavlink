package mavlink

import "time"

// The defaults: a ground station's IDs, as most tools take, MAVLink 2, and a request's timeout.
const (
	defaultSystemID    = 255
	defaultComponentID = 190 // MAV_COMP_ID_MISSIONPLANNER
	defaultTimeout     = 5 * time.Second
)

// Option configures a Writer, a Reader or a Conn. Each says which it applies to: the others ignore it.
type Option func(*config)

type config struct {
	systemID    uint8
	componentID uint8
	version     Version
	key         *[32]byte
	linkID      uint8
	unsigned    func(*Frame) bool
	timeout     time.Duration
	handler     func(*Frame)
	invalid     func(error)
	heartbeat   time.Duration
	beat        Message
}

func newConfig(options []Option) config {
	c := config{
		systemID:    defaultSystemID,
		componentID: defaultComponentID,
		version:     V2,
		timeout:     defaultTimeout,
	}
	for _, o := range options {
		o(&c)
	}

	return c
}

// signing returns the signing c sets, or nil.
func (c *config) signing() *signing {
	if c.key == nil {
		return nil
	}

	return newSigning(*c.key, c.linkID, c.unsigned)
}

// WithSystemID sets the system ID of the frames written, 255 by default, a ground station's. Writer and Conn.
func WithSystemID(id uint8) Option {
	return func(c *config) { c.systemID = id }
}

// WithComponentID sets the component ID of the frames written, 190 by default, MAV_COMP_ID_MISSIONPLANNER. Writer and
// Conn.
func WithComponentID(id uint8) Option {
	return func(c *config) { c.componentID = id }
}

// WithVersion sets the version of the frames written, V2 by default. V1 refuses messages past ID 255, and leaves
// extensions out. Writer and Conn.
func WithVersion(v Version) Option {
	return func(c *config) { c.version = v }
}

// WithSigning signs the frames written with key, sent on link linkID, and refuses those read that are not signed
// with it: unsigned, see WithUnsigned, forged, or replayed. MAVLink 2 only. Writer, Reader and Conn.
func WithSigning(key [32]byte, linkID uint8) Option {
	return func(c *config) {
		c.key = &key
		c.linkID = linkID
	}
}

// WithUnsigned lets the unsigned frames that accept returns true for through, with WithSigning: some radios, for one,
// send RADIO_STATUS unsigned. Reader and Conn.
func WithUnsigned(accept func(*Frame) bool) Option {
	return func(c *config) { c.unsigned = accept }
}

// WithTimeout bounds each Send, and each Request's wait, 5s by default, besides their ctx; 0 for ctx alone. Conn.
func WithTimeout(d time.Duration) Option {
	return func(c *config) { c.timeout = d }
}

// WithHandler sets what receives the frames read, in order, from the goroutine reading the link: valid until it
// returns. It must not block for long, which holds up reading, nor call Close. Conn.
func WithHandler(handler func(*Frame)) Option {
	return func(c *config) { c.handler = handler }
}

// WithInvalid sets what receives the frames dropped, *FrameError, from the goroutine reading the link: noise on a
// serial line, an unknown message, a bad signature. They are dropped silently by default. Conn.
func WithInvalid(invalid func(error)) Option {
	return func(c *config) { c.invalid = invalid }
}

// WithHeartbeat sends m every period, from the start, as each MAVLink component must, HEARTBEAT at 1 Hz, for others
// to see it: m is a HEARTBEAT, such as common.Heartbeat, which must not be changed after. Conn.
func WithHeartbeat(period time.Duration, m Message) Option {
	return func(c *config) {
		c.heartbeat = period
		c.beat = m
	}
}
