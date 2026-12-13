package main

import (
	"net"
	"slices"
	"sync"
	"time"

	"github.com/elojah/mavlink"
	"github.com/elojah/mavlink/dialect/ardupilotmega"
)

// timeLayout is a msg line's TIME: RFC 3339, to the millisecond, always as wide, so that lines sort by it as text.
const timeLayout = "2006-01-02T15:04:05.000Z07:00"

// server is the link and what mavlinkd's clients asked of it: their subscriptions, and the parameters' types seen.
type server struct {
	link    *link
	timeout time.Duration
	queue   int

	// mu guards everything below.
	mu      sync.Mutex
	clients map[*client]struct{}
	// subscriptions holds those to each message, by its ID, in the order they came.
	subscriptions map[uint32][]subscription
	// types holds the type of each parameter a PARAM_VALUE came for, from any request, for a set without one.
	types map[paramKey]ardupilotmega.MavParamType
	// messages holds a message of each ID subscribed to, which route decodes the frames into.
	messages map[uint32]mavlink.Message
	// sent is the clients route queued a frame to, reused from one frame to the next.
	sent []*client
}

// subscription is a client's, to a message from target.
type subscription struct {
	client *client
	target target
	json   bool
}

// paramKey is a parameter, of a component.
type paramKey struct {
	system, component uint8
	name              string
}

// paramValueID is PARAM_VALUE's, whose types route keeps.
var paramValueID = (&ardupilotmega.ParamValue{}).ID()

// newServer returns a server of requests bounded by timeout, holding queue messages at most for each client. Its link
// is set before it serves.
func newServer(timeout time.Duration, queue int) *server {
	return &server{
		timeout: timeout, queue: queue, clients: make(map[*client]struct{}),
		subscriptions: make(map[uint32][]subscription), types: make(map[paramKey]ardupilotmega.MavParamType),
		messages: make(map[uint32]mavlink.Message),
	}
}

// attach returns the client of conn.
func (s *server) attach(conn net.Conn) *client {
	c := newClient(conn, s.queue)
	s.mu.Lock()
	s.clients[c] = struct{}{}
	s.mu.Unlock()

	return c
}

// detach drops c's subscriptions, and lets it go.
func (s *server) detach(c *client) {
	s.mu.Lock()
	defer s.mu.Unlock()
	delete(s.clients, c)
	for id, subs := range s.subscriptions {
		subs = slices.DeleteFunc(subs, func(sub subscription) bool { return sub.client == c })
		if len(subs) == 0 {
			delete(s.subscriptions, id)
			delete(s.messages, id)
		} else {
			s.subscriptions[id] = subs
		}
	}
}

// subscribe subscribes c to the messages of r, from its target.
func (s *server) subscribe(c *client, r request) {
	s.mu.Lock()
	defer s.mu.Unlock()
	for _, id := range r.ids {
		s.subscriptions[id] = append(s.subscriptions[id], subscription{client: c, target: r.target, json: r.json})
	}
}

// paramType returns the type a parameter of the component was last seen with, or false.
func (s *server) paramType(system, component uint8, name string) (ardupilotmega.MavParamType, bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	typ, ok := s.types[paramKey{system: system, component: component, name: name}]

	return typ, ok
}

// route is the Conn's handler, on the goroutine reading the link: it keeps the type of each PARAM_VALUE, and queues f
// to each client subscribed to it, once however many of its subscriptions match, in the format of the first. It never
// blocks, as the Conn's reader must not, but on s.mu: queuing never waits for a client.
func (s *server) route(f *mavlink.Frame) {
	at := time.Now()
	s.mu.Lock()
	defer s.mu.Unlock()
	if f.MessageID == paramValueID {
		var p ardupilotmega.ParamValue
		if f.Decode(&p) == nil {
			s.types[paramKey{system: f.SystemID, component: f.ComponentID, name: p.ParamId}] = p.ParamType
		}
	}
	subs := s.subscriptions[f.MessageID]
	if len(subs) == 0 {
		return
	}

	var lines [2][]byte // text and json, each formatted once, shared by the clients
	s.sent = s.sent[:0]
	for _, sub := range subs {
		if !sub.target.matches(f) || slices.Contains(s.sent, sub.client) {
			continue
		}
		s.sent = append(s.sent, sub.client)
		format := 0
		if sub.json {
			format = 1
		}
		if lines[format] == nil {
			lines[format] = s.appendMessage(nil, at, f, sub.json)
			if lines[format] == nil {
				break
			}
		}
		sub.client.queueMessage(lines[format])
	}
	clear(s.sent)
}

// appendMessage appends f's msg line, with its newline, or returns nil for a frame that does not decode. s.mu is held.
func (s *server) appendMessage(b []byte, at time.Time, f *mavlink.Frame, json bool) []byte {
	m := s.messages[f.MessageID]
	if m == nil {
		if m = ardupilotmega.Dialect.New(f.MessageID); m == nil {
			return nil
		}
		s.messages[f.MessageID] = m
	}
	info, _ := ardupilotmega.Dialect.Info(f.MessageID)
	if f.Decode(m) != nil {
		return nil
	}
	b = at.UTC().AppendFormat(append(b, "msg "...), timeLayout)
	b = appendTarget(append(b, ' '), f.SystemID, f.ComponentID)
	b = append(append(append(b, ' '), info.Name...), ' ')
	if json {
		b, _ = ardupilotmega.AppendJSON(b, m)
	} else {
		b, _ = ardupilotmega.AppendText(b, m)
	}

	return append(b, '\n')
}

// matches reports whether f comes from t: its system and component, either 0 for any.
func (t target) matches(f *mavlink.Frame) bool {
	return (t.system == 0 || t.system == f.SystemID) && (t.component == 0 || t.component == f.ComponentID)
}
