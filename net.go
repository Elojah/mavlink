//go:build !tinygo

package mavlink

import (
	"context"
	"errors"
	"net"
	"sync"
	"syscall"
	"time"
)

// UDPServer is a UDP socket that answers whoever sent to it last, as a ground station on port 14550 answers the
// vehicle, or mavproxy, sending to it. Writes before anything was received are dropped, as UDP drops them when nobody
// listens.
type UDPServer struct {
	conn *net.UDPConn
	mu   sync.Mutex
	peer *net.UDPAddr
}

// udpClient is a connected UDP socket, which reads on past ECONNREFUSED: an ICMP port unreachable, from a write
// before the other end listened.
type udpClient struct {
	*net.UDPConn
}

// Dial connects to address, over network "tcp" or "udp" and their variants, and returns a Conn over the connection:
// see NewConn. A UDP Conn sends to address, and reads what comes from it.
func Dial(ctx context.Context, network, address string, d Dialect, options ...Option) (*Conn, error) {
	var dialer net.Dialer
	conn, err := dialer.DialContext(ctx, network, address)
	if err != nil {
		return nil, err
	}
	if u, ok := conn.(*net.UDPConn); ok {
		return NewConn(udpClient{UDPConn: u}, d, options...), nil
	}

	return NewConn(conn, d, options...), nil
}

// ListenUDP listens on address, such as ":14550", for NewConn.
func ListenUDP(address string) (*UDPServer, error) {
	a, err := net.ResolveUDPAddr("udp", address)
	if err != nil {
		return nil, err
	}
	conn, err := net.ListenUDP("udp", a)
	if err != nil {
		return nil, err
	}

	return &UDPServer{conn: conn}, nil
}

// Addr returns the address s listens on.
func (s *UDPServer) Addr() net.Addr {
	return s.conn.LocalAddr()
}

// Read reads a datagram, whose sender becomes the one writes go to.
func (s *UDPServer) Read(p []byte) (int, error) {
	n, from, err := s.conn.ReadFromUDP(p)
	if from != nil {
		s.mu.Lock()
		s.peer = from
		s.mu.Unlock()
	}

	return n, err
}

// Write sends p to the last sender, or drops it if none yet.
func (s *UDPServer) Write(p []byte) (int, error) {
	s.mu.Lock()
	peer := s.peer
	s.mu.Unlock()
	if peer == nil {
		return len(p), nil
	}

	return s.conn.WriteToUDP(p, peer)
}

// SetWriteDeadline sets the socket's write deadline, for a Conn's timeouts.
func (s *UDPServer) SetWriteDeadline(t time.Time) error {
	return s.conn.SetWriteDeadline(t)
}

// Close closes the socket.
func (s *UDPServer) Close() error {
	return s.conn.Close()
}

func (u udpClient) Read(p []byte) (int, error) {
	for {
		n, err := u.UDPConn.Read(p)
		if n == 0 && errors.Is(err, syscall.ECONNREFUSED) {
			continue
		}

		return n, err
	}
}
