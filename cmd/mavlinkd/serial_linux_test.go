package main

import (
	"context"
	"errors"
	"fmt"
	"os"
	"testing"

	"github.com/elojah/mavlink"
	"golang.org/x/sys/unix"
)

// TestOpenSerial checks openSerial sets a port raw, 8N1 at the rate asked, through a pseudo-terminal: a link whose
// line discipline would garble frames unless raw.
func TestOpenSerial(t *testing.T) {
	t.Parallel()
	_, path := openPTY(t)
	port, err := openSerial(path, 115200)
	if err != nil {
		t.Fatal(err)
	}
	defer func() { _ = port.Close() }()

	raw, err := port.SyscallConn()
	if err != nil {
		t.Fatal(err)
	}
	var tio *unix.Termios
	ctlErr := raw.Control(func(fd uintptr) { tio, err = unix.IoctlGetTermios(int(fd), unix.TCGETS) }) //nolint:gosec // a file descriptor fits an int
	if ctlErr != nil || err != nil {
		t.Fatal(ctlErr, err)
	}
	for _, check := range []struct {
		name      string
		flag      uint32
		mask, set uint32
	}{
		{"lflag", tio.Lflag, unix.ICANON | unix.ECHO | unix.ISIG | unix.IEXTEN, 0},
		{"iflag", tio.Iflag, unix.ICRNL | unix.IXON | unix.IXOFF | unix.ISTRIP, 0},
		{"oflag", tio.Oflag, unix.OPOST, 0},
		{"vmin", uint32(tio.Cc[unix.VMIN]), 0xFF, 1},
		{"vtime", uint32(tio.Cc[unix.VTIME]), 0xFF, 0},
		{"cflag", tio.Cflag, unix.CSIZE | unix.PARENB | unix.PARODD | unix.CSTOPB | unix.CBAUD, unix.CS8 | unix.B115200},
	} {
		if got := check.flag & check.mask; got != check.set {
			t.Errorf("%s: got %#x, want %#x", check.name, got, check.set)
		}
	}
}

// TestRun_Serial serves a vehicle through a pseudo-terminal, as on a USB adapter: values whose bytes are \n, \r, XON
// and XOFF, which a cooked tty would translate.
func TestRun_Serial(t *testing.T) {
	t.Parallel()
	master, path := openPTY(t)
	v := newVehicle()
	ctx, cancel := context.WithCancel(context.Background())
	served := make(chan error, 1)
	go func() { served <- v.Serve(ctx, master) }()
	// The daemon stops first, closing the slave, which the master reads as EIO: the link lost.
	t.Cleanup(func() {
		cancel()
		if err := <-served; err != nil && !errors.Is(err, mavlink.ErrConnectionLost) {
			t.Errorf("Serve returned %v", err)
		}
	})

	socket, _ := start(t, "-b", "115200", path)
	dial(t, socket).asks(
		// 0x40130d0a and 0x40111311.
		[2]string{"set 1:1 0 BATT_LOW_VOLT 2.2976708 MAV_PARAM_TYPE_REAL32", "ok 2.2976708 MAV_PARAM_TYPE_REAL32"},
		[2]string{"set 1:1 0 BATT_LOW_VOLT 2.2667887", "ok 2.2667887 MAV_PARAM_TYPE_REAL32"},
		[2]string{"get 1:1 BATT_LOW_VOLT", "ok 2.2667887 MAV_PARAM_TYPE_REAL32"},
	)
}

// openPTY opens a pseudo-terminal, and returns its master and its slave's path. It skips the test without one.
func openPTY(t *testing.T) (*os.File, string) {
	t.Helper()
	master, err := os.OpenFile("/dev/ptmx", os.O_RDWR|unix.O_NOCTTY, 0)
	if err != nil {
		t.Skipf("no pseudo-terminal: %v", err)
	}
	t.Cleanup(func() { _ = master.Close() })

	raw, err := master.SyscallConn()
	if err != nil {
		t.Fatal(err)
	}
	var n int
	ctlErr := raw.Control(func(fd uintptr) {
		if err = unix.IoctlSetPointerInt(int(fd), unix.TIOCSPTLCK, 0); err == nil { //nolint:gosec // a file descriptor fits an int
			n, err = unix.IoctlGetInt(int(fd), unix.TIOCGPTN) //nolint:gosec // a file descriptor fits an int
		}
	})
	if ctlErr != nil || err != nil {
		t.Fatal(ctlErr, err)
	}

	return master, fmt.Sprintf("/dev/pts/%d", n)
}
