package main

import (
	"os"

	"golang.org/x/sys/unix"
)

// speeds are the baud rates termios takes, as its constants: a telemetry radio's 57600, a flight controller's UART up
// to 921600 and beyond.
var speeds = map[int]uint32{
	1200: unix.B1200, 2400: unix.B2400, 4800: unix.B4800, 9600: unix.B9600, 19200: unix.B19200, 38400: unix.B38400,
	57600: unix.B57600, 115200: unix.B115200, 230400: unix.B230400, 460800: unix.B460800, 500000: unix.B500000,
	921600: unix.B921600, 1000000: unix.B1000000, 1500000: unix.B1500000, 2000000: unix.B2000000,
}

// validBaud reports whether the serial port can run at baud.
func validBaud(baud int) bool {
	_, ok := speeds[baud]

	return ok
}

// openSerial opens the serial port at path, raw, 8N1 at baud, as MAVLink is spoken: no echo, no flow control, and no
// byte translated. A USB port, /dev/ttyACM0, ignores the rate.
//
// O_NONBLOCK puts the file in Go's poller, so that its writes take the deadlines a Conn sets, and Close ends a read
// waiting, and keeps the open from waiting for a modem's carrier. The settings go through SyscallConn: Fd would make
// the file blocking again.
func openSerial(path string, baud int) (*os.File, error) {
	f, err := os.OpenFile(path, os.O_RDWR|unix.O_NOCTTY|unix.O_NONBLOCK, 0) //nolint:gosec // Opening the port named on the command line is the point.
	if err != nil {
		return nil, err
	}
	raw, err := f.SyscallConn()
	if err == nil {
		var setErr error
		err = raw.Control(func(fd uintptr) { setErr = setTermios(int(fd), baud) }) //nolint:gosec // a file descriptor fits an int
		if err == nil {
			err = setErr
		}
	}
	if err != nil {
		_ = f.Close()

		return nil, &os.PathError{Op: "set", Path: path, Err: err}
	}

	return f, nil
}

// setTermios sets the tty fd raw, 8N1 at baud, as cfmakeraw then cfsetspeed would, and drops what it holds unread or
// unsent.
func setTermios(fd, baud int) error {
	t, err := unix.IoctlGetTermios(fd, unix.TCGETS)
	if err != nil {
		return err
	}
	speed := speeds[baud]
	t.Iflag &^= unix.IGNBRK | unix.BRKINT | unix.PARMRK | unix.ISTRIP | unix.INLCR | unix.IGNCR | unix.ICRNL | unix.IXON | unix.IXOFF | unix.IXANY
	t.Oflag &^= unix.OPOST
	t.Lflag &^= unix.ECHO | unix.ECHONL | unix.ICANON | unix.ISIG | unix.IEXTEN
	t.Cflag &^= unix.CSIZE | unix.PARENB | unix.PARODD | unix.CSTOPB | unix.CRTSCTS | unix.CBAUD
	t.Cflag |= unix.CS8 | unix.CREAD | unix.CLOCAL | speed
	// A read returns what came, at once. With nothing come, VMIN 1 fails it with EAGAIN, for Go's poller to wait: VMIN
	// 0 would return 0 bytes, which Go takes for EOF, and the Conn for the link's end.
	t.Cc[unix.VMIN], t.Cc[unix.VTIME] = 1, 0
	t.Ispeed, t.Ospeed = speed, speed
	if err := unix.IoctlSetTermios(fd, unix.TCSETS, t); err != nil {
		return err
	}

	return unix.IoctlSetInt(fd, unix.TCFLSH, unix.TCIOFLUSH)
}
