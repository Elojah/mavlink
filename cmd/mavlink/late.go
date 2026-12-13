package main

import (
	"bytes"
	"time"
)

// late skips the lines of standard input whose time passed by more than max, for --max-delay: lines that waited in a
// pipe while a command down it was slow, so that a backlog is not sent long after the times it was for. A line's time
// is its first field, up to a space, in RFC 3339, as alarm ring writes it. Not Unix seconds: a value would pass for
// one, from 1970, and every line be skipped.
//
// A skip is no failure, as for alarm's --max-delay: the lines skipped in a row are counted, and reported once the next
// line goes through or input ends. A line without a time is a failure, reported, and skipped too. Its methods are
// called from one goroutine.
type late struct {
	s *session
	// max is --max-delay, 0 for none: every line goes through.
	max     time.Duration
	skipped int
}

// keep returns whether line goes through, reporting it unless it holds a time.
func (l *late) keep(line []byte) bool {
	if l.max == 0 {
		return true
	}
	field, _, _ := bytes.Cut(line, []byte{' '})
	at, err := time.Parse(time.RFC3339, string(field))
	if err == nil && time.Since(at) > l.max {
		l.skipped++

		return false
	}
	l.flush()
	if err != nil {
		l.s.warnf("line %q: no time first, for --max-delay: want RFC 3339, as alarm ring writes", line)

		return false
	}

	return true
}

// flush reports the lines skipped since the last report.
func (l *late) flush() {
	switch l.skipped {
	case 0:
		return
	case 1:
		l.s.logf("skipped 1 line, more than %s late", l.max)
	default:
		l.s.logf("skipped %d lines, more than %s late", l.skipped, l.max)
	}
	l.skipped = 0
}
