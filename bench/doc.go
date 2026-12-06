// Package bench compares github.com/elojah/mavlink with github.com/bluenviron/gomavlib/v4: its tests check that both
// encode every message they share into the same bytes, and its benchmarks run each case with both, as sub-benchmarks
// lib=mavlink and lib=gomavlib, for `make compare` to put side by side. It is a module of its own, so that gomavlib
// stays out of the library's go.mod.
package bench
