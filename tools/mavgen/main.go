// Command mavgen generates the dialect packages, dialect/..., from MAVLink's definitions, vendored in xml/ at the
// commit xml/REF names: `go generate ./dialect` runs it, and `make dialects` vendors another commit first.
//
// Each definition file becomes a package of the same name, lower case: its messages as structs with their encoding,
// its enums as types with their constants, and its Dialect. What it includes is aliased from the included packages,
// so that each type is declared once, and one import is enough.
package main

import (
	"flag"
	"log"
	"os"
	"path/filepath"
	"strings"
)

func main() {
	in := flag.String("in", "xml", "directory of the definitions, of REF, and of COPYING")
	out := flag.String("out", "../../dialect", "directory of the packages to write")
	flag.Parse()

	if err := run(*in, *out); err != nil {
		log.Fatal(err)
	}
}

func run(in, out string) error {
	ref, err := os.ReadFile(filepath.Join(in, "REF")) //nolint:gosec // the vendored definitions
	if err != nil {
		return err
	}
	m, err := load(in)
	if err != nil {
		return err
	}
	for _, f := range m.sorted() {
		p, err := newPkg(f, strings.TrimSpace(string(ref)))
		if err != nil {
			return err
		}
		files, err := p.generate()
		if err != nil {
			return err
		}
		dir := filepath.Join(out, f.pkg)
		if err := os.MkdirAll(dir, 0o750); err != nil {
			return err
		}
		for name, src := range files {
			if err := os.WriteFile(filepath.Join(dir, name), src, 0o600); err != nil {
				return err
			}
		}
	}
	// The generated code is MIT licensed, under the notice in COPYING, which must come with it.
	license, err := os.ReadFile(filepath.Join(in, "COPYING")) //nolint:gosec // the vendored definitions
	if err != nil {
		return err
	}

	return os.WriteFile(filepath.Join(out, "COPYING"), license, 0o600) //nolint:gosec // the caller gives the directory
}
