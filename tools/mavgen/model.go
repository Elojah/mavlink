package main

import (
	"cmp"
	"errors"
	"fmt"
	"path/filepath"
	"slices"
	"strconv"
	"strings"
	"unicode"
)

// file is a definition file, and a package of the dialect it holds.
type file struct {
	name     string // as the file, uAvionix
	pkg      string // the Go package, uavionix
	x        *xmlFile
	includes []*file
	messages []*message
	defs     []*enumDef
}

// enum is an enum by name, across the files that define it, or add entries to it.
type enum struct {
	name    string
	goName  string
	bitmask bool
	signed  bool
	bits    int
	// The widest unsigned and signed fields referring to it, in bits, and its largest value.
	unsignedBits, signedBits int
	maxValue                 uint64
}

// enumDef is an enum's entries in one file.
type enumDef struct {
	enum    *enum
	file    *file
	x       *xmlEnum
	entries []*entry
}

type entry struct {
	name   string
	goName string
	value  uint64
	x      *xmlEntry
}

type message struct {
	id       uint32
	name     string
	goName   string
	file     *file
	x        *xmlMessage
	fields   []*field // in wire order
	crcExtra uint8
	length   int // extensions included
	base     int // without them
}

type field struct {
	name      string
	goName    string
	typ       string // the element's type in the XML, uint8_t for uint8_t_mavlink_version
	array     int    // 0 for a scalar
	size      int    // of an element
	offset    int
	extension bool
	enumName  string
	enum      *enum // nil if its Go type is the integer's, enumName or not
	x         *xmlField
}

// sizes holds each wire type's size, which orders fields.
var sizes = map[string]int{
	"char": 1, "uint8_t": 1, "int8_t": 1,
	"uint16_t": 2, "int16_t": 2,
	"uint32_t": 4, "int32_t": 4, "float": 4,
	"uint64_t": 8, "int64_t": 8, "double": 8,
}

// goTypes holds each wire type's Go type.
var goTypes = map[string]string{
	"char": "byte", "uint8_t": "uint8", "int8_t": "int8",
	"uint16_t": "uint16", "int16_t": "int16",
	"uint32_t": "uint32", "int32_t": "int32", "float": "float32",
	"uint64_t": "uint64", "int64_t": "int64", "double": "float64",
}

// model is every file of a directory, their enums, and their messages.
type model struct {
	files map[string]*file
	enums map[string]*enum
}

// load reads and resolves every definition file in dir.
func load(dir string) (*model, error) {
	paths, err := filepath.Glob(filepath.Join(dir, "*.xml"))
	if err != nil {
		return nil, err
	}
	m := &model{files: map[string]*file{}, enums: map[string]*enum{}}
	for _, path := range paths {
		x, err := readFile(path)
		if err != nil {
			return nil, err
		}
		name := strings.TrimSuffix(filepath.Base(path), ".xml")
		m.files[name] = &file{name: name, pkg: strings.ToLower(name), x: x}
	}
	for _, f := range m.sorted() {
		for _, inc := range f.x.Includes {
			g, ok := m.files[strings.TrimSuffix(inc, ".xml")]
			if !ok {
				return nil, fmt.Errorf("%w: %s: include %s not found", errInvalid, f.name, inc)
			}
			f.includes = append(f.includes, g)
		}
	}
	for _, f := range m.sorted() {
		if err := checkCycle(f, nil); err != nil {
			return nil, err
		}
	}
	for _, f := range m.sorted() {
		if err := m.loadEnums(f); err != nil {
			return nil, err
		}
	}
	for _, f := range m.sorted() {
		for i := range f.x.Messages {
			msg, err := m.newMessage(f, &f.x.Messages[i])
			if err != nil {
				return nil, fmt.Errorf("%s: %w", f.name, err)
			}
			f.messages = append(f.messages, msg)
		}
	}
	for _, e := range m.enums {
		e.size()
	}

	return m, nil
}

// sorted returns the files by name, so that the output does not depend on map order.
func (m *model) sorted() []*file {
	files := make([]*file, 0, len(m.files))
	for _, f := range m.files {
		files = append(files, f)
	}
	slices.SortFunc(files, func(a, b *file) int { return cmp.Compare(a.name, b.name) })

	return files
}

func checkCycle(f *file, path []*file) error {
	if slices.Contains(path, f) {
		return fmt.Errorf("%w: include cycle through %s", errInvalid, f.name)
	}
	for _, inc := range f.includes {
		if err := checkCycle(inc, append(path, f)); err != nil {
			return err
		}
	}

	return nil
}

func (m *model) loadEnums(f *file) error {
	for i := range f.x.Enums {
		x := &f.x.Enums[i]
		e, ok := m.enums[x.Name]
		if !ok {
			e = &enum{name: x.Name, goName: camel(x.Name)}
			m.enums[x.Name] = e
		}
		e.bitmask = e.bitmask || x.Bitmask == "true"
		def := &enumDef{enum: e, file: f, x: x}
		for j := range x.Entries {
			xe := &x.Entries[j]
			v, err := strconv.ParseUint(xe.Value, 10, 64)
			if err != nil {
				return fmt.Errorf("%s: %s: value %q: %w", f.name, xe.Name, xe.Value, err)
			}
			e.maxValue = max(e.maxValue, v)
			def.entries = append(def.entries, &entry{name: xe.Name, goName: camel(xe.Name), value: v, x: xe})
		}
		f.defs = append(f.defs, def)
	}

	return nil
}

func (m *model) newMessage(f *file, x *xmlMessage) (*message, error) {
	msg := &message{id: x.ID, name: x.Name, goName: camel(x.Name), file: f, x: x}
	for i := range x.Fields {
		xf := &x.Fields[i]
		fd, err := m.newField(xf, i >= x.Extensions)
		if err != nil {
			return nil, fmt.Errorf("%s.%s: %w", x.Name, xf.Name, err)
		}
		msg.fields = append(msg.fields, fd)
	}
	// Wire order: fields before the extensions by element size, largest first, keeping the file's order otherwise,
	// then the extensions as they come, so that adding one changes nothing before it.
	slices.SortStableFunc(msg.fields[:x.Extensions], func(a, b *field) int { return b.size - a.size })
	offset := 0
	for _, fd := range msg.fields {
		fd.offset = offset
		offset += fd.size * max(fd.array, 1)
		if !fd.extension {
			msg.base = offset
		}
	}
	msg.length = offset
	if msg.length > 255 {
		return nil, fmt.Errorf("%w: %s: payload of %d bytes", errInvalid, x.Name, msg.length)
	}
	msg.crcExtra = msg.computeCRCExtra()

	return msg, nil
}

func (m *model) newField(x *xmlField, extension bool) (*field, error) {
	typ, array := x.Type, 0
	if i := strings.IndexByte(typ, '['); i >= 0 {
		n, err := strconv.Atoi(strings.TrimSuffix(typ[i+1:], "]"))
		if err != nil || n <= 0 || n > 255 {
			return nil, fmt.Errorf("%w: type %q", errInvalid, x.Type)
		}
		typ, array = typ[:i], n
	}
	if typ == "uint8_t_mavlink_version" {
		typ = "uint8_t"
	}
	size, ok := sizes[typ]
	if !ok {
		return nil, fmt.Errorf("%w: type %q", errInvalid, x.Type)
	}
	fd := &field{
		name: x.Name, goName: camel(x.Name), typ: typ, array: array, size: size, extension: extension,
		enumName: x.Enum, x: x,
	}
	if x.Enum != "" {
		e, ok := m.enums[x.Enum]
		if !ok {
			return nil, fmt.Errorf("%w: enum %s not defined", errInvalid, x.Enum)
		}
		switch {
		case strings.HasPrefix(typ, "uint"):
			e.unsignedBits = max(e.unsignedBits, 8*size)
		case strings.HasPrefix(typ, "int"):
			e.signedBits = max(e.signedBits, 8*size)
		default:
			return nil, fmt.Errorf("%w: enum %s on a %s", errInvalid, x.Enum, typ)
		}
		fd.enum = e // cleared by resolveEnums if signedness differs
	}

	return fd, nil
}

// computeCRCExtra returns CRC_EXTRA, as MAVLink's generator computes it: the X.25 checksum of the name, then of each
// field before the extensions in wire order, its type, its name, and its array length as a byte, folded on 8 bits.
func (msg *message) computeCRCExtra() uint8 {
	crc := uint16(0xFFFF)
	add := func(s string) {
		for i := range len(s) {
			crc = accumulate(crc, s[i])
		}
	}
	add(msg.name + " ")
	for _, fd := range msg.fields {
		if fd.extension {
			break
		}
		add(fd.typ + " ")
		add(fd.name + " ")
		if fd.array > 0 {
			crc = accumulate(crc, byte(fd.array)) //nolint:gosec // a payload, arrays included, holds at most 255 bytes
		}
	}

	return byte(crc&0xFF) ^ byte(crc>>8)
}

// accumulate is the library's checksum, CRC-16/MCRF4XX: tools/mavgen does not import the library.
func accumulate(crc uint16, b byte) uint16 {
	t := b ^ byte(crc&0xFF)
	t ^= t << 4

	return crc>>8 ^ uint16(t)<<8 ^ uint16(t)<<3 ^ uint16(t)>>4
}

// size sets the enum's Go type: unsigned unless only signed fields refer to it, as wide as its widest field and its
// largest value.
func (e *enum) size() {
	e.signed = e.unsignedBits == 0 && e.signedBits > 0
	if e.signed {
		e.bits = max(e.signedBits, bitsFor(e.maxValue<<1))
	} else {
		e.bits = max(e.unsignedBits, bitsFor(e.maxValue))
	}
}

// goType returns the enum's Go type.
func (e *enum) goType() string {
	if e.signed {
		return "int" + strconv.Itoa(e.bits)
	}

	return "uint" + strconv.Itoa(e.bits)
}

// typed reports whether fd's Go type is its enum's: when they agree on signedness and width, so that the field holds
// what the wire carries, no more. An enum is as wide as its widest field: a narrower one stays an integer.
func (fd *field) typed() bool {
	return fd.enum != nil && strings.HasPrefix(fd.typ, "int") == fd.enum.signed && fd.enum.bits == 8*fd.size
}

// elemType returns the Go type of fd, or of one of its elements.
func (fd *field) elemType() string {
	if fd.typed() {
		return fd.enum.goName
	}

	return goTypes[fd.typ]
}

// goType returns fd's Go type: a char array is a string.
func (fd *field) goType() string {
	switch {
	case fd.array == 0:
		return fd.elemType()
	case fd.typ == "char":
		return "string"
	default:
		return "[" + strconv.Itoa(fd.array) + "]" + fd.elemType()
	}
}

func bitsFor(v uint64) int {
	switch {
	case v <= 0xFF:
		return 8
	case v <= 0xFFFF:
		return 16
	case v <= 0xFFFFFFFF:
		return 32
	default:
		return 64
	}
}

// closure returns f and the files it includes, recursively, each once, those included before those including them.
func (f *file) closure() []*file {
	var files []*file
	var walk func(*file)
	walk = func(g *file) {
		if slices.Contains(files, g) {
			return
		}
		for _, inc := range g.includes {
			walk(inc)
		}
		files = append(files, g)
	}
	walk(f)

	return files
}

// owner returns the file whose package declares the enum's type for f: the first include, in order, whose closure
// defines it, recursively, else f. Others add constants of its type.
func (f *file) owner(name string) *file {
	for _, inc := range f.includes {
		for _, g := range inc.closure() {
			if g.def(name) != nil {
				return inc.owner(name)
			}
		}
	}

	return f
}

func (f *file) def(name string) *enumDef {
	for _, d := range f.defs {
		if d.enum.name == name {
			return d
		}
	}

	return nil
}

// version returns f's MAVLink version: its own, or the first include's, recursively, or 0.
func (f *file) version() int {
	if v, err := strconv.Atoi(strings.TrimSpace(f.x.Version)); err == nil {
		return v
	}
	for _, inc := range f.includes {
		if v := inc.version(); v != 0 {
			return v
		}
	}

	return 0
}

var (
	// errInvalid is a definition the generator refuses: one undefined, ill-typed, or contradicting another.
	errInvalid = errors.New("invalid definition")
	// errCollision is a Go name two definitions map to.
	errCollision = errors.New("name collision")
)

// camel turns a MAVLink name into a Go one: GPS_RAW_INT into GpsRawInt. An underscore between digits stays, so that
// NIC_CR_7_5_M and NIC_CR_75_M stay apart.
func camel(s string) string {
	var b strings.Builder
	for part := range strings.SplitSeq(s, "_") {
		if part == "" {
			continue
		}
		r := []rune(strings.ToLower(part))
		if out := b.String(); out != "" && unicode.IsDigit(rune(out[len(out)-1])) && unicode.IsDigit(r[0]) {
			b.WriteByte('_')
		}
		r[0] = unicode.ToUpper(r[0])
		b.WriteString(string(r))
	}
	out := b.String()
	if out == "" || !unicode.IsLetter([]rune(out)[0]) {
		return "X" + out
	}

	return out
}
