package main

import (
	"bytes"
	"fmt"
	"strings"
)

// text writes text.go: AppendText and AppendJSON, the fields of the dialect's messages as text, and Lookup, its
// enums' entries by name. A package formats its own messages, and passes the others to the packages it includes,
// which declare them.
func (p *pkg) text(b *bytes.Buffer) {
	p.use(module)
	p.use(module + "/internal/wire")
	comment(b, "", "AppendText appends m's fields as NAME=VALUE, separated by spaces, in the definition's order and with "+
		"its names: integers and floats in decimal, enums by their names, as String gives them, strings quoted as in Go, "+
		"and arrays as their elements separated by commas, such as type=MAV_TYPE_GCS custom_mode=0. It returns b and "+
		"false for a message not of the dialect.")
	b.WriteString("func AppendText(b []byte, m mavlink.Message) ([]byte, bool) {\nreturn appendFields(b, m, false)\n}\n\n")
	comment(b, "", "AppendJSON appends m's fields as a JSON object, by the definition's names: numbers, enums' names "+
		"and strings as strings, arrays as arrays, and floats NaN or infinite as null. It returns b and false for a "+
		"message not of the dialect.")
	b.WriteString("func AppendJSON(b []byte, m mavlink.Message) ([]byte, bool) {\nreturn appendFields(b, m, true)\n}\n\n")
	p.lookup(b)

	var own []*message
	for _, msg := range p.all {
		if msg.file == p.f {
			own = append(own, msg)
		}
	}
	b.WriteString("func appendFields(b []byte, m mavlink.Message, json bool) ([]byte, bool) {\n")
	if len(own) > 0 {
		b.WriteString("f := wire.Fields{B: b, JSON: json}\nf.Begin()\nswitch m := m.(type) {\n")
		for _, msg := range own {
			fmt.Fprintf(b, "case *%s:\nfields%s(&f, m)\n", msg.goName, msg.goName)
		}
		b.WriteString("default:\n")
	}
	p.included(b)
	if len(own) > 0 {
		b.WriteString("}\n\nreturn f.End(), true\n")
	}
	b.WriteString("}\n\n")

	for _, msg := range own {
		p.fields(b, msg)
	}
}

// lookup writes Lookup, over every entry of the dialect's enums, its includes' too.
func (p *pkg) lookup(b *bytes.Buffer) {
	comment(b, "", "Lookup returns the enum and the value of the entry name of one of the dialect's enums, such as "+
		"MAV_PARAM_TYPE and 9 for MAV_PARAM_TYPE_REAL32, its includes' entries and those it adds to them included, or "+
		"false if there is none.")
	b.WriteString("func Lookup(name string) (enum string, value uint64, ok bool) {\n")
	cases := 0
	for _, pe := range p.enums {
		for _, en := range pe.entries {
			if cases == 0 {
				b.WriteString("switch name {\n")
			}
			cases++
			fmt.Fprintf(b, "case %q:\nreturn %q, %d, true\n", en.name, pe.enum.name, en.value)
		}
	}
	if cases > 0 {
		b.WriteString("}\n\n")
	}
	b.WriteString("return \"\", 0, false\n}\n\n")
}

// included writes what appends the fields of a message one of the included packages declares, or returns false.
func (p *pkg) included(b *bytes.Buffer) {
	if len(p.f.includes) == 0 {
		b.WriteString("return b, false\n")

		return
	}
	appends := func(name string) string {
		funcs := make([]string, 0, len(p.f.includes))
		for _, inc := range p.f.includes {
			p.use(module + "/dialect/" + inc.pkg)
			funcs = append(funcs, inc.pkg+"."+name)
		}

		return "[...]func([]byte, mavlink.Message) ([]byte, bool){" + strings.Join(funcs, ", ") + "}"
	}
	fmt.Fprintf(b, "appends := %s\nif json {\nappends = %s\n}\n", appends("AppendText"), appends("AppendJSON"))
	b.WriteString("for _, include := range appends {\nif out, ok := include(b, m); ok {\nreturn out, true\n}\n}\n\n")
	b.WriteString("return b, false\n")
}

// fields writes the function appending msg's fields, in the definition's order.
func (p *pkg) fields(b *bytes.Buffer, msg *message) {
	fmt.Fprintf(b, "func fields%s(f *wire.Fields, m *%s) {\n", msg.goName, msg.goName)
	for i := range msg.x.Fields {
		fd := msg.field(msg.x.Fields[i].Name)
		v := "m." + fd.goName
		fmt.Fprintf(b, "f.Name(%q)\n", fd.name)
		switch {
		case fd.array == 0:
			b.WriteString(textValue(fd, v) + "\n")
		case fd.typ == "char":
			fmt.Fprintf(b, "f.String(%s)\n", v)
		default:
			fmt.Fprintf(b, "f.Open()\nfor _, v := range %s {\n%s\n}\nf.Close()\n", v, textValue(fd, "v"))
		}
	}
	b.WriteString("}\n\n")
}

// textValue returns the statement appending v, fd or one of its elements.
func textValue(fd *field, v string) string {
	t := fd.elemType()
	switch {
	case fd.typed():
		return "f.Enum(" + v + ".String())"
	case fd.typ == "float":
		return "f.Float32(" + v + ")"
	case fd.typ == "double":
		return "f.Float64(" + v + ")"
	case strings.HasPrefix(fd.typ, "int"):
		if t != "int64" {
			v = "int64(" + v + ")"
		}

		return "f.Int(" + v + ")"
	default:
		if t != "uint64" {
			v = "uint64(" + v + ")"
		}

		return "f.Uint(" + v + ")"
	}
}
