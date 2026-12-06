package main

import (
	"encoding/xml"
	"fmt"
	"os"
	"strconv"
)

// xmlFile is a MAVLink definition file, as mavlink/mavlink's message_definitions/v1.0 lay them out.
type xmlFile struct {
	Includes []string     `xml:"include"`
	Version  string       `xml:"version"`
	Dialect  string       `xml:"dialect"`
	Enums    []xmlEnum    `xml:"enums>enum"`
	Messages []xmlMessage `xml:"messages>message"`
}

// xmlStatus is a deprecated or superseded element's note.
type xmlStatus struct {
	Since      string `xml:"since,attr"`
	ReplacedBy string `xml:"replaced_by,attr"`
	Text       string `xml:",chardata"`
}

type xmlEnum struct {
	Name        string     `xml:"name,attr"`
	Bitmask     string     `xml:"bitmask,attr"`
	Description string     `xml:"description"`
	Deprecated  *xmlStatus `xml:"deprecated"`
	Superseded  *xmlStatus `xml:"superseded"`
	WIP         *struct{}  `xml:"wip"`
	Entries     []xmlEntry `xml:"entry"`
}

type xmlEntry struct {
	Name        string     `xml:"name,attr"`
	Value       string     `xml:"value,attr"`
	Description string     `xml:"description"`
	Deprecated  *xmlStatus `xml:"deprecated"`
	Superseded  *xmlStatus `xml:"superseded"`
	WIP         *struct{}  `xml:"wip"`
}

type xmlField struct {
	Type        string `xml:"type,attr"`
	Name        string `xml:"name,attr"`
	Enum        string `xml:"enum,attr"`
	Units       string `xml:"units,attr"`
	Description string `xml:",chardata"`
}

// xmlMessage is a message, its fields in the file's order, Extensions the index of the first after <extensions/>.
type xmlMessage struct {
	ID          uint32
	Name        string
	Description string
	Deprecated  *xmlStatus
	Superseded  *xmlStatus
	WIP         bool
	Fields      []xmlField
	Extensions  int
}

// UnmarshalXML reads a message by hand: <extensions/> is a marker between fields, which struct tags cannot place.
func (m *xmlMessage) UnmarshalXML(d *xml.Decoder, start xml.StartElement) error {
	for _, a := range start.Attr {
		switch a.Name.Local {
		case "id":
			id, err := strconv.ParseUint(a.Value, 10, 32)
			if err != nil {
				return fmt.Errorf("message id %q: %w", a.Value, err)
			}
			m.ID = uint32(id)
		case "name":
			m.Name = a.Value
		}
	}
	m.Extensions = -1
	for {
		tok, err := d.Token()
		if err != nil {
			return err
		}
		switch t := tok.(type) {
		case xml.StartElement:
			if err := m.element(d, t); err != nil {
				return err
			}
		case xml.EndElement:
			if m.Extensions < 0 {
				m.Extensions = len(m.Fields)
			}

			return nil
		}
	}
}

func (m *xmlMessage) element(d *xml.Decoder, t xml.StartElement) error {
	switch t.Name.Local {
	case "description":
		return d.DecodeElement(&m.Description, &t)
	case "field":
		var f xmlField
		if err := d.DecodeElement(&f, &t); err != nil {
			return err
		}
		m.Fields = append(m.Fields, f)

		return nil
	case "extensions":
		m.Extensions = len(m.Fields)
	case "wip":
		m.WIP = true
	case "deprecated":
		m.Deprecated = new(xmlStatus)

		return d.DecodeElement(m.Deprecated, &t)
	case "superseded":
		m.Superseded = new(xmlStatus)

		return d.DecodeElement(m.Superseded, &t)
	}

	return d.Skip()
}

func readFile(path string) (*xmlFile, error) {
	b, err := os.ReadFile(path) //nolint:gosec // the vendored definitions
	if err != nil {
		return nil, err
	}
	var f xmlFile
	if err := xml.Unmarshal(b, &f); err != nil {
		return nil, fmt.Errorf("%s: %w", path, err)
	}

	return &f, nil
}
