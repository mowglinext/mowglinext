package foxglove

import (
	"encoding/json"
	"fmt"
	"math"
	"sort"
	"strconv"
	"sync"
)

// deserializeCDRJSON writes the JSON of one CDR frame straight from the wire,
// without the map[string]interface{} tree DeserializeCDR builds. Every frame of
// every subscribed topic passes here, so that tree was the read pump's main
// cost. The output matches DeserializeCDR + sanitizeJSONValue + json.Marshal
// byte for byte (sorted keys, float spelling, escaping, null for non-finite
// floats) and so do the errors; cdr_json_test.go holds it to that.
func deserializeCDRJSON(data []byte, schema *msgSchema) ([]byte, error) {
	r, err := newCDRReader(data)
	if err != nil {
		return nil, err
	}
	schema.jsonOnce.Do(func() { schema.json = newJSONMessage(schema.Fields) })
	w := cdrJSONWriters.Get().(*cdrJSONWriter)
	defer func() {
		// Drop a map's megabyte buffers instead of pooling them: they would stay
		// live between maps, and the heap grows to twice what is live.
		if cap(w.out)+cap(w.scratch) <= maxPooledJSONBytes {
			cdrJSONWriters.Put(w)
		}
	}()
	w.cdrReader = *r
	w.out = w.out[:0]
	err = w.message(schema.json)
	w.data = nil
	if err != nil {
		return nil, err
	}
	// The result outlives this call (last-message cache, subscriber mailboxes).
	return append(make([]byte, 0, len(w.out)), w.out...), nil
}

const maxPooledJSONBytes = 256 << 10

var cdrJSONWriters = sync.Pool{New: func() any { return new(cdrJSONWriter) }}

// jsonMessage is a message's schema prepared for writing: quoted keys, and the
// order encoding/json emits them in.
type jsonMessage struct {
	fields []jsonField
	order  []int // field indexes sorted by name; nil when already sorted
}

type jsonField struct {
	schemaField
	key []byte // `"name":`
	sub *jsonMessage
}

func newJSONMessage(fields []schemaField) *jsonMessage {
	m := &jsonMessage{}
	for i, f := range fields {
		// DeserializeCDR's map keeps the last of two equal names. ROS message
		// definitions cannot contain them, so that case is not reproduced.
		jf := jsonField{schemaField: f, key: append(appendJSONString(nil, f.Name), ':')}
		if len(f.SubFields) > 0 || f.Kind == kindMessage {
			jf.sub = newJSONMessage(f.SubFields)
		}
		m.fields = append(m.fields, jf)
		m.order = append(m.order, i)
	}
	byName := func(a, b int) bool { return fields[m.order[a]].Name < fields[m.order[b]].Name }
	if sort.SliceIsSorted(m.order, byName) {
		m.order = nil
	} else {
		sort.Slice(m.order, byName)
	}
	return m
}

type cdrJSONWriter struct {
	cdrReader
	out     []byte
	ends    []int  // stack: end offset of each field written at the open levels
	scratch []byte // one message's fields while they are put in key order
}

func (w *cdrJSONWriter) message(m *jsonMessage) error {
	w.out = append(w.out, '{')
	start, base := len(w.out), len(w.ends)
	for i := range m.fields {
		f := &m.fields[i]
		w.out = append(w.out, f.key...)
		if err := w.field(f); err != nil {
			w.ends = w.ends[:base]
			return fmt.Errorf("field %s: %w", f.Name, err)
		}
		w.out = append(w.out, ',')
		w.ends = append(w.ends, len(w.out))
	}
	if m.order != nil {
		ends := w.ends[base:]
		w.scratch = append(w.scratch[:0], w.out[start:]...)
		w.out = w.out[:start]
		for _, i := range m.order {
			from := 0
			if i > 0 {
				from = ends[i-1] - start
			}
			w.out = append(w.out, w.scratch[from:ends[i]-start]...)
		}
	}
	w.ends = w.ends[:base]
	w.closeList('}', len(m.fields))
	return nil
}

// closeList turns the comma after the last of n elements into the bracket.
func (w *cdrJSONWriter) closeList(bracket byte, n int) {
	if n > 0 {
		w.out = w.out[:len(w.out)-1]
	}
	w.out = append(w.out, bracket)
}

func (w *cdrJSONWriter) field(f *jsonField) error {
	switch f.Kind {
	case kindPrimitive:
		return w.primitive(f.Primitive)
	case kindString:
		return w.string()
	case kindMessage:
		return w.message(f.sub)
	case kindFixedArray:
		return w.array(f, f.ArrayLen)
	case kindDynArray:
		count, err := w.readArrayLength()
		if err != nil {
			return err
		}
		return w.array(f, count)
	default:
		return fmt.Errorf("unknown field kind %d", f.Kind)
	}
}

func (w *cdrJSONWriter) array(f *jsonField, count int) error {
	w.out = append(w.out, '[')
	switch {
	case f.Primitive == "string":
		for i := 0; i < count; i++ {
			if err := w.string(); err != nil {
				return err
			}
			w.out = append(w.out, ',')
		}
	case isPrimitive(f.Primitive):
		size := primitiveSize(f.Primitive)
		w.align(size)
		// An empty array may leave the reader aligned past the end.
		if count > 0 && count*size > len(w.data)-w.offset {
			return fmt.Errorf("cdr: unexpected end of data")
		}
		if count > 0 && size == 1 && f.Primitive != "bool" {
			w.byteCells(w.data[w.offset:w.offset+count], f.Primitive == "int8" || f.Primitive == "char")
			w.offset += count
			break
		}
		// Elements are packed, so aligning each one again is a no-op.
		for i := 0; i < count; i++ {
			if err := w.primitive(f.Primitive); err != nil {
				return err
			}
			w.out = append(w.out, ',')
		}
	default:
		for i := 0; i < count; i++ {
			if err := w.message(f.sub); err != nil {
				return err
			}
			w.out = append(w.out, ',')
		}
	}
	w.closeList(']', count)
	return nil
}

// Every possible wire byte has one exact JSON integer spelling. Keeping the
// following separator in the table lets the hot loop append a whole token.
var unsignedByteJSON, signedByteJSON = func() ([256]string, [256]string) {
	var unsigned, signed [256]string
	for i := range unsigned {
		unsigned[i] = strconv.Itoa(i) + ","
		signed[i] = strconv.Itoa(int(int8(i))) + ","
	}
	return unsigned, signed
}()

func (w *cdrJSONWriter) byteCells(cells []byte, signed bool) {
	tokens := &unsignedByteJSON
	if signed {
		tokens = &signedByteJSON
	}
	// Maps carry 300k cells. Reserve once instead of growing step by step.
	if need := len(w.out) + len(cells)*len("-128,") + 1; cap(w.out) < need {
		w.out = append(make([]byte, 0, need), w.out...)
	}
	out := w.out
	for _, cell := range cells {
		out = append(out, tokens[cell]...)
	}
	w.out = out
}

func (w *cdrJSONWriter) primitive(typ string) error {
	size := primitiveSize(typ)
	if size == 0 {
		return fmt.Errorf("cdr: unknown primitive %q", typ)
	}
	w.align(size)
	var v uint64
	var err error
	switch size {
	case 1:
		if w.offset >= len(w.data) {
			return fmt.Errorf("cdr: unexpected end of data")
		}
		v = uint64(w.data[w.offset])
		w.offset++
	case 2:
		var u uint16
		u, err = w.readUint16()
		v = uint64(u)
	case 4:
		var u uint32
		u, err = w.readUint32()
		v = uint64(u)
	case 8:
		v, err = w.readUint64()
	}
	if err != nil {
		return err
	}
	switch typ {
	case "bool":
		w.out = strconv.AppendBool(w.out, v != 0)
	case "char", "int8":
		w.out = strconv.AppendInt(w.out, int64(int8(v)), 10)
	case "int16":
		w.out = strconv.AppendInt(w.out, int64(int16(v)), 10)
	case "int32":
		w.out = strconv.AppendInt(w.out, int64(int32(v)), 10)
	case "int64":
		w.out = strconv.AppendInt(w.out, int64(v), 10)
	case "float32":
		w.out = appendJSONFloat(w.out, float64(math.Float32frombits(uint32(v))))
	case "float64":
		w.out = appendJSONFloat(w.out, math.Float64frombits(v))
	default:
		w.out = strconv.AppendUint(w.out, v, 10)
	}
	return nil
}

// appendJSONFloat spells f like encoding/json, and null when JSON has no value.
func appendJSONFloat(dst []byte, f float64) []byte {
	if math.IsNaN(f) || math.IsInf(f, 0) {
		return append(dst, "null"...)
	}
	// Parked and planar robots send mostly zeros.
	if f == 0 && !math.Signbit(f) {
		return append(dst, '0')
	}
	format := byte('f')
	if abs := math.Abs(f); abs != 0 && (abs < 1e-6 || abs >= 1e21) {
		format = 'e'
	}
	dst = strconv.AppendFloat(dst, f, format, -1, 64)
	if n := len(dst); format == 'e' && n >= 4 && dst[n-4] == 'e' && dst[n-3] == '-' && dst[n-2] == '0' {
		dst[n-2] = dst[n-1] // e-09 to e-9
		dst = dst[:n-1]
	}
	return dst
}

func (w *cdrJSONWriter) string() error {
	s, err := w.readStringBytes()
	if err != nil {
		return err
	}
	w.out = appendJSONString(w.out, s)
	return nil
}

// appendJSONString copies plain ASCII and leaves everything that may need
// escaping to encoding/json.
func appendJSONString[S string | []byte](dst []byte, s S) []byte {
	for i := 0; i < len(s); i++ {
		if c := s[i]; c < ' ' || c > '~' || c == '"' || c == '\\' || c == '<' || c == '>' || c == '&' {
			quoted, _ := json.Marshal(string(s)) // a string always marshals
			return append(dst, quoted...)
		}
	}
	dst = append(dst, '"')
	dst = append(dst, s...)
	return append(dst, '"')
}
