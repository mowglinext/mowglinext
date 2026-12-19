package api

import (
	"bytes"
	"sync"

	"github.com/gorilla/websocket"
)

// Every multiplex connection subscribed to a topic is handed the same upstream
// messages, and what the route does with a message before any per-connection
// state is involved (JSON decode, MessagePack encode, permessage-deflate, grid
// decode, diagnostics parse) depends on its bytes alone. The caches below let
// the first connection that delivers a message do that work and every other
// connection reuse the result: an extra browser tab then costs a socket write,
// not a re-encode.
//
// A message is recognised by its content. RosProvider.fanOut hands most topics
// the same slice, which is matched by address without reading it (a delivered
// message is never modified, and an entry keeps its slice alive); diagnostics
// arrive as a private copy per subscriber (the lossless queue) and are matched
// by comparing bytes.
//
// Only work that is the same for every client is shared. Per-client state stays
// per client: grid patches and full-grid sequence numbers (gridDelta), and the
// per-status diagnostics limiter, whose frames are built per client and so
// never pass through sharedFrames.
//
// Entries live only while at least two multiplex connections are subscribed to
// their topic, the only case where anything is shared: the route acquires a
// topic before it subscribes and releases it after it unsubscribes. A single
// connection works as if there were no cache and holds no extra memory.

type sharedMessage[T any] struct {
	msg  []byte
	once sync.Once
	val  T
	err  error
}

// sharedMessageCache keeps the last depth messages per topic. Throttled topics
// let clients pick different messages of a fast stream (pose: 100 ms out of
// 20 Hz), and each client's delivery goroutine runs on its own, so a message can
// still be delivered just after the next one arrived: a few recent messages are
// kept, not one.
type sharedMessageCache[T any] struct {
	depth   int
	mu      sync.Mutex
	entries map[string][]*sharedMessage[T]
	users   map[string]int
}

func newSharedMessageCache[T any](depth int) *sharedMessageCache[T] {
	return &sharedMessageCache[T]{
		depth:   depth,
		entries: map[string][]*sharedMessage[T]{},
		users:   map[string]int{},
	}
}

func sameMessage(a, b []byte) bool {
	if len(a) != len(b) || len(a) == 0 {
		return false
	}
	return &a[0] == &b[0] || bytes.Equal(a, b)
}

func (c *sharedMessageCache[T]) acquire(topic string) {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.users[topic]++
}

func (c *sharedMessageCache[T]) release(topic string) {
	c.mu.Lock()
	defer c.mu.Unlock()
	if c.users[topic] > 1 {
		c.users[topic]--
	} else {
		delete(c.users, topic)
	}
	if c.users[topic] < 2 {
		delete(c.entries, topic)
	}
}

// shared reports whether two or more connections hold topic, i.e. whether a
// result built now can be reused.
func (c *sharedMessageCache[T]) shared(topic string) bool {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.users[topic] >= 2
}

// get returns build's result for msg, running build once per message however
// many connections ask. A message nobody else can reuse (an empty one, or one
// of a topic with fewer than two connections) is built without being cached.
func (c *sharedMessageCache[T]) get(topic string, msg []byte, build func() (T, error)) (T, error) {
	if len(msg) == 0 {
		return build()
	}
	c.mu.Lock()
	if c.users[topic] < 2 {
		c.mu.Unlock()
		return build()
	}
	ring := c.entries[topic]
	var entry *sharedMessage[T]
	for _, e := range ring {
		if sameMessage(e.msg, msg) {
			entry = e
			break
		}
	}
	if entry == nil {
		entry = &sharedMessage[T]{msg: msg}
		if len(ring) >= c.depth {
			ring = append([]*sharedMessage[T](nil), ring[len(ring)-c.depth+1:]...)
		}
		c.entries[topic] = append(ring, entry)
	}
	c.mu.Unlock()
	entry.once.Do(func() { entry.val, entry.err = build() })
	return entry.val, entry.err
}

// sharedFrame is one encoded multiplex frame, ready for any connection: the
// PreparedMessage deflates once per compression setting, not once per client.
type sharedFrame struct {
	msg  *websocket.PreparedMessage
	size int
}

type decodedGrid struct {
	wire   gridWire
	parsed *parsedGrid
}

var (
	sharedFrames = newSharedMessageCache[sharedFrame](2)
	sharedGrids  = newSharedMessageCache[decodedGrid](2)
	// Several producers publish diagnostics and each connection drains its own
	// queue, so connections can be a few arrays apart.
	sharedDiagnostics = newSharedMessageCache[*diagnosticArray](8)
)

// acquireSharedTopic and releaseSharedTopic bracket one connection's
// subscription to topic.
func acquireSharedTopic(topic string) {
	sharedFrames.acquire(topic)
	sharedGrids.acquire(topic)
	sharedDiagnostics.acquire(topic)
}

func releaseSharedTopic(topic string) {
	sharedFrames.release(topic)
	sharedGrids.release(topic)
	sharedDiagnostics.release(topic)
}

// sharedMultiplexFrame encodes data for topic once per upstream message.
func sharedMultiplexFrame(topic string, data []byte) (sharedFrame, error) {
	return sharedFrames.get(topic, data, func() (sharedFrame, error) {
		payload, err := encodeMultiplexFrame(topic, data, nil)
		if err != nil {
			return sharedFrame{}, err
		}
		pm, err := websocket.NewPreparedMessage(websocket.BinaryMessage, payload)
		if err != nil {
			return sharedFrame{}, err
		}
		return sharedFrame{msg: pm, size: len(payload)}, nil
	})
}

// decodeGridShared decodes a grid once per upstream message. The result is
// read-only: gridDelta keeps its cells as the previous grid and only reads them.
func decodeGridShared(topic string, raw []byte) (gridWire, *parsedGrid, error) {
	g, err := sharedGrids.get(topic, raw, func() (decodedGrid, error) {
		w, parsed, err := decodeGrid(raw)
		return decodedGrid{wire: w, parsed: parsed}, err
	})
	return g.wire, g.parsed, err
}

// parseDiagnosticArrayShared parses a DiagnosticArray once per upstream
// message; nil when msg is not one. The result is read-only.
func parseDiagnosticArrayShared(msg []byte) *diagnosticArray {
	arr, _ := sharedDiagnostics.get("diagnostics", msg, func() (*diagnosticArray, error) {
		return parseDiagnosticArray(msg), nil
	})
	return arr
}
