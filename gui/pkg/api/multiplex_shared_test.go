package api

import (
	"encoding/json"
	"fmt"
	"net/http/httptest"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"github.com/gorilla/websocket"
	"github.com/mowglinext/mowglinext/pkg/types"
	"github.com/stretchr/testify/require"
)

// fanOutProvider delivers like RosProvider.fanOut: one message slice to every
// subscriber of the topic.
type fanOutProvider struct {
	types.IRosProvider
	mu   sync.Mutex
	subs map[string]func([]byte)
}

func (p *fanOutProvider) Subscribe(_ string, id string, _ int, cb func([]byte)) error {
	p.mu.Lock()
	defer p.mu.Unlock()
	p.subs[id] = cb
	return nil
}

func (p *fanOutProvider) UnSubscribe(_ string, id string) {
	p.mu.Lock()
	defer p.mu.Unlock()
	delete(p.subs, id)
}

func (p *fanOutProvider) count() int {
	p.mu.Lock()
	defer p.mu.Unlock()
	return len(p.subs)
}

func (p *fanOutProvider) publish(msg []byte) { p.deliver(msg, false) }

// publishCopies hands every subscriber its own copy, like the diagnostics queue.
func (p *fanOutProvider) publishCopies(msg []byte) { p.deliver(msg, true) }

func (p *fanOutProvider) deliver(msg []byte, copies bool) {
	p.mu.Lock()
	cbs := make([]func([]byte), 0, len(p.subs))
	for _, cb := range p.subs {
		cbs = append(cbs, cb)
	}
	p.mu.Unlock()
	var wg sync.WaitGroup
	for _, cb := range cbs {
		wg.Add(1)
		m := msg
		if copies {
			m = append([]byte(nil), msg...)
		}
		go func() { defer wg.Done(); cb(m) }()
	}
	wg.Wait()
}

// dialShared opens n multiplex clients, half of them negotiating permessage-deflate,
// all subscribed to topic.
func dialShared(t *testing.T, topic string, n int) (*fanOutProvider, []*websocket.Conn) {
	t.Helper()
	p := &fanOutProvider{subs: map[string]func([]byte){}}
	server := httptest.NewServer(setupMowgliNextRouter(p))
	t.Cleanup(server.Close)
	url := "ws" + strings.TrimPrefix(server.URL, "http") + "/api/mowglinext/multiplex"
	conns := make([]*websocket.Conn, n)
	for i := range conns {
		dialer := websocket.Dialer{EnableCompression: i%2 == 1}
		conn, _, err := dialer.Dial(url, nil)
		require.NoError(t, err)
		t.Cleanup(func() { conn.Close() })
		require.NoError(t, conn.WriteJSON(map[string]string{"op": "subscribe", "topic": topic}))
		conns[i] = conn
	}
	require.Eventually(t, func() bool { return p.count() == n }, 2*time.Second, 5*time.Millisecond)
	return p, conns
}

func readBinary(t *testing.T, conn *websocket.Conn) []byte {
	t.Helper()
	require.NoError(t, conn.SetReadDeadline(time.Now().Add(3*time.Second)))
	kind, raw, err := conn.ReadMessage()
	require.NoError(t, err)
	require.Equal(t, websocket.BinaryMessage, kind)
	return raw
}

// Every client, with or without deflate, receives the very same frame bytes, and
// that frame decodes exactly like the original per-client encoder's frame.
func TestMultiplexSharedFrameIsIdenticalForEveryClient(t *testing.T) {
	big := `{"pose":{"x":1.5,"y":-0.0},"pad":"` + strings.Repeat("abc", 3000) + `"}`
	for _, tc := range []struct{ topic, msg string }{
		{"status", `{"emergency":false,"is_charging":true,"mow_enabled":false,"rain_detected":false,"v_battery":27.125}`},
		{"emergency", `{"active_emergency":true,"latched_emergency":true,"reason":"lift"}`},
		{"pose", big}, // above the deflate threshold
		{"path", `{"header":{"frame_id":"map"},"xy":[0.125,-1.5,3.25,4]}`},
	} {
		t.Run(tc.topic, func(t *testing.T) {
			p, conns := dialShared(t, tc.topic, 4)
			msg := []byte(tc.msg)
			want, err := labDevFrame(tc.topic, msg)
			require.NoError(t, err)
			p.publish(msg)
			first := readBinary(t, conns[0])
			labExactValue(t, labDecoded(t, want), labDecoded(t, first))
			for _, conn := range conns[1:] {
				require.Equal(t, first, readBinary(t, conn))
			}
		})
	}
}

// Clients that pick different messages of a stream (throttled topics) each get
// their own message, in order, never a neighbour's.
func TestMultiplexSharedFramesKeepMessagesApart(t *testing.T) {
	p, conns := dialShared(t, "pose", 3)
	p.mu.Lock()
	cbs := make([]func([]byte), 0, len(p.subs))
	for _, cb := range p.subs {
		cbs = append(cbs, cb)
	}
	p.mu.Unlock()
	msgs := make([][]byte, 6)
	for i := range msgs {
		msgs[i] = []byte(fmt.Sprintf(`{"seq":%d}`, i))
	}
	// Subscriber k is handed messages k and k+3, concurrently with the others.
	var wg sync.WaitGroup
	for k, cb := range cbs {
		wg.Add(1)
		go func() {
			defer wg.Done()
			cb(msgs[k])
			cb(msgs[k+3])
		}()
	}
	wg.Wait()
	firsts := map[float64]bool{}
	for _, conn := range conns {
		var got [2]float64
		for i := range got {
			frame := labDecoded(t, readBinary(t, conn)).(map[string]any)
			got[i] = toFloat(frame["data"].(map[string]any)["seq"])
		}
		require.Equal(t, got[0]+3, got[1])
		firsts[got[0]] = true
	}
	require.Equal(t, map[float64]bool{0: true, 1: true, 2: true}, firsts)
}

func toFloat(v any) float64 {
	b, _ := json.Marshal(v)
	var f float64
	_ = json.Unmarshal(b, &f)
	return f
}

// A grid is decoded once for all clients, and each client still gets its own
// delta stream: a full grid, then a patch against what that client holds.
func TestMultiplexSharedGridDecodeKeepsPerClientDeltas(t *testing.T) {
	first := labGrid(20000, "stripes", 1)
	var cells []int
	var doc map[string]json.RawMessage
	require.NoError(t, json.Unmarshal(first, &doc))
	require.NoError(t, json.Unmarshal(doc["data"], &cells))
	cells[123] = 55
	data, err := json.Marshal(cells)
	require.NoError(t, err)
	doc["data"] = data
	second, err := json.Marshal(doc)
	require.NoError(t, err)

	p := &fanOutProvider{subs: map[string]func([]byte){}}
	server := httptest.NewServer(setupMowgliNextRouter(p))
	defer server.Close()
	url := "ws" + strings.TrimPrefix(server.URL, "http") + "/api/mowglinext/multiplex"
	conns := make([]*websocket.Conn, 3)
	for i := range conns {
		conn, _, err := websocket.DefaultDialer.Dial(url, nil)
		require.NoError(t, err)
		defer conn.Close()
		require.NoError(t, conn.WriteJSON(map[string]any{"op": "subscribe", "topic": "mowProgress", "delta": true}))
		conns[i] = conn
	}
	require.Eventually(t, func() bool { return p.count() == len(conns) }, 2*time.Second, 5*time.Millisecond)

	p.publish(first)
	for _, conn := range conns {
		frame := labDecoded(t, readBinary(t, conn)).(map[string]any)
		require.Contains(t, frame, "seq", "first grid is sent in full")
	}
	p.publish(second)
	for _, conn := range conns {
		frame := labDecoded(t, readBinary(t, conn)).(map[string]any)
		patch := frame["patch"].(map[string]any)
		require.Equal(t, []any{int8(123)}, patch["gaps"])
		require.Equal(t, []any{int8(55)}, patch["vals"])
	}
}

func TestSharedMessageCacheBuildsOncePerMessage(t *testing.T) {
	c := newSharedMessageCache[int](2)
	c.acquire("t")
	c.acquire("t")
	var builds int32
	build := func() (int, error) { return int(atomic.AddInt32(&builds, 1)), nil }
	a := []byte("message a")
	va, _ := c.get("t", a, build)
	again, _ := c.get("t", a, build)
	// A private copy (the diagnostics queue) is the same message.
	copied, _ := c.get("t", append([]byte(nil), a...), build)
	other, _ := c.get("t", []byte("message b"), build)
	require.Equal(t, va, again)
	require.Equal(t, va, copied)
	require.NotEqual(t, va, other)
	require.EqualValues(t, 2, builds)
	// The cache is bounded: a third message evicts the oldest.
	_, _ = c.get("t", []byte("message c"), build)
	_, _ = c.get("t", a, build)
	require.EqualValues(t, 4, builds)
	// Topics do not share entries, and empty messages are never shared.
	c.acquire("u")
	c.acquire("u")
	_, _ = c.get("u", a, build)
	_, _ = c.get("t", nil, build)
	_, _ = c.get("t", nil, build)
	require.EqualValues(t, 7, builds)
}

// Entries exist only while two or more connections hold the topic: a single
// connection builds every message itself and leaves nothing cached, and a
// delivery racing the last release is not cached again.
func TestSharedMessageCacheOnlyCachesForSharedTopics(t *testing.T) {
	c := newSharedMessageCache[int](2)
	var builds int32
	build := func() (int, error) { return int(atomic.AddInt32(&builds, 1)), nil }
	msg := []byte("m")
	c.acquire("t")
	_, _ = c.get("t", msg, build)
	_, _ = c.get("t", msg, build)
	require.EqualValues(t, 2, builds, "one connection: nothing to share")
	require.Empty(t, c.entries)
	c.acquire("t")
	_, _ = c.get("t", msg, build)
	_, _ = c.get("t", msg, build)
	require.EqualValues(t, 3, builds, "two connections share the message")
	c.release("t")
	require.Empty(t, c.entries, "back to one connection: entries dropped")
	c.release("t")
	require.Empty(t, c.users)
	_, _ = c.get("t", msg, build)
	require.EqualValues(t, 4, builds)
	require.Empty(t, c.entries)
}

// The route releases what it acquired: unsubscribe, a closed connection, and a
// topic subscribed twice on one connection all leave no entry behind.
func TestMultiplexReleasesSharedEntriesWithTheLastSubscriber(t *testing.T) {
	held := func(topic string) bool {
		sharedFrames.mu.Lock()
		defer sharedFrames.mu.Unlock()
		return sharedFrames.users[topic] > 0 || len(sharedFrames.entries[topic]) > 0
	}
	p, conns := dialShared(t, "status", 2)
	// A repeated subscribe on one connection is ignored, so it acquires nothing.
	require.NoError(t, conns[0].WriteJSON(map[string]string{"op": "subscribe", "topic": "status"}))
	p.publish([]byte(`{"is_charging":true}`))
	for _, conn := range conns {
		readBinary(t, conn)
	}
	require.True(t, held("status"))
	require.NoError(t, conns[0].WriteJSON(map[string]string{"op": "unsubscribe", "topic": "status"}))
	require.Eventually(t, func() bool { return p.count() == 1 }, 2*time.Second, 5*time.Millisecond)
	require.True(t, held("status"), "the other connection still holds it")
	// A topic left with one connection is encoded without the cache.
	p.publish([]byte(`{"is_charging":false}`))
	frame := labDecoded(t, readBinary(t, conns[1])).(map[string]any)
	require.Equal(t, false, frame["data"].(map[string]any)["is_charging"])
	sharedFrames.mu.Lock()
	require.Empty(t, sharedFrames.entries["status"])
	sharedFrames.mu.Unlock()
	require.NoError(t, conns[1].Close())
	require.Eventually(t, func() bool { return !held("status") }, 2*time.Second, 5*time.Millisecond)
}

// Two grid topics decode into their own entries: interleaved messages of one
// topic never evict the other's.
func TestSharedGridDecodeIsPerTopic(t *testing.T) {
	for range 2 { // two connections each
		acquireSharedTopic("mowProgress")
		acquireSharedTopic("lidarMap")
		defer releaseSharedTopic("mowProgress")
		defer releaseSharedTopic("lidarMap")
	}
	mow, lidar := labGrid(20000, "stripes", 1), labGrid(20000, "stripes", 2)
	_, mowParsed, err := decodeGridShared("mowProgress", mow)
	require.NoError(t, err)
	for range 3 {
		_, _, err := decodeGridShared("lidarMap", lidar)
		require.NoError(t, err)
		_, _, err = decodeGridShared("lidarMap", append([]byte(nil), lidar...))
		require.NoError(t, err)
	}
	_, again, err := decodeGridShared("mowProgress", mow)
	require.NoError(t, err)
	require.Same(t, mowParsed, again)
}

// Each diagnostics connection keeps its own limiter over the shared parse: a
// connection that subscribes later still gets every status at once, and each
// stream equals what a limiter of its own makes of the arrays it was handed.
func TestMultiplexSharedDiagnosticsParseKeepsPerClientLimits(t *testing.T) {
	p, early := dialShared(t, "diagnostics", 1)
	first := diagArray(t, 1, "a:0:ok:1", "b:0:ok:1")
	second := diagArray(t, 2, "a:0:ok:2", "b:1:warn:2")
	third := diagArray(t, 3, "a:0:ok:3", "b:1:warn:3")
	p.publishCopies(first)
	require.Equal(t, "1|a=0/1,b=0/1", diagSummary(t, labDiagJSON(t, readBinary(t, early[0]))))

	server := httptest.NewServer(setupMowgliNextRouter(p))
	defer server.Close()
	late, _, err := websocket.DefaultDialer.Dial("ws"+strings.TrimPrefix(server.URL, "http")+"/api/mowglinext/multiplex", nil)
	require.NoError(t, err)
	defer late.Close()
	require.NoError(t, late.WriteJSON(map[string]string{"op": "subscribe", "topic": "diagnostics"}))
	require.Eventually(t, func() bool { return p.count() == 2 }, 2*time.Second, 5*time.Millisecond)

	p.publishCopies(second)
	p.publishCopies(third)
	// early: a is unchanged and held, b changed; then nothing new is due.
	require.Equal(t, "2|b=1/2", diagSummary(t, labDiagJSON(t, readBinary(t, early[0]))))
	// late: the first array it sees is all first reports.
	require.Equal(t, "2|a=0/2,b=1/2", diagSummary(t, labDiagJSON(t, readBinary(t, late))))
	// Both then get the held reports of the third array once each key's own
	// interval ends: for early, a (forwarded first) can come before b.
	require.Equal(t, []string{"a=0/3", "b=1/3"}, heldDiagReports(t, early[0], 2))
	require.Equal(t, []string{"a=0/3", "b=1/3"}, heldDiagReports(t, late, 2))
	// Each connection got its own copy of the arrays sent while both were
	// subscribed, and each of those arrays was parsed once.
	sharedDiagnostics.mu.Lock()
	defer sharedDiagnostics.mu.Unlock()
	require.Len(t, sharedDiagnostics.entries["diagnostics"], 2)
}

// heldDiagReports reads frames until n reports arrived, all stamped 3.
func heldDiagReports(t *testing.T, conn *websocket.Conn, n int) []string {
	t.Helper()
	var reports []string
	for len(reports) < n {
		summary := diagSummary(t, labDiagJSON(t, readBinary(t, conn)))
		stamp, list, _ := strings.Cut(summary, "|")
		require.Equal(t, "3", stamp)
		reports = append(reports, strings.Split(list, ",")...)
	}
	return reports
}

// labDiagJSON turns a diagnostics multiplex frame back into its JSON payload.
func labDiagJSON(t *testing.T, frame []byte) []byte {
	t.Helper()
	data := labDecoded(t, frame).(map[string]any)["data"]
	raw, err := json.Marshal(data)
	require.NoError(t, err)
	return raw
}
