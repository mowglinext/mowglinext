package api

import (
	"bytes"
	"compress/gzip"
	"io"
	"net/http"
	"strconv"
	"strings"
	"sync"

	"github.com/gin-gonic/gin"
)

const apiGzipMinBytes = 1024

var apiGzipWriterPool = sync.Pool{
	New: func() any {
		return gzip.NewWriter(io.Discard)
	},
}

// apiGzipCompression compresses large JSON API responses with gzip when the
// client accepts it. WebSocket upgrades, SSE streams, binary downloads, small
// responses (< 1 KiB), and 204/304 responses pass through untouched.
func apiGzipCompression() gin.HandlerFunc {
	return func(c *gin.Context) {
		if c.Request.Method == http.MethodHead ||
			c.GetHeader("Upgrade") != "" ||
			strings.Contains(strings.ToLower(c.GetHeader("Accept")), "text/event-stream") ||
			!acceptsGzip(c.GetHeader("Accept-Encoding")) {
			c.Next()
			return
		}

		origWriter := c.Writer
		buffered := &jsonGzipResponseWriter{
			ResponseWriter: origWriter,
			status:         http.StatusOK,
		}
		c.Writer = buffered
		defer func() {
			buffered.finish()
			c.Writer = origWriter
		}()
		c.Next()
	}
}

type jsonGzipResponseWriter struct {
	gin.ResponseWriter
	status      int
	wroteHeader bool
	decided     bool
	buffering   bool
	buf         bytes.Buffer
}

func (w *jsonGzipResponseWriter) WriteHeader(code int) {
	if w.decided {
		return
	}
	w.status = code
	w.wroteHeader = true
}

func (w *jsonGzipResponseWriter) WriteHeaderNow() {
	if !w.decided {
		w.wroteHeader = true
		w.decide()
		if !w.buffering {
			w.ResponseWriter.WriteHeader(w.status)
			w.ResponseWriter.WriteHeaderNow()
		}
	}
}

func (w *jsonGzipResponseWriter) Write(data []byte) (int, error) {
	if !w.decided {
		w.wroteHeader = true
		w.decide()
		if !w.buffering {
			w.ResponseWriter.WriteHeader(w.status)
		}
	}
	if !w.buffering {
		return w.ResponseWriter.Write(data)
	}
	return w.buf.Write(data)
}

func (w *jsonGzipResponseWriter) WriteString(s string) (int, error) {
	return w.Write([]byte(s))
}

// Flush is a streaming escape hatch only when it is the first thing a handler
// does: it switches the response to pass-through. Once a body is being
// buffered for compression, Flush has nothing to send until the handler ends,
// so a route that streams application/json must flush before its first Write.
func (w *jsonGzipResponseWriter) Flush() {
	if !w.decided {
		w.decided = true
		w.buffering = false
		if w.wroteHeader {
			w.ResponseWriter.WriteHeader(w.status)
		}
	}
	if !w.buffering {
		w.ResponseWriter.Flush()
	}
}

func (w *jsonGzipResponseWriter) Status() int {
	return w.status
}

func (w *jsonGzipResponseWriter) Size() int {
	if w.buffering {
		return w.buf.Len()
	}
	return w.ResponseWriter.Size()
}

func (w *jsonGzipResponseWriter) Written() bool {
	if w.buffering {
		return w.wroteHeader
	}
	return w.ResponseWriter.Written()
}

func (w *jsonGzipResponseWriter) decide() {
	if w.decided {
		return
	}
	w.decided = true

	if (w.status >= 100 && w.status < 200) || w.status == http.StatusNoContent || w.status == http.StatusNotModified {
		w.buffering = false
		return
	}
	headers := w.ResponseWriter.Header()
	if headers.Get("Content-Encoding") != "" {
		w.buffering = false
		return
	}
	contentType := strings.ToLower(headers.Get("Content-Type"))
	if !strings.HasPrefix(contentType, "application/json") {
		w.buffering = false
		return
	}
	w.buffering = true
}

func (w *jsonGzipResponseWriter) finish() {
	if !w.decided {
		if w.wroteHeader {
			w.ResponseWriter.WriteHeader(w.status)
		}
		return
	}
	if !w.buffering {
		return
	}
	raw := w.buf.Bytes()
	headers := w.ResponseWriter.Header()
	appendVary(headers, "Accept-Encoding")

	if len(raw) >= apiGzipMinBytes {
		var compressed bytes.Buffer
		gz := apiGzipWriterPool.Get().(*gzip.Writer)
		gz.Reset(&compressed)
		_, writeErr := gz.Write(raw)
		closeErr := gz.Close()
		apiGzipWriterPool.Put(gz)

		if writeErr == nil && closeErr == nil && compressed.Len() < len(raw) {
			headers.Set("Content-Encoding", "gzip")
			headers.Set("Content-Length", strconv.Itoa(compressed.Len()))
			w.ResponseWriter.WriteHeader(w.status)
			_, _ = w.ResponseWriter.Write(compressed.Bytes())
			return
		}
	}

	headers.Del("Content-Encoding")
	if len(raw) > 0 {
		headers.Set("Content-Length", strconv.Itoa(len(raw)))
	}
	w.ResponseWriter.WriteHeader(w.status)
	if len(raw) > 0 {
		_, _ = w.ResponseWriter.Write(raw)
	}
}
