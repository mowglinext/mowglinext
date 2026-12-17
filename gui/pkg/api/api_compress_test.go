package api

import (
	"compress/gzip"
	"encoding/json"
	"io"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"

	"github.com/gin-gonic/gin"
	"github.com/stretchr/testify/require"
)

func TestAPIGzipCompressionCompressesLargeJSON(t *testing.T) {
	gin.SetMode(gin.TestMode)
	router := gin.New()
	apiGroup := router.Group("/api")
	apiGroup.Use(apiGzipCompression())

	payload := map[string]any{
		"description": strings.Repeat("mowglinext-schema-entry-", 200),
		"items":       []int{1, 2, 3, 4, 5},
	}
	apiGroup.GET("/large", func(c *gin.Context) {
		c.JSON(http.StatusOK, payload)
	})

	req := httptest.NewRequest(http.MethodGet, "/api/large", nil)
	req.Header.Set("Accept-Encoding", "gzip, br")
	rec := httptest.NewRecorder()
	router.ServeHTTP(rec, req)

	require.Equal(t, http.StatusOK, rec.Code)
	require.Equal(t, "gzip", rec.Header().Get("Content-Encoding"))
	require.Equal(t, "Accept-Encoding", rec.Header().Get("Vary"))
	require.Contains(t, rec.Header().Get("Content-Type"), "application/json")

	gzReader, err := gzip.NewReader(rec.Body)
	require.NoError(t, err)
	decoded, err := io.ReadAll(gzReader)
	require.NoError(t, err)
	require.NoError(t, gzReader.Close())
	require.Less(t, rec.Body.Len(), len(decoded))

	var got map[string]any
	require.NoError(t, json.Unmarshal(decoded, &got))
	require.Equal(t, payload["description"], got["description"])
}

func TestAPIGzipCompressionSkipsSmallNonJSONAndSpecialCases(t *testing.T) {
	gin.SetMode(gin.TestMode)
	router := gin.New()
	apiGroup := router.Group("/api")
	apiGroup.Use(apiGzipCompression())

	apiGroup.GET("/small", func(c *gin.Context) {
		c.JSON(http.StatusOK, gin.H{"ok": true})
	})
	apiGroup.GET("/binary", func(c *gin.Context) {
		c.Data(http.StatusOK, "application/gzip", []byte(strings.Repeat("already-compressed", 200)))
	})
	apiGroup.GET("/sse", func(c *gin.Context) {
		c.Header("Content-Type", "text/event-stream")
		c.String(http.StatusOK, "data: %s\n\n", strings.Repeat("event", 300))
	})
	apiGroup.GET("/not-modified", func(c *gin.Context) {
		c.Header("ETag", `"v1"`)
		c.Status(http.StatusNotModified)
	})

	// Small JSON stays uncompressed.
	req := httptest.NewRequest(http.MethodGet, "/api/small", nil)
	req.Header.Set("Accept-Encoding", "gzip")
	rec := httptest.NewRecorder()
	router.ServeHTTP(rec, req)
	require.Equal(t, http.StatusOK, rec.Code)
	require.Empty(t, rec.Header().Get("Content-Encoding"))
	require.JSONEq(t, `{"ok":true}`, rec.Body.String())

	// Binary/already-compressed payloads stay untouched.
	req = httptest.NewRequest(http.MethodGet, "/api/binary", nil)
	req.Header.Set("Accept-Encoding", "gzip")
	rec = httptest.NewRecorder()
	router.ServeHTTP(rec, req)
	require.Equal(t, http.StatusOK, rec.Code)
	require.Empty(t, rec.Header().Get("Content-Encoding"))
	require.Equal(t, "application/gzip", rec.Header().Get("Content-Type"))

	// SSE streams stay untouched.
	req = httptest.NewRequest(http.MethodGet, "/api/sse", nil)
	req.Header.Set("Accept-Encoding", "gzip")
	req.Header.Set("Accept", "text/event-stream")
	rec = httptest.NewRecorder()
	router.ServeHTTP(rec, req)
	require.Equal(t, http.StatusOK, rec.Code)
	require.Empty(t, rec.Header().Get("Content-Encoding"))

	// 304 Not Modified preserves ETag and empty body.
	req = httptest.NewRequest(http.MethodGet, "/api/not-modified", nil)
	req.Header.Set("Accept-Encoding", "gzip")
	rec = httptest.NewRecorder()
	router.ServeHTTP(rec, req)
	require.Equal(t, http.StatusNotModified, rec.Code)
	require.Equal(t, `"v1"`, rec.Header().Get("ETag"))
	require.Empty(t, rec.Header().Get("Content-Encoding"))
	require.Empty(t, rec.Body.Bytes())
}

func TestAPIGzipCompressionHonorsClientOptOut(t *testing.T) {
	gin.SetMode(gin.TestMode)
	router := gin.New()
	apiGroup := router.Group("/api")
	apiGroup.Use(apiGzipCompression())

	large := strings.Repeat("a", 4096)
	apiGroup.GET("/large", func(c *gin.Context) {
		c.JSON(http.StatusOK, gin.H{"v": large})
	})

	req := httptest.NewRequest(http.MethodGet, "/api/large", nil)
	req.Header.Set("Accept-Encoding", "identity")
	rec := httptest.NewRecorder()
	router.ServeHTTP(rec, req)

	require.Equal(t, http.StatusOK, rec.Code)
	require.Empty(t, rec.Header().Get("Content-Encoding"))
	require.Contains(t, rec.Body.String(), large)
}
