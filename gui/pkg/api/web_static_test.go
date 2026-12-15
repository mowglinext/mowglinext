package api

import (
	"bytes"
	"compress/gzip"
	"io"
	"net/http"
	"net/http/httptest"
	"os"
	"path/filepath"
	"strings"
	"testing"

	"github.com/gin-contrib/static"
	"github.com/gin-gonic/gin"
	"github.com/stretchr/testify/require"
)

const testAssetPath = "/assets/index-ABC123.js"

// Deterministic brotli-sidecar payload bytes used in unit tests (Go stdlib has
// no brotli encoder; serving tests verify exact byte pass-through and headers).
var testBrotliPayload = []byte("\x1b\x2f\x00\xf8\x65\x2a\x72\xb0mowglinext-br-fixture")

func writeWebFixture(tb testing.TB) (string, []byte) {
	tb.Helper()
	webDir := tb.TempDir()
	require.NoError(tb, os.MkdirAll(filepath.Join(webDir, "assets"), 0o755))
	require.NoError(tb, os.WriteFile(filepath.Join(webDir, "index.html"), []byte("<html>shell</html>"), 0o644))

	// Mix repeated JavaScript-like content with deterministic high-entropy text.
	// This keeps the fixture large while avoiding an unrealistically tiny gzip.
	raw := bytes.Repeat([]byte("const mowerStatus = updateTelemetry(frame);\n"), 7_000)
	noise := make([]byte, 132_000)
	const alphabet = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!@#$%^&*()[]{}"
	seed := uint32(0x9e3779b9)
	for i := range noise {
		seed ^= seed << 13
		seed ^= seed >> 17
		seed ^= seed << 5
		noise[i] = alphabet[int(seed)%len(alphabet)]
	}
	raw = append(raw, noise...)
	require.NoError(tb, os.WriteFile(filepath.Join(webDir, testAssetPath), raw, 0o644))

	compressedFile, err := os.Create(filepath.Join(webDir, testAssetPath+".gz"))
	require.NoError(tb, err)
	gzipWriter, err := gzip.NewWriterLevel(compressedFile, gzip.BestCompression)
	require.NoError(tb, err)
	_, err = gzipWriter.Write(raw)
	require.NoError(tb, err)
	require.NoError(tb, gzipWriter.Close())
	require.NoError(tb, compressedFile.Close())

	require.NoError(tb, os.WriteFile(filepath.Join(webDir, testAssetPath+".br"), testBrotliPayload, 0o644))
	return webDir, raw
}

func newBaselineStaticRouter(webDir string) *gin.Engine {
	router := gin.New()
	router.Use(static.Serve("/", static.LocalFile(webDir, false)))
	router.NoRoute(func(c *gin.Context) {
		c.File(filepath.Join(webDir, "index.html"))
	})
	return router
}

func performRequest(router http.Handler, path, acceptEncoding string) *httptest.ResponseRecorder {
	return performRequestWithMethod(router, http.MethodGet, path, acceptEncoding)
}

func performRequestWithMethod(router http.Handler, method, path, acceptEncoding string) *httptest.ResponseRecorder {
	request := httptest.NewRequest(method, path, nil)
	if acceptEncoding != "" {
		request.Header.Set("Accept-Encoding", acceptEncoding)
	}
	response := httptest.NewRecorder()
	router.ServeHTTP(response, request)
	return response
}

func TestRegisterWebUIPrefersBrotliOverGzipWhenBothExist(t *testing.T) {
	gin.SetMode(gin.TestMode)
	webDir, _ := writeWebFixture(t)
	router := gin.New()
	registerWebUI(router, webDir)

	response := performRequest(router, testAssetPath, "gzip, deflate, br")
	require.Equal(t, http.StatusOK, response.Code)
	require.Equal(t, "br", response.Header().Get("Content-Encoding"))
	require.Equal(t, "Accept-Encoding", response.Header().Get("Vary"))
	require.Equal(t, immutableAssetCacheControl, response.Header().Get("Cache-Control"))
	require.Contains(t, response.Header().Get("Content-Type"), "javascript")
	require.Equal(t, testBrotliPayload, response.Body.Bytes())
}

func TestRegisterWebUISupportsHeadForBrotliAssets(t *testing.T) {
	gin.SetMode(gin.TestMode)
	webDir, _ := writeWebFixture(t)
	router := gin.New()
	registerWebUI(router, webDir)

	response := performRequestWithMethod(router, http.MethodHead, testAssetPath, "br, gzip")
	require.Equal(t, http.StatusOK, response.Code)
	require.Equal(t, "br", response.Header().Get("Content-Encoding"))
	require.Equal(t, "Accept-Encoding", response.Header().Get("Vary"))
	require.Equal(t, immutableAssetCacheControl, response.Header().Get("Cache-Control"))
	require.Contains(t, response.Header().Get("Content-Type"), "javascript")
	require.Empty(t, response.Body.Bytes())
}

func TestRegisterWebUIFallsBackToGzipWhenBrotliSidecarIsMissing(t *testing.T) {
	gin.SetMode(gin.TestMode)
	webDir, raw := writeWebFixture(t)
	require.NoError(t, os.Remove(filepath.Join(webDir, testAssetPath+".br")))
	router := gin.New()
	registerWebUI(router, webDir)

	response := performRequest(router, testAssetPath, "br, gzip")
	require.Equal(t, http.StatusOK, response.Code)
	require.Equal(t, "gzip", response.Header().Get("Content-Encoding"))
	require.Equal(t, "Accept-Encoding", response.Header().Get("Vary"))
	require.Equal(t, immutableAssetCacheControl, response.Header().Get("Cache-Control"))
	require.Contains(t, response.Header().Get("Content-Type"), "javascript")

	reader, err := gzip.NewReader(response.Body)
	require.NoError(t, err)
	decoded, err := io.ReadAll(reader)
	require.NoError(t, err)
	require.NoError(t, reader.Close())
	require.Equal(t, raw, decoded)
}

func TestRegisterWebUIRespectsQualityValues(t *testing.T) {
	gin.SetMode(gin.TestMode)
	webDir, raw := writeWebFixture(t)
	router := gin.New()
	registerWebUI(router, webDir)

	// Client explicitly prefers gzip over br.
	response := performRequest(router, testAssetPath, "br;q=0.5, gzip;q=1.0")
	require.Equal(t, http.StatusOK, response.Code)
	require.Equal(t, "gzip", response.Header().Get("Content-Encoding"))
	reader, err := gzip.NewReader(response.Body)
	require.NoError(t, err)
	decoded, err := io.ReadAll(reader)
	require.NoError(t, err)
	require.NoError(t, reader.Close())
	require.Equal(t, raw, decoded)

	// Client rejects br explicitly while allowing wildcard -> falls back to gzip.
	response = performRequest(router, testAssetPath, "*;q=1, br;q=0")
	require.Equal(t, http.StatusOK, response.Code)
	require.Equal(t, "gzip", response.Header().Get("Content-Encoding"))
}

func TestRegisterWebUIDoesNotServeGzipToBrotliOnlyClientWhenBrotliMissing(t *testing.T) {
	gin.SetMode(gin.TestMode)
	webDir, raw := writeWebFixture(t)
	require.NoError(t, os.Remove(filepath.Join(webDir, testAssetPath+".br")))
	router := gin.New()
	registerWebUI(router, webDir)

	response := performRequest(router, testAssetPath, "br")
	require.Equal(t, http.StatusOK, response.Code)
	require.Empty(t, response.Header().Get("Content-Encoding"))
	require.Equal(t, "Accept-Encoding", response.Header().Get("Vary"))
	require.Equal(t, immutableAssetCacheControl, response.Header().Get("Cache-Control"))
	require.Equal(t, raw, response.Body.Bytes())
}

func TestRegisterWebUIFallsBackWhenEncodingsAreRejected(t *testing.T) {
	gin.SetMode(gin.TestMode)
	webDir, raw := writeWebFixture(t)
	router := gin.New()
	registerWebUI(router, webDir)

	response := performRequest(router, testAssetPath, "br;q=0, gzip;q=0, identity")
	require.Equal(t, http.StatusOK, response.Code)
	require.Empty(t, response.Header().Get("Content-Encoding"))
	require.Equal(t, immutableAssetCacheControl, response.Header().Get("Cache-Control"))
	require.Equal(t, raw, response.Body.Bytes())
}

func TestRegisterWebUIFallsBackWhenAllSidecarsAreMissing(t *testing.T) {
	gin.SetMode(gin.TestMode)
	webDir, raw := writeWebFixture(t)
	require.NoError(t, os.Remove(filepath.Join(webDir, testAssetPath+".br")))
	require.NoError(t, os.Remove(filepath.Join(webDir, testAssetPath+".gz")))
	router := gin.New()
	registerWebUI(router, webDir)

	response := performRequest(router, testAssetPath, "br, gzip")
	require.Equal(t, http.StatusOK, response.Code)
	require.Empty(t, response.Header().Get("Content-Encoding"))
	require.Equal(t, immutableAssetCacheControl, response.Header().Get("Cache-Control"))
	require.Equal(t, raw, response.Body.Bytes())
}

func TestRegisterWebUIDoesNotCacheHTMLShell(t *testing.T) {
	gin.SetMode(gin.TestMode)
	webDir, _ := writeWebFixture(t)
	router := gin.New()
	registerWebUI(router, webDir)

	for _, test := range []struct {
		path       string
		statusCode int
		body       string
	}{
		{path: "/", statusCode: http.StatusOK, body: "<html>shell</html>"},
		{path: "/index.html", statusCode: http.StatusMovedPermanently},
		{path: "/settings", statusCode: http.StatusOK, body: "<html>shell</html>"},
	} {
		response := performRequest(router, test.path, "br, gzip")
		require.Equal(t, test.statusCode, response.Code, test.path)
		require.Equal(t, noCacheHTMLControl, response.Header().Get("Cache-Control"), test.path)
		require.Empty(t, response.Header().Get("Content-Encoding"), test.path)
		require.Equal(t, test.body, response.Body.String(), test.path)
	}
}

func BenchmarkStaticAssetDelivery(b *testing.B) {
	gin.SetMode(gin.TestMode)
	webDir, _ := writeWebFixture(b)

	benchmarks := []struct {
		name           string
		router         http.Handler
		acceptEncoding string
	}{
		{name: "baseline_raw", router: newBaselineStaticRouter(webDir)},
		{name: "precompressed_gzip", router: func() http.Handler {
			router := gin.New()
			registerWebUI(router, webDir)
			return router
		}(), acceptEncoding: "gzip"},
		{name: "precompressed_brotli", router: func() http.Handler {
			router := gin.New()
			registerWebUI(router, webDir)
			return router
		}(), acceptEncoding: "br, gzip"},
	}

	for _, benchmark := range benchmarks {
		b.Run(benchmark.name, func(b *testing.B) {
			request := httptest.NewRequest(http.MethodGet, testAssetPath, nil)
			request.Header.Set("Accept-Encoding", benchmark.acceptEncoding)
			var wireBytes int
			b.ReportAllocs()
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				response := httptest.NewRecorder()
				benchmark.router.ServeHTTP(response, request)
				require.Equal(b, http.StatusOK, response.Code)
				wireBytes = response.Body.Len()
			}
			b.ReportMetric(float64(wireBytes), "wire-B/op")
		})
	}
}

func TestAcceptsGzip(t *testing.T) {
	for _, test := range []struct {
		header string
		want   bool
	}{
		{header: "gzip", want: true},
		{header: "br, gzip", want: true},
		{header: "gzip;q=0.5", want: true},
		{header: "gzip;q=0", want: false},
		{header: "*;q=0.5", want: true},
		{header: "*;q=1, gzip;q=0", want: false},
		{header: "gzip;q=bogus", want: false},
		{header: "gzip;q=-0.5", want: false},
		{header: "gzip;q=1.5", want: false},
		{header: "br", want: false},
		{header: "", want: false},
	} {
		t.Run(strings.ReplaceAll(test.header, ";", "_"), func(t *testing.T) {
			require.Equal(t, test.want, acceptsGzip(test.header))
		})
	}
}

func TestSelectPrecompressedEncoding(t *testing.T) {
	both := func(string) bool { return true }
	onlyGzip := func(s string) bool { return s == ".gz" }
	onlyBr := func(s string) bool { return s == ".br" }
	none := func(string) bool { return false }

	for _, test := range []struct {
		name     string
		header   string
		has      func(string) bool
		wantEnc  string
		wantSuff string
	}{
		{name: "modern browser prefers br", header: "gzip, deflate, br, zstd", has: both, wantEnc: "br", wantSuff: ".br"},
		{name: "falls back to gzip if no br sidecar", header: "gzip, deflate, br", has: onlyGzip, wantEnc: "gzip", wantSuff: ".gz"},
		{name: "br-only client gets identity if no br sidecar", header: "br", has: onlyGzip, wantEnc: "", wantSuff: ""},
		{name: "gzip-only client gets identity if only br sidecar", header: "gzip", has: onlyBr, wantEnc: "", wantSuff: ""},
		{name: "explicit higher gzip q wins", header: "br;q=0.5, gzip;q=0.9", has: both, wantEnc: "gzip", wantSuff: ".gz"},
		{name: "wildcard prefers br", header: "*", has: both, wantEnc: "br", wantSuff: ".br"},
		{name: "wildcard with br rejected uses gzip", header: "*;q=1, br;q=0", has: both, wantEnc: "gzip", wantSuff: ".gz"},
		{name: "no sidecars yields identity", header: "br, gzip", has: none, wantEnc: "", wantSuff: ""},
	} {
		t.Run(test.name, func(t *testing.T) {
			enc, suff := selectPrecompressedEncoding(test.header, test.has)
			require.Equal(t, test.wantEnc, enc)
			require.Equal(t, test.wantSuff, suff)
		})
	}
}
