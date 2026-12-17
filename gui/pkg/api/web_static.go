package api

import (
	"math"
	"mime"
	"net/http"
	"os"
	"path/filepath"
	"strconv"
	"strings"

	"github.com/gin-contrib/static"
	"github.com/gin-gonic/gin"
)

const (
	noCacheHTMLControl         = "no-cache, no-store, must-revalidate"
	immutableAssetCacheControl = "public, max-age=31536000, immutable"
)

type precompressedVariant struct {
	encoding string
	suffix   string
}

// Preference order on equal client q-values: brotli first (smaller on the wire),
// falling back to gzip when br is absent or rejected.
var precompressedVariants = []precompressedVariant{
	{encoding: "br", suffix: ".br"},
	{encoding: "gzip", suffix: ".gz"},
}

func registerWebUI(router *gin.Engine, webDir string) {
	router.Use(webAssetDelivery(webDir))
	router.Use(static.Serve("/", static.LocalFile(webDir, false)))
	router.NoRoute(func(c *gin.Context) {
		c.Header("Cache-Control", noCacheHTMLControl)
		c.File(filepath.Join(webDir, "index.html"))
	})
}

func webAssetDelivery(webDir string) gin.HandlerFunc {
	return func(c *gin.Context) {
		requestPath := c.Request.URL.Path
		if requestPath == "/" || requestPath == "/index.html" {
			c.Header("Cache-Control", noCacheHTMLControl)
		}

		if !strings.HasPrefix(requestPath, "/assets/") {
			c.Next()
			return
		}

		c.Header("Cache-Control", immutableAssetCacheControl)
		appendVary(c.Writer.Header(), "Accept-Encoding")

		if (c.Request.Method != http.MethodGet && c.Request.Method != http.MethodHead) ||
			!isCompressibleAsset(requestPath) {
			c.Next()
			return
		}

		encoding, suffix := selectPrecompressedEncoding(
			c.GetHeader("Accept-Encoding"),
			func(candidateSuffix string) bool {
				return hasAssetSidecar(webDir, requestPath, candidateSuffix)
			},
		)
		if encoding == "" {
			c.Next()
			return
		}

		originalPath := c.Request.URL.Path
		c.Request.URL.Path += suffix
		c.Header("Content-Encoding", encoding)
		if contentType := mime.TypeByExtension(filepath.Ext(originalPath)); contentType != "" {
			c.Header("Content-Type", contentType)
		}
		c.Next()
		c.Request.URL.Path = originalPath
	}
}

func hasAssetSidecar(webDir, requestPath, suffix string) bool {
	relativePath := filepath.Clean(strings.TrimPrefix(requestPath, "/"))
	assetsPrefix := "assets" + string(filepath.Separator)
	if !strings.HasPrefix(relativePath, assetsPrefix) {
		return false
	}

	info, err := os.Stat(filepath.Join(webDir, relativePath) + suffix)
	return err == nil && !info.IsDir()
}

func isCompressibleAsset(requestPath string) bool {
	switch strings.ToLower(filepath.Ext(requestPath)) {
	case ".css", ".js", ".json", ".svg", ".wasm":
		return true
	default:
		return false
	}
}

type parsedAcceptEncoding struct {
	explicit map[string]float64
	wildcard *float64
}

func parseAcceptEncoding(header string) parsedAcceptEncoding {
	parsed := parsedAcceptEncoding{
		explicit: make(map[string]float64),
	}
	for _, value := range strings.Split(header, ",") {
		parts := strings.Split(value, ";")
		encoding := strings.ToLower(strings.TrimSpace(parts[0]))
		if encoding == "" {
			continue
		}
		quality := 1.0
		for _, parameter := range parts[1:] {
			name, rawValue, found := strings.Cut(strings.TrimSpace(parameter), "=")
			if !found || !strings.EqualFold(strings.TrimSpace(name), "q") {
				continue
			}
			q, err := strconv.ParseFloat(strings.TrimSpace(rawValue), 64)
			if err != nil || math.IsNaN(q) || q < 0 || q > 1 {
				quality = 0
			} else {
				quality = q
			}
		}

		if encoding == "*" {
			qCopy := quality
			parsed.wildcard = &qCopy
		} else {
			parsed.explicit[encoding] = quality
		}
	}
	return parsed
}

func (p parsedAcceptEncoding) quality(encoding string) float64 {
	if q, ok := p.explicit[encoding]; ok {
		return q
	}
	if p.wildcard != nil {
		return *p.wildcard
	}
	return 0
}

func selectPrecompressedEncoding(header string, hasSidecar func(suffix string) bool) (string, string) {
	accepted := parseAcceptEncoding(header)
	var best precompressedVariant
	bestQuality := 0.0
	for _, variant := range precompressedVariants {
		q := accepted.quality(variant.encoding)
		if q <= bestQuality {
			continue
		}
		if !hasSidecar(variant.suffix) {
			continue
		}
		best = variant
		bestQuality = q
	}
	return best.encoding, best.suffix
}

func acceptsGzip(header string) bool {
	return parseAcceptEncoding(header).quality("gzip") > 0
}

func appendVary(header http.Header, value string) {
	for _, existing := range header.Values("Vary") {
		for _, field := range strings.Split(existing, ",") {
			if strings.EqualFold(strings.TrimSpace(field), value) {
				return
			}
		}
	}
	header.Add("Vary", value)
}
