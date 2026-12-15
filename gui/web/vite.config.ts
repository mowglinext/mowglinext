import {defineConfig, type Plugin} from 'vite'
import react from '@vitejs/plugin-react'
import {randomUUID} from 'node:crypto'
import {readdir, readFile, stat, writeFile} from 'node:fs/promises'
import path from 'node:path'
import {promisify} from 'node:util'
import {brotliCompress, constants as zlibConstants} from 'node:zlib'

const brotliCompressAsync = promisify(brotliCompress);
const BROTLI_COMPRESSIBLE_EXTS = new Set(['.css', '.js', '.json', '.svg', '.wasm']);
const BROTLI_MIN_BYTES = 1024;
const BROTLI_CONCURRENCY = 8;

async function walkFiles(dir: string): Promise<string[]> {
    let entries;
    try {
        entries = await readdir(dir, {withFileTypes: true});
    } catch {
        return [];
    }
    const files: string[] = [];
    for (const entry of entries) {
        const fullPath = path.join(dir, entry.name);
        if (entry.isDirectory()) {
            files.push(...await walkFiles(fullPath));
        } else if (entry.isFile()) {
            files.push(fullPath);
        }
    }
    return files;
}

// Emit maximum-quality .br sidecars next to compressible hashed assets during
// `vite build`. Intentionally leaves .gz generation to gui/Dockerfile so the
// Docker build's `gzip -9 -k` step never collides with pre-existing .gz files.
function brotliSidecarsPlugin(): Plugin {
    let assetsRoot = '';
    return {
        name: 'precompress-brotli-sidecars',
        apply: 'build',
        configResolved(resolved) {
            assetsRoot = path.resolve(resolved.root, resolved.build.outDir, resolved.build.assetsDir);
        },
        async closeBundle() {
            const allFiles = await walkFiles(assetsRoot);
            const candidates = allFiles.filter((file) =>
                BROTLI_COMPRESSIBLE_EXTS.has(path.extname(file).toLowerCase()),
            );

            let cursor = 0;
            const workers = Array.from({length: Math.min(BROTLI_CONCURRENCY, candidates.length)}, async () => {
                while (cursor < candidates.length) {
                    const file = candidates[cursor++];
                    const info = await stat(file);
                    if (info.size <= BROTLI_MIN_BYTES) continue;

                    const raw = await readFile(file);
                    const ext = path.extname(file).toLowerCase();
                    const compressed = await brotliCompressAsync(raw, {
                        params: {
                            [zlibConstants.BROTLI_PARAM_QUALITY]: 11,
                            [zlibConstants.BROTLI_PARAM_SIZE_HINT]: raw.length,
                            [zlibConstants.BROTLI_PARAM_MODE]:
                                ext === '.wasm'
                                    ? zlibConstants.BROTLI_MODE_GENERIC
                                    : zlibConstants.BROTLI_MODE_TEXT,
                        },
                    });
                    if (compressed.length < raw.length) {
                        await writeFile(`${file}.br`, compressed);
                    }
                }
            });
            await Promise.all(workers);
        },
    };
}

const API_TARGET = process.env.MOWGLI_API_TARGET || 'http://localhost:4006';
const targetUrl = new URL(API_TARGET);
const targetOrigin = `${targetUrl.protocol}//${targetUrl.host}`;

// The web build has its own identity: a web-only patch need not rebuild Go.
// Embed the same ID in the client and its served manifest, including rebuilds
// from the same source revision with different assets/configuration.
const webBuild = {id: randomUUID(), revision: process.env.VITE_BUILD_REVISION || '',
    version: process.env.VITE_BUILD_VERSION || '', built_at: process.env.VITE_BUILD_TIME || ''};

// https://vitejs.dev/config/
export default defineConfig({
    define: {'import.meta.env.VITE_WEB_BUILD_ID': JSON.stringify(webBuild.id)},
    plugins: [
        react(),
        {
            name: 'served-web-build',
            generateBundle() {
                this.emitFile({type: 'asset', fileName: 'web-build.json', source: JSON.stringify(webBuild)});
            },
            configureServer(server) {
                server.middlewares.use('/web-build.json', (_request, response) => {
                    response.setHeader('Content-Type', 'application/json');
                    response.setHeader('Cache-Control', 'no-store');
                    response.end(JSON.stringify(webBuild));
                });
            },
        },
        brotliSidecarsPlugin(),
    ],
    server: {
        host: '0.0.0.0',
        proxy: {
            '/api': {
                target: API_TARGET,
                ws: true,
                changeOrigin: true,
                // Robot's Go backend gates WebSocket upgrades on the Origin
                // header. Rewrite it so cross-origin dev (frontend on :5173,
                // backend on the robot) passes the check.
                headers: {
                    Origin: targetOrigin,
                },
                configure: (proxy) => {
                    proxy.on('proxyReqWs', (proxyReq: { setHeader?: (k: string, v: string) => void; }) => {
                        proxyReq.setHeader?.('Origin', targetOrigin);
                        proxyReq.setHeader?.('Host', targetUrl.host);
                    });
                },
            }
        }
    }
})
