#!/usr/bin/env node
/**
 * Zero-backend static HTTP server with COOP/COEP headers for 100% serverless
 * in-browser Gazebo (`demo/serverless_gazebo.html` + Bevy WebGPU + MuJoCo Wasm).
 *
 * Uses only Node.js built-ins (no native gz-sim, no Zenoh, no ws_bridge).
 *
 * Usage:
 *   node scripts/serve_serverless.mjs [--port 8080] [--host 127.0.0.1] \
 *     [--site-dir <netlify-site>] [--no-resolve-api] \
 *     [--pkg-dir <bevy_renderer/pkg>] [--filament-pkg-dir <filament_renderer/wasm_dist>] \
 *     [--wasm-sim-dir <wasm_build/dist>] [--worlds-dir <wasm_build/worlds>] \
 *     [--asset-root <dir>]...
 */

import http from "node:http";
import fs from "node:fs";
import path from "node:path";
import os from "node:os";
import { Readable } from "node:stream";
import { fileURLToPath } from "node:url";

const FUEL_UPSTREAM_ORIGIN = "https://fuel.gazebosim.org";
const FUEL_MAX_REDIRECTS = 2;

function hasUnsafeFuelPathChars(raw) {
  if (!raw || raw.includes("\0") || raw.includes("\\")) {
    return true;
  }
  if (/(^|\/)(?:\.\.|%2e%2e)(\/|$)/i.test(raw)) {
    return true;
  }
  try {
    const decoded = decodeURIComponent(raw);
    if (decoded.includes("\0") || decoded.includes("\\")) {
      return true;
    }
    if (/(^|\/)\.\.(\/|$)/.test(decoded)) {
      return true;
    }
  } catch {
    return true;
  }
  return false;
}

function resolveFuelProxyUpstream(reqPathname) {
  const prefix = "/api/fuel/";
  if (!reqPathname.startsWith(prefix)) {
    return { ok: false, status: 403, message: "Forbidden: invalid Fuel proxy path." };
  }
  const rawSubpath = reqPathname.slice(prefix.length);
  if (!rawSubpath || rawSubpath.startsWith("/") || hasUnsafeFuelPathChars(rawSubpath)) {
    return { ok: false, status: 403, message: "Forbidden: unsafe or empty Fuel path." };
  }

  let apiPath = null;
  if (rawSubpath.startsWith("1.0/")) {
    apiPath = `/${rawSubpath}`;
  } else {
    const hostMatch = rawSubpath.match(
      /^(?:https?:\/\/)?(fuel\.gazebosim\.org|fuel\.ignitionrobotics\.org)\/(1\.0\/.+)$/i,
    );
    if (hostMatch && hostMatch[2]) {
      apiPath = `/${hostMatch[2]}`;
    }
  }

  if (!apiPath) {
    return {
      ok: false,
      status: 403,
      message: "Forbidden: only https://fuel.gazebosim.org/1.0/ resources are permitted.",
    };
  }
  if (apiPath.startsWith("//") || /^[a-z][a-z0-9+.-]*:/i.test(apiPath.slice(1))) {
    return { ok: false, status: 403, message: "Forbidden: disallowed scheme in Fuel path." };
  }

  let upstream;
  try {
    upstream = new URL(apiPath, FUEL_UPSTREAM_ORIGIN);
  } catch {
    return { ok: false, status: 403, message: "Forbidden: malformed Fuel URL." };
  }

  if (
    upstream.origin !== FUEL_UPSTREAM_ORIGIN ||
    !upstream.pathname.startsWith("/1.0/") ||
    hasUnsafeFuelPathChars(upstream.pathname)
  ) {
    return { ok: false, status: 403, message: "Forbidden: upstream host or path outside allowlist." };
  }

  const segments = upstream.pathname.split("/").filter((s) => s.length > 0);
  if (
    segments.length < 4 ||
    segments[0] !== "1.0" ||
    (segments[2] !== "models" && segments[2] !== "worlds")
  ) {
    return {
      ok: false,
      status: 403,
      message: "Forbidden: Fuel path must target /1.0/<owner>/<models|worlds>/<name>.",
    };
  }

  return { ok: true, upstreamUrl: upstream.toString() };
}

async function handleFuelProxyRequest(req, res, rawUrl, pathname) {
  if (req.method !== "GET") {
    res.writeHead(405, {
      Allow: "GET, OPTIONS",
      "Content-Type": "text/plain; charset=utf-8",
      "Cache-Control": "no-store",
    });
    res.end("Method Not Allowed");
    return;
  }

  const rawPath = rawUrl.split("?")[0].split("#")[0];
  if (hasUnsafeFuelPathChars(rawPath)) {
    res.writeHead(403, {
      "Content-Type": "text/plain; charset=utf-8",
      "Cache-Control": "no-store",
    });
    res.end("Forbidden: path traversal is not allowed.");
    return;
  }

  const resolved = resolveFuelProxyUpstream(pathname);
  if (!resolved.ok) {
    res.writeHead(resolved.status, {
      "Content-Type": "text/plain; charset=utf-8",
      "Cache-Control": "no-store",
    });
    res.end(resolved.message);
    return;
  }

  let currentUrl = resolved.upstreamUrl;
  let upstreamResp = null;
  try {
    for (let hop = 0; hop <= FUEL_MAX_REDIRECTS; hop++) {
      const resp = await fetch(currentUrl, {
        method: "GET",
        redirect: "manual",
        headers: {
          Accept: "*/*",
          "User-Agent": "gzweb-serverless-fuel-proxy/1.0",
        },
      });
      if (
        resp.status === 301 ||
        resp.status === 302 ||
        resp.status === 303 ||
        resp.status === 307 ||
        resp.status === 308
      ) {
        const loc = resp.headers.get("location");
        if (!loc || hop === FUEL_MAX_REDIRECTS) {
          upstreamResp = resp;
          break;
        }
        const next = new URL(loc, FUEL_UPSTREAM_ORIGIN);
        if (
          next.origin !== FUEL_UPSTREAM_ORIGIN ||
          !next.pathname.startsWith("/1.0/")
        ) {
          res.writeHead(403, {
            "Content-Type": "text/plain; charset=utf-8",
            "Cache-Control": "no-store",
          });
          res.end("Forbidden: disallowed upstream redirect.");
          return;
        }
        currentUrl = next.toString();
        continue;
      }
      upstreamResp = resp;
      break;
    }
  } catch (err) {
    res.writeHead(502, {
      "Content-Type": "text/plain; charset=utf-8",
      "Cache-Control": "no-store",
    });
    res.end(`Upstream Fuel fetch failed: ${err && err.message ? err.message : String(err)}`);
    return;
  }

  if (!upstreamResp) {
    res.writeHead(502, {
      "Content-Type": "text/plain; charset=utf-8",
      "Cache-Control": "no-store",
    });
    res.end("Bad Gateway: too many Fuel redirects.");
    return;
  }

  const outHeaders = {
    "Cross-Origin-Resource-Policy": "cross-origin",
    "Access-Control-Allow-Origin": "*",
    "Cache-Control": upstreamResp.ok ? "public, max-age=3600" : "no-store",
  };
  const wasCompressed = Boolean(upstreamResp.headers.get("content-encoding"));
  for (const h of [
    "content-type",
    "etag",
    "last-modified",
    "x-ign-resource-version",
  ]) {
    const val = upstreamResp.headers.get(h);
    if (val) outHeaders[h] = val;
  }
  if (!wasCompressed) {
    const cl = upstreamResp.headers.get("content-length");
    if (cl) outHeaders["content-length"] = cl;
  }

  res.writeHead(upstreamResp.status, outHeaders);
  if (upstreamResp.body) {
    Readable.fromWeb(upstreamResp.body).pipe(res);
  } else {
    res.end();
  }
}

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const WEB_ROOT = path.resolve(__dirname, "..");
const EXT_ROOT = path.resolve(WEB_ROOT, "..");

const MIME_TYPES = {
  ".html": "text/html; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".mjs": "application/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".wasm": "application/wasm",
  ".sdf": "application/xml; charset=utf-8",
  ".xml": "application/xml; charset=utf-8",
  ".glb": "model/gltf-binary",
  ".gltf": "model/gltf+json",
  ".bin": "application/octet-stream",
  ".hdr": "image/vnd.radiance",
  ".exr": "image/x-exr",
  ".png": "image/png",
  ".jpg": "image/jpeg",
  ".jpeg": "image/jpeg",
  ".webp": "image/webp",
  ".svg": "image/svg+xml",
  ".obj": "text/plain; charset=utf-8",
  ".mtl": "text/plain; charset=utf-8",
  ".stl": "model/stl",
  ".dae": "model/vnd.collada+xml",
};

function parseArgs(argv) {
  const opts = {
    host: "127.0.0.1",
    port: 8080,
    siteDir: process.env.GZ_SITE_DIR || "",
    noResolveApi: false,
    pkgDir: process.env.GZ_BEVY_PKG_DIR || "",
    filamentPkgDir: process.env.GZ_FILAMENT_PKG_DIR || "",
    wasmSimDir: process.env.GZ_WASM_SIM_DIR || "",
    worldsDir: process.env.GZ_WASM_WORLDS_DIR || "",
    assetRoots: [],
  };

  for (let i = 2; i < argv.length; i++) {
    const a = argv[i];
    if ((a === "--port" || a === "-p") && argv[i + 1]) {
      opts.port = Number(argv[++i]);
    } else if (a === "--host" && argv[i + 1]) {
      opts.host = argv[++i];
    } else if (a === "--site-dir" && argv[i + 1]) {
      opts.siteDir = path.resolve(argv[++i]);
    } else if (a === "--no-resolve-api") {
      opts.noResolveApi = true;
    } else if (a === "--pkg-dir" && argv[i + 1]) {
      opts.pkgDir = argv[++i];
    } else if (a === "--filament-pkg-dir" && argv[i + 1]) {
      opts.filamentPkgDir = argv[++i];
    } else if (a === "--wasm-sim-dir" && argv[i + 1]) {
      opts.wasmSimDir = argv[++i];
    } else if (a === "--worlds-dir" && argv[i + 1]) {
      opts.worldsDir = argv[++i];
    } else if (a === "--asset-root" && argv[i + 1]) {
      opts.assetRoots.push(argv[++i]);
    }
  }

  if (opts.siteDir) {
    opts.siteDir = fs.realpathSync(opts.siteDir);
    const mapPath = path.join(opts.siteDir, "assets", "asset-map.json");
    if (fs.existsSync(mapPath)) {
      opts.siteAssetMap = JSON.parse(fs.readFileSync(mapPath, "utf8"));
    } else {
      opts.siteAssetMap = {};
    }
    opts.canonicalAssetRoots = [];
    return opts;
  }

  // Auto-detect sibling external_renderer paths when not passed explicitly.
  if (!opts.pkgDir && fs.existsSync(path.join(EXT_ROOT, "bevy_renderer/pkg"))) {
    opts.pkgDir = path.join(EXT_ROOT, "bevy_renderer/pkg");
  }
  if (
    !opts.filamentPkgDir &&
    fs.existsSync(path.join(EXT_ROOT, "filament_renderer/wasm_dist"))
  ) {
    opts.filamentPkgDir = path.join(EXT_ROOT, "filament_renderer/wasm_dist");
  }
  if (
    !opts.wasmSimDir &&
    fs.existsSync(path.join(EXT_ROOT, "wasm_build/dist"))
  ) {
    opts.wasmSimDir = path.join(EXT_ROOT, "wasm_build/dist");
  }
  if (
    !opts.worldsDir &&
    fs.existsSync(path.join(EXT_ROOT, "wasm_build/worlds"))
  ) {
    opts.worldsDir = path.join(EXT_ROOT, "wasm_build/worlds");
  }

  // Collect canonicalized static asset roots (most specific first so model://<name>/<rel>
  // resolves cleanly in O(1) without basename collisions).
  const candidateRoots = [
    ...opts.assetRoots,
    path.join(EXT_ROOT, "warehouse_case_study/study/upgraded_models"),
    path.join(EXT_ROOT, "warehouse_case_study/study"),
    path.join(EXT_ROOT, "examples/robotics_render_comparison/assets"),
    path.join(EXT_ROOT, "examples/robotics_render_comparison"),
    path.join(EXT_ROOT, "examples/gltf_showcase/assets"),
    opts.worldsDir,
    EXT_ROOT,
    path.resolve(EXT_ROOT, "../../../install/share/gz"),
    path.join(os.homedir(), ".gz/fuel"),
    ...(process.env.GZ_SIM_RESOURCE_PATH || "").split(path.delimiter),
  ];

  const seen = new Set();
  const canonicalRoots = [];
  for (const r of candidateRoots) {
    if (!r) continue;
    try {
      const real = fs.realpathSync(r);
      if (fs.statSync(real).isDirectory() && !seen.has(real)) {
        seen.add(real);
        canonicalRoots.push(real);
      }
    } catch {
      // Ignore missing optional directories.
    }
  }
  opts.canonicalAssetRoots = canonicalRoots;
  return opts;
}

function setSecurityHeaders(res) {
  res.setHeader("Cross-Origin-Opener-Policy", "same-origin");
  res.setHeader("Cross-Origin-Embedder-Policy", "require-corp");
  res.setHeader("Cross-Origin-Resource-Policy", "cross-origin");
  res.setHeader("Access-Control-Allow-Origin", "*");
}

function safeResolveUnder(rootDir, relPath) {
  if (!rootDir) return null;
  let decoded;
  try {
    decoded = decodeURIComponent(relPath);
  } catch {
    return null;
  }
  if (decoded.includes("\0") || decoded.includes("..")) {
    return null;
  }
  const canonicalRoot = fs.realpathSync(rootDir);
  const candidate = path.resolve(canonicalRoot, decoded.replace(/^\/+/, ""));
  try {
    const real = fs.realpathSync(candidate);
    if (real !== canonicalRoot && !real.startsWith(canonicalRoot + path.sep)) {
      return null;
    }
    return real;
  } catch {
    return null;
  }
}

function serveFile(req, res, filePath, cacheControl = "no-cache") {
  let stat;
  try {
    stat = fs.statSync(filePath);
    if (!stat.isFile()) {
      res.writeHead(404);
      res.end("Not Found");
      return;
    }
  } catch {
    res.writeHead(404);
    res.end("Not Found");
    return;
  }

  const effectiveCache =
    typeof cacheControl === "boolean"
      ? cacheControl
        ? "public, max-age=3600"
        : "no-cache"
      : cacheControl;
  const etag = `W/"${stat.size.toString(16)}-${Math.floor(stat.mtimeMs).toString(16)}"`;
  const headers = {
    "Content-Type":
      MIME_TYPES[path.extname(filePath).toLowerCase()] ||
      "application/octet-stream",
    "Content-Length": stat.size,
    ETag: etag,
    "Cache-Control": effectiveCache,
  };

  if (req.headers["if-none-match"] === etag) {
    res.writeHead(304, { ETag: etag, "Cache-Control": headers["Cache-Control"] });
    res.end();
    return;
  }

  res.writeHead(200, headers);
  if (req.method === "HEAD") {
    res.end();
    return;
  }
  fs.createReadStream(filePath).pipe(res);
}

function resolveSiteAssetUri(rawUri, assetMap) {
  const trimmed = (rawUri || "").trim();
  if (!trimmed || trimmed.includes("\0")) return null;
  let decoded = trimmed;
  try {
    decoded = decodeURIComponent(trimmed);
  } catch {
    return null;
  }
  if (decoded.includes("\0")) return null;
  const stripped = decoded
    .replace(/^(file|model|package):\/\//i, "")
    .replace(/\\/g, "/")
    .replace(/^\/+/, "");
  const segments = stripped.split("/").filter((s) => s.length > 0);
  if (segments.length === 0 || segments.some((s) => s === "..")) return null;
  const normalized = segments.join("/");

  const direct = assetMap[trimmed] ?? assetMap[normalized];
  if (direct) {
    return { url: direct, relPath: direct.replace(/^\/assets\//, "") };
  }
  for (const [key, url] of Object.entries(assetMap)) {
    if (key.includes("/") && !key.includes("://") && normalized.endsWith("/" + key)) {
      return { url, relPath: url.replace(/^\/assets\//, "") };
    }
  }
  const base = normalized.split("/").pop() || "";
  if (base && assetMap[base]) {
    const url = assetMap[base];
    return { url, relPath: url.replace(/^\/assets\//, "") };
  }
  return null;
}

function resolveAssetUri(uri, roots) {
  let raw = (uri || "").trim();
  if (!raw || raw.includes("..") || raw.includes("\0")) return null;
  if (raw.startsWith("file://")) raw = raw.slice(7);

  // 1. Direct absolute path under a registered root
  if (path.isAbsolute(raw)) {
    try {
      const real = fs.realpathSync(raw);
      for (let i = 0; i < roots.length; i++) {
        if (real.startsWith(roots[i] + path.sep)) {
          return {
            rootIdx: i,
            relPath: path.relative(roots[i], real).split(path.sep).join("/"),
          };
        }
      }
    } catch {
      // Fall through to basename search
    }
  }

  // 2. Strip model:// or package:// prefix
  const stripped = raw.replace(/^(model|package):\/\//, "").replace(/^\/+/, "");

  // 3. Relative path under any root
  for (let i = 0; i < roots.length; i++) {
    const found = safeResolveUnder(roots[i], stripped);
    if (found && fs.statSync(found).isFile()) {
      return {
        rootIdx: i,
        relPath: path.relative(roots[i], found).split(path.sep).join("/"),
      };
    }
  }

  // 4. Recursive lookup (depth <= 6), preferring exact relative-path suffix
  //    matches (e.g. "ur10/meshes/base.glb") before falling back to basename.
  const normStripped = stripped.split(path.sep).join("/");
  const targetBase = path.basename(stripped);
  function walk(dir, depth, matchSuffix) {
    if (depth > 6) return null;
    let entries;
    try {
      entries = fs.readdirSync(dir, { withFileTypes: true });
    } catch {
      return null;
    }
    for (const ent of entries) {
      if (
        ent.name === "target" ||
        ent.name === "node_modules" ||
        ent.name === ".git" ||
        ent.name === "study_bak"
      ) {
        continue;
      }
      const full = path.join(dir, ent.name);
      if (ent.isFile()) {
        if (matchSuffix) {
          const normFull = full.split(path.sep).join("/");
          if (normFull.endsWith("/" + normStripped)) {
            return full;
          }
        } else if (ent.name === targetBase) {
          return full;
        }
      }
      if (ent.isDirectory()) {
        const sub = walk(full, depth + 1, matchSuffix);
        if (sub) return sub;
      }
    }
    return null;
  }

  for (const matchSuffix of [true, false]) {
    if (matchSuffix && !normStripped.includes("/")) continue;
    for (let i = 0; i < roots.length; i++) {
      const hit = walk(roots[i], 0, matchSuffix);
      if (hit) {
        const real = fs.realpathSync(hit);
        if (real.startsWith(roots[i] + path.sep)) {
          return {
            rootIdx: i,
            relPath: path.relative(roots[i], real).split(path.sep).join("/"),
          };
        }
      }
    }
  }
  return null;
}

const opts = parseArgs(process.argv);

const server = http.createServer((req, res) => {
  setSecurityHeaders(res);
  if (req.method === "OPTIONS") {
    res.writeHead(204);
    res.end();
    return;
  }

  const rawUrl = req.url || "/";
  if (/(^|\/)(?:\.\.|%2e%2e)(\/|$)/i.test(rawUrl.split("?")[0])) {
    res.writeHead(403);
    res.end("Forbidden");
    return;
  }

  const parsed = new URL(rawUrl, `http://${req.headers.host || "localhost"}`);
  const pathname = parsed.pathname;

  if (pathname === "/favicon.ico") {
    res.writeHead(204);
    res.end();
    return;
  }

  if (pathname === "/") {
    res.writeHead(302, {
      Location: opts.siteDir
        ? "/demo/serverless_gazebo.html?renderer=filament&world=warehouse"
        : "/demo/serverless_gazebo.html",
    });
    res.end();
    return;
  }

  // COEP-safe Gazebo Fuel proxy (active in BOTH dev mode AND --site-dir --no-resolve-api,
  // mirroring netlify/edge-functions/fuel-proxy.ts 1:1).
  if (pathname.startsWith("/api/fuel/")) {
    void handleFuelProxyRequest(req, res, rawUrl, pathname);
    return;
  }

  if (opts.siteDir) {
    if (pathname === "/assets/resolve") {
      if (opts.noResolveApi) {
        res.writeHead(404, { "Content-Type": "text/plain; charset=utf-8" });
        res.end("Not Found (/assets/resolve disabled via --no-resolve-api)");
        return;
      }
      const rawUri = parsed.searchParams.get("uri") || "";
      if (!rawUri.trim()) {
        res.writeHead(400);
        res.end("Missing uri query parameter");
        return;
      }
      if (
        rawUri.includes("\0") ||
        /(^|\/|\\)(?:\.\.|%2e%2e)(\/|\\|$)/i.test(rawUri)
      ) {
        res.writeHead(403);
        res.end("Forbidden");
        return;
      }
      const resolved = resolveSiteAssetUri(rawUri, opts.siteAssetMap || {});
      if (!resolved) {
        res.writeHead(404);
        res.end("Asset not found");
        return;
      }
      if (parsed.searchParams.get("mode") === "json") {
        res.writeHead(200, {
          "Content-Type": "application/json; charset=utf-8",
          "Cache-Control": "public, max-age=3600",
        });
        res.end(
          JSON.stringify({
            url: resolved.url,
            rel_path: resolved.relPath,
          }),
        );
        return;
      }
      res.writeHead(302, {
        Location: resolved.url,
        "X-Resolved-Asset-Url": resolved.url,
        "Cache-Control": "public, max-age=3600",
      });
      res.end();
      return;
    }

    const staticPath = safeResolveUnder(opts.siteDir, pathname.slice(1));
    if (!staticPath) {
      res.writeHead(404);
      res.end("Not Found");
      return;
    }
    const cache =
      pathname === "/assets/asset-map.json"
        ? "public, max-age=300"
        : pathname.startsWith("/assets/")
          ? "public, max-age=31536000, immutable"
          : "no-cache";
    serveFile(req, res, staticPath, cache);
    return;
  }

  if (pathname === "/assets/manifest") {
    res.writeHead(200, { "Content-Type": "application/json; charset=utf-8" });
    res.end(
      JSON.stringify({
        roots: opts.canonicalAssetRoots.map((r, idx) => ({ idx, path: r })),
      }),
    );
    return;
  }

  if (pathname === "/assets/resolve") {
    const uri = parsed.searchParams.get("uri") || "";
    const resolved = resolveAssetUri(uri, opts.canonicalAssetRoots);
    if (!resolved) {
      res.writeHead(404);
      res.end("Asset not found");
      return;
    }
    const urlPath = `/assets/r/${resolved.rootIdx}/${resolved.relPath
      .split("/")
      .map(encodeURIComponent)
      .join("/")}`;
    if (parsed.searchParams.get("mode") === "json") {
      res.writeHead(200, { "Content-Type": "application/json; charset=utf-8" });
      res.end(
        JSON.stringify({
          url: urlPath,
          root_idx: resolved.rootIdx,
          rel_path: resolved.relPath,
        }),
      );
      return;
    }
    res.writeHead(302, {
      Location: urlPath,
      "X-Resolved-Asset-Url": urlPath,
    });
    res.end();
    return;
  }

  const assetMatch = pathname.match(/^\/assets\/r\/(\d+)\/(.+)$/);
  if (assetMatch) {
    const idx = Number(assetMatch[1]);
    const root = opts.canonicalAssetRoots[idx];
    if (!root) {
      res.writeHead(404);
      res.end("Unknown asset root");
      return;
    }
    const filePath = safeResolveUnder(root, assetMatch[2]);
    if (!filePath) {
      res.writeHead(403);
      res.end("Forbidden");
      return;
    }
    serveFile(req, res, filePath, true);
    return;
  }

  if (pathname.startsWith("/pkg/")) {
    const filePath = safeResolveUnder(opts.pkgDir, pathname.slice(5));
    if (!filePath) {
      res.writeHead(opts.pkgDir ? 404 : 503);
      res.end("Bevy Wasm pkg not found");
      return;
    }
    serveFile(req, res, filePath, false);
    return;
  }

  if (pathname.startsWith("/filament_pkg/")) {
    const filePath = safeResolveUnder(opts.filamentPkgDir, pathname.slice(14));
    if (!filePath) {
      res.writeHead(opts.filamentPkgDir ? 404 : 503);
      res.end("Filament Wasm pkg not found");
      return;
    }
    serveFile(req, res, filePath, false);
    return;
  }

  if (pathname.startsWith("/wasm_sim/")) {
    const filePath = safeResolveUnder(opts.wasmSimDir, pathname.slice(10));
    if (!filePath) {
      res.writeHead(opts.wasmSimDir ? 404 : 503);
      res.end("gz_sim_worker Wasm dist not found");
      return;
    }
    serveFile(req, res, filePath, false);
    return;
  }

  if (pathname.startsWith("/worlds/")) {
    const filePath = safeResolveUnder(opts.worldsDir, pathname.slice(8));
    if (!filePath) {
      res.writeHead(opts.worldsDir ? 404 : 503);
      res.end("World SDF not found");
      return;
    }
    serveFile(req, res, filePath, false);
    return;
  }

  const staticPath = safeResolveUnder(WEB_ROOT, pathname.slice(1));
  if (!staticPath) {
    res.writeHead(404);
    res.end("Not Found");
    return;
  }
  serveFile(req, res, staticPath);
});

server.listen(opts.port, opts.host, () => {
  const base = `http://${opts.host}:${opts.port}`;
  console.log(`Serverless Gazebo static COOP/COEP server listening on ${base}`);
  if (opts.siteDir) {
    console.log(
      `  mode:           Netlify site mirror (--site-dir${opts.noResolveApi ? ", --no-resolve-api" : ""})`,
    );
    console.log(`  site root:      ${opts.siteDir}`);
    console.log(
      `  asset map keys: ${Object.keys(opts.siteAssetMap || {}).length}`,
    );
  } else {
    console.log(`  web root:       ${WEB_ROOT}`);
    console.log(`  /pkg/:          ${opts.pkgDir || "(not found)"}`);
    console.log(`  /filament_pkg/: ${opts.filamentPkgDir || "(not found)"}`);
    console.log(`  /wasm_sim/:     ${opts.wasmSimDir || "(not found)"}`);
    console.log(`  /worlds/:       ${opts.worldsDir || "(not found)"}`);
    console.log(`  asset roots:    ${opts.canonicalAssetRoots.length}`);
  }
  console.log("");
  console.log(`  Bevy Shapes:        ${base}/demo/serverless_gazebo.html?renderer=bevy&world=shapes`);
  console.log(`  Bevy DamagedHelmet: ${base}/demo/serverless_gazebo.html?renderer=bevy&world=damaged_helmet`);
  console.log(`  Bevy Mobile Robot:  ${base}/demo/serverless_gazebo.html?renderer=bevy&world=mobile_robot`);
  console.log(`  Bevy Warehouse:     ${base}/demo/serverless_gazebo.html?renderer=bevy&world=warehouse`);
  console.log(`  Filament Shapes:    ${base}/demo/serverless_gazebo.html?renderer=filament&world=shapes`);
  console.log(`  Filament Helmet:    ${base}/demo/serverless_gazebo.html?renderer=filament&world=damaged_helmet`);
  console.log(`  Filament Robot:     ${base}/demo/serverless_gazebo.html?renderer=filament&world=mobile_robot`);
  console.log(`  Filament Warehouse: ${base}/demo/serverless_gazebo.html?renderer=filament&world=warehouse`);
});
