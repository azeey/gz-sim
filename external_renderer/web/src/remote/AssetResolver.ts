/**
 * Zero-Edge-Function static & virtual asset URL resolver.
 *
 * 1. Loads `/assets/asset-map.json` at page boot and installs
 *    `globalThis.__gzResolveAssetUrl(rawUri)` so Filament WebGL2 Wasm, Bevy
 *    WebGPU Wasm, and `ServerlessGazebo` resolve `model://`, `file://`,
 *    `package://`, relative path, basename, and legacy `/assets/resolve?uri=...`
 *    URLs directly to immutable `/assets/...` static files with zero server
 *    round-trips or Netlify Edge Function dependency.
 * 2. Provides an in-memory virtual asset registry (`/__gz_virtual/<id>/...`)
 *    intercepted by `window.fetch` so client-side uploaded `.zip` worlds
 *    (including `.dae`/`.obj` -> `.glb` conversions, `.stl`, `.png`, `.hdr`)
 *    work natively in BOTH Bevy WebGPU `WebAssetPlugin` (which requires an
 *    `http(s)://` URL with a real `.glb`/`.gltf` extension) and Filament
 *    WebGL2 Wasm with zero backend uploads.
 */

export type StaticAssetMap = Readonly<Record<string, string>>;

export interface VirtualAssetEntry {
  bytes: Uint8Array;
  mime: string;
}

export const VIRTUAL_ASSET_PREFIX = "/__gz_virtual/";

function hasPathTraversal(raw: string): boolean {
  if (raw.includes("\0")) return true;
  if (/(^|\/|\\)(?:\.\.|%2e%2e)(\/|\\|$)/i.test(raw)) return true;
  try {
    const decoded = decodeURIComponent(raw);
    if (decoded.includes("\0")) return true;
    if (/(^|\/|\\)(?:\.\.|%2e%2e)(\/|\\|$)/i.test(decoded)) return true;
  } catch {
    return true;
  }
  return false;
}

/**
 * Unwraps `/assets/resolve?uri=<encoded>` (or full `http(s)://.../assets/resolve?uri=...`)
 * back to the raw asset URI so legacy preset strings resolve directly via the
 * static asset map with zero `/assets/resolve` HTTP requests.
 */
export function unwrapResolveApiUri(rawUri: string): string {
  const trimmed = (rawUri || "").trim();
  if (!trimmed) return "";
  if (trimmed.includes("/assets/resolve")) {
    try {
      const parsed = new URL(trimmed, "http://localhost");
      if (parsed.pathname.endsWith("/assets/resolve")) {
        const inner = parsed.searchParams.get("uri");
        if (inner && inner.trim()) {
          return inner.trim();
        }
      }
    } catch {
      // Fall through to raw handling.
    }
  }
  return trimmed;
}

function normalizeAssetKey(rawUri: string): string | null {
  const unwrapped = unwrapResolveApiUri(rawUri);
  if (!unwrapped || hasPathTraversal(unwrapped)) {
    return null;
  }

  let decoded = unwrapped;
  try {
    decoded = decodeURIComponent(unwrapped);
  } catch {
    decoded = unwrapped;
  }
  if (decoded.includes("\0")) {
    return null;
  }

  const stripped = decoded
    .replace(/^(file|model|package):\/\//i, "")
    .replace(/\\/g, "/")
    .replace(/^\/+/, "");

  const segments = stripped.split("/").filter((s) => s.length > 0);
  if (segments.length === 0 || segments.some((s) => s === "..")) {
    return null;
  }

  return segments.join("/");
}

/**
 * Pure synchronous lookup against a loaded `asset-map.json` (or virtual) table.
 * Returns a direct `/assets/...` or `/__gz_virtual/...` URL or `null`.
 */
export function resolveAssetFromMap(
  rawUri: string,
  assetMap: StaticAssetMap | null | undefined,
): string | null {
  if (typeof rawUri !== "string") {
    return null;
  }
  const unwrapped = unwrapResolveApiUri(rawUri);
  if (!unwrapped || hasPathTraversal(unwrapped)) {
    return null;
  }

  // Direct virtual asset path passes straight through (served by fetch interceptor).
  if (unwrapped.startsWith(VIRTUAL_ASSET_PREFIX)) {
    return unwrapped;
  }

  if (!assetMap) {
    return null;
  }

  // Already a direct static /assets/... URL (not /assets/resolve).
  if (
    unwrapped.startsWith("/assets/") &&
    !unwrapped.startsWith("/assets/resolve")
  ) {
    return unwrapped;
  }

  const normalized = normalizeAssetKey(unwrapped);
  if (!normalized) {
    return null;
  }

  // 1. Exact key match (raw `model://...`, normalized relative path, or exact basename).
  const direct = assetMap[unwrapped] ?? assetMap[normalized];
  if (typeof direct === "string" && direct.length > 0) {
    return direct;
  }

  // 2. Suffix match for deeper workspace / absolute paths ending in a known relative path.
  for (const [key, url] of Object.entries(assetMap)) {
    if (
      key.includes("/") &&
      !key.includes("://") &&
      normalized.endsWith("/" + key)
    ) {
      return url;
    }
  }

  // 3. Unique basename fallback.
  const base = normalized.split("/").pop() || "";
  if (base && typeof assetMap[base] === "string" && assetMap[base].length > 0) {
    return assetMap[base];
  }

  return null;
}

/**
 * Fetches `/assets/asset-map.json` cleanly; returns `null` (never throws) if
 * absent (e.g. in live dev-server mode where `/assets/resolve` handles lookup).
 */
export async function loadStaticAssetMap(
  mapUrl: string = "/assets/asset-map.json",
  fetchFn?: typeof fetch,
): Promise<StaticAssetMap | null> {
  const fn = fetchFn ?? (typeof fetch === "function" ? fetch : null);
  if (!fn) {
    return null;
  }
  try {
    const resp = await fn(mapUrl, { cache: "no-cache" });
    if (!resp || !resp.ok || typeof resp.json !== "function") {
      return null;
    }
    const parsed = await resp.json();
    if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
      return null;
    }
    const clean: Record<string, string> = {};
    for (const [k, v] of Object.entries(parsed)) {
      if (typeof v === "string" && v.length > 0) {
        clean[k] = v;
      }
    }
    return Object.keys(clean).length > 0 ? clean : null;
  } catch {
    return null;
  }
}

function rebuildEffectiveAssetMap(): StaticAssetMap | null {
  const g = globalThis as Record<string, any>;
  const base = (g.__gzBaseAssetMap as StaticAssetMap | null | undefined) ?? null;
  const overlay = (g.__gzVirtualAssetMap as Record<string, string> | null | undefined) ?? null;
  if (!base && !overlay) {
    g.__gzAssetMap = null;
    return null;
  }
  const merged: Record<string, string> = {
    ...(base || {}),
    ...(overlay || {}),
  };
  g.__gzAssetMap = merged;
  return merged;
}

/**
 * Installs `globalThis.__gzResolveAssetUrl(rawUri)` (and `__gzAssetMap`) so
 * both Filament Wasm and Bevy Wasm resolve static and virtual uploaded assets
 * with zero `/assets/resolve` calls on static hosts like Netlify (`--no-build`).
 */
export function installGlobalAssetResolver(
  assetMap: StaticAssetMap | null,
): (rawUri: string) => string | null {
  const g = globalThis as Record<string, any>;
  g.__gzBaseAssetMap = assetMap;
  rebuildEffectiveAssetMap();

  const resolver = (rawUri: string): string | null => {
    const overlay = g.__gzVirtualAssetMap as StaticAssetMap | null | undefined;
    if (overlay) {
      const hit = resolveAssetFromMap(rawUri, overlay);
      if (hit) return hit;
    }
    const base = g.__gzBaseAssetMap as StaticAssetMap | null | undefined;
    return resolveAssetFromMap(rawUri, base);
  };
  g.__gzResolveAssetUrl = resolver;
  return resolver;
}

/**
 * Registers in-memory virtual assets (served under `/__gz_virtual/...` via
 * `installVirtualAssetFetchInterceptor`) and overlays their URI aliases on top
 * of the static `asset-map.json` without mutating the base static map.
 */
export function registerVirtualAssets(
  filesByVirtualPath: ReadonlyMap<string, VirtualAssetEntry>,
  aliasMap: Readonly<Record<string, string>>,
): void {
  const g = globalThis as Record<string, any>;
  const store = new Map<string, VirtualAssetEntry>();
  for (const [vpath, entry] of filesByVirtualPath.entries()) {
    const cleanPath = vpath.startsWith("/") ? vpath : `/${vpath}`;
    store.set(cleanPath, entry);
  }
  g.__gzVirtualAssets = store;
  g.__gzVirtualAssetMap = { ...aliasMap };
  rebuildEffectiveAssetMap();
  if (typeof g.__gzResolveAssetUrl !== "function") {
    installGlobalAssetResolver(g.__gzBaseAssetMap ?? null);
  }
  installVirtualAssetFetchInterceptor();
}

/**
 * Clears all active in-memory virtual assets from a prior zip upload and
 * restores the pristine static `asset-map.json`.
 */
export function clearVirtualAssets(): void {
  const g = globalThis as Record<string, any>;
  if (g.__gzVirtualAssets instanceof Map) {
    g.__gzVirtualAssets.clear();
  }
  g.__gzVirtualAssetMap = null;
  if (Array.isArray(g.__gzVirtualBlobUrls)) {
    for (const u of g.__gzVirtualBlobUrls) {
      try {
        URL.revokeObjectURL(u);
      } catch {
        // Ignore revoke errors.
      }
    }
    g.__gzVirtualBlobUrls = [];
  }
  rebuildEffectiveAssetMap();
}

/**
 * Looks up a virtual asset response by URL (exported for unit tests & fetch hook).
 */
export function lookupVirtualAsset(urlOrPath: string): VirtualAssetEntry | null {
  const g = globalThis as Record<string, any>;
  const store = g.__gzVirtualAssets as Map<string, VirtualAssetEntry> | undefined;
  if (!store || store.size === 0) return null;

  let pathname = urlOrPath;
  if (/^https?:\/\//i.test(urlOrPath)) {
    try {
      pathname = new URL(urlOrPath).pathname;
    } catch {
      return null;
    }
  } else {
    pathname = urlOrPath.split("?")[0].split("#")[0];
  }
  if (!pathname.startsWith(VIRTUAL_ASSET_PREFIX)) {
    return null;
  }

  const direct = store.get(pathname);
  if (direct) return direct;
  try {
    const decoded = decodeURIComponent(pathname);
    return store.get(decoded) ?? null;
  } catch {
    return null;
  }
}

/**
 * Wraps `globalThis.fetch` (idempotently) so requests to `/__gz_virtual/...`
 * are served immediately from memory with proper MIME & CORP/CORS headers
 * without ever hitting the network.
 */
export function installVirtualAssetFetchInterceptor(): void {
  const g = globalThis as Record<string, any>;
  if (g.__gzVirtualFetchInstalled || typeof g.fetch !== "function") {
    return;
  }
  g.__gzVirtualFetchInstalled = true;
  const origFetch: typeof fetch = g.fetch.bind(g);

  g.fetch = async function gzVirtualFetch(
    input: RequestInfo | URL,
    init?: RequestInit,
  ): Promise<Response> {
    const urlStr =
      typeof input === "string"
        ? input
        : input instanceof URL
          ? input.href
          : input && typeof (input as Request).url === "string"
            ? (input as Request).url
            : "";

    let pathname = urlStr;
    if (/^https?:\/\//i.test(urlStr)) {
      try {
        pathname = new URL(urlStr).pathname;
      } catch {
        pathname = urlStr;
      }
    } else {
      pathname = urlStr.split("?")[0].split("#")[0];
    }

    if (pathname.startsWith(VIRTUAL_ASSET_PREFIX)) {
      const hit = lookupVirtualAsset(pathname);
      if (hit && typeof Response !== "undefined") {
        // Copy into a clean standalone ArrayBuffer so WebAssembly/SharedArrayBuffer
        // backing views never cause Response body type issues.
        const copy = new Uint8Array(hit.bytes.byteLength);
        copy.set(hit.bytes);
        return new Response(copy.buffer, {
          status: 200,
          statusText: "OK",
          headers: {
            "Content-Type": hit.mime,
            "Content-Length": String(copy.byteLength),
            "Cross-Origin-Resource-Policy": "cross-origin",
            "Access-Control-Allow-Origin": "*",
            "Cache-Control": "no-store",
          },
        });
      }
      if (typeof Response !== "undefined") {
        return new Response("Virtual asset not found", {
          status: 404,
          statusText: "Not Found",
          headers: {
            "Content-Type": "text/plain; charset=utf-8",
            "Cross-Origin-Resource-Policy": "cross-origin",
            "Access-Control-Allow-Origin": "*",
          },
        });
      }
    }

    return origFetch(input as any, init);
  };
}

/**
 * Resolves an environment map or asset URL using the installed virtual/static
 * asset map first, falling back gracefully to the original URL when absent.
 */
export function resolveEnvMapUrl(
  rawUrl: string | undefined,
  assetMap?: StaticAssetMap | null,
): string {
  const trimmed = (rawUrl || "").trim();
  if (!trimmed) {
    return "";
  }
  if (trimmed.startsWith(VIRTUAL_ASSET_PREFIX)) {
    return trimmed;
  }
  const g = globalThis as Record<string, any>;
  if (assetMap === undefined && typeof g.__gzResolveAssetUrl === "function") {
    const viaGlobal = g.__gzResolveAssetUrl(trimmed);
    if (typeof viaGlobal === "string" && viaGlobal.length > 0) {
      return viaGlobal;
    }
  }
  const effectiveMap =
    assetMap !== undefined
      ? assetMap
      : (g.__gzAssetMap as StaticAssetMap | null | undefined);
  const direct = resolveAssetFromMap(trimmed, effectiveMap);
  if (direct) {
    return direct;
  }
  return trimmed;
}
