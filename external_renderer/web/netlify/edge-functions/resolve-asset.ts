import { ASSET_MAP } from "./lib/asset-map.ts";

/**
 * Netlify Edge Function resolving Gazebo `model://`, `package://`, `file://`,
 * relative path, and basename asset URIs to immutable `/assets/...` static paths
 * without any filesystem access.
 *
 * Supports both:
 *  - `?uri=<uri>&mode=json` -> 200 JSON `{ url, rel_path }` (Bevy Wasm loader)
 *  - `?uri=<uri>`           -> 302 Found `Location: /assets/...` (Filament Wasm & HDRIs)
 */

const SHARED_HEADERS: Record<string, string> = {
  "Cross-Origin-Resource-Policy": "cross-origin",
  "Access-Control-Allow-Origin": "*",
  "Cache-Control": "public, max-age=3600",
};

function normalizeUri(rawUri: string): string | null {
  const trimmed = rawUri.trim();
  if (!trimmed || trimmed.includes("\0")) {
    return null;
  }

  let decoded: string;
  try {
    decoded = decodeURIComponent(trimmed);
  } catch {
    decoded = trimmed;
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

function lookupAsset(rawUri: string): { url: string; relPath: string } | null {
  const normalized = normalizeUri(rawUri);
  if (!normalized) {
    return null;
  }

  // 1. Exact key match (model://..., normalized rel path, or exact basename).
  const direct = ASSET_MAP[rawUri.trim()] ?? ASSET_MAP[normalized];
  if (direct) {
    return {
      url: direct,
      relPath: direct.replace(/^\/assets\//, ""),
    };
  }

  // 2. Suffix match for deeper absolute/workspace paths ending in a known asset path.
  for (const [key, url] of Object.entries(ASSET_MAP)) {
    if (key.includes("/") && !key.includes("://") && normalized.endsWith("/" + key)) {
      return {
        url,
        relPath: url.replace(/^\/assets\//, ""),
      };
    }
  }

  // 3. Basename fallback.
  const base = normalized.split("/").pop() || "";
  if (base && ASSET_MAP[base]) {
    const url = ASSET_MAP[base];
    return {
      url,
      relPath: url.replace(/^\/assets\//, ""),
    };
  }

  return null;
}

function hasTraversal(rawUri: string): boolean {
  if (rawUri.includes("\0")) return true;
  if (/(^|\/|\\)(?:\.\.|%2e%2e)(\/|\\|$)/i.test(rawUri)) return true;
  try {
    const decoded = decodeURIComponent(rawUri);
    if (decoded.includes("\0")) return true;
    if (/(^|\/|\\)(?:\.\.|%2e%2e)(\/|\\|$)/i.test(decoded)) return true;
  } catch {
    return true;
  }
  return false;
}

export default async function handler(request: Request): Promise<Response> {
  if (request.method === "OPTIONS") {
    return new Response(null, { status: 204, headers: SHARED_HEADERS });
  }

  const reqUrl = new URL(request.url);
  const rawUri = reqUrl.searchParams.get("uri") || "";
  if (!rawUri.trim()) {
    return new Response("Missing uri query parameter", {
      status: 400,
      headers: {
        ...SHARED_HEADERS,
        "Content-Type": "text/plain; charset=utf-8",
      },
    });
  }

  if (hasTraversal(rawUri)) {
    return new Response("Forbidden", {
      status: 403,
      headers: {
        ...SHARED_HEADERS,
        "Content-Type": "text/plain; charset=utf-8",
      },
    });
  }

  const resolved = lookupAsset(rawUri);
  if (!resolved) {
    return new Response("Asset not found", {
      status: 404,
      headers: {
        ...SHARED_HEADERS,
        "Content-Type": "text/plain; charset=utf-8",
      },
    });
  }

  if (reqUrl.searchParams.get("mode") === "json") {
    return new Response(
      JSON.stringify({
        url: resolved.url,
        rel_path: resolved.relPath,
      }),
      {
        status: 200,
        headers: {
          ...SHARED_HEADERS,
          "Content-Type": "application/json; charset=utf-8",
        },
      },
    );
  }

  return new Response(null, {
    status: 302,
    headers: {
      ...SHARED_HEADERS,
      Location: resolved.url,
      "X-Resolved-Asset-Url": resolved.url,
    },
  });
}

export const config = {
  path: "/assets/resolve",
};
