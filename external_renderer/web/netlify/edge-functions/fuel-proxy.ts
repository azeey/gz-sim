/**
 * COEP-safe Gazebo Fuel proxy Netlify Edge Function (`/api/fuel/*`).
 *
 * Strictly allowlists ONLY `https://fuel.gazebosim.org/1.0/<owner>/<models|worlds>/<name>...`
 * (transparently mapping legacy `fuel.ignitionrobotics.org` paths to `fuel.gazebosim.org`),
 * rejects any traversal, protocol smuggling, or foreign host with `403 Forbidden`,
 * and streams back JSON/binary Fuel responses with `Cross-Origin-Resource-Policy: cross-origin`
 * so `Cross-Origin-Embedder-Policy: require-corp` pages (SharedArrayBuffer) can load
 * live Gazebo Fuel models & worlds directly in the browser.
 */

export const FUEL_UPSTREAM_ORIGIN = "https://fuel.gazebosim.org";

const BASE_HEADERS: Record<string, string> = {
  "Cross-Origin-Resource-Policy": "cross-origin",
  "Access-Control-Allow-Origin": "*",
  "Access-Control-Allow-Methods": "GET, OPTIONS",
  "Access-Control-Allow-Headers": "Accept, Content-Type",
};

const MAX_REDIRECTS = 2;

export type FuelProxyResolution =
  | { ok: true; upstreamUrl: string }
  | { ok: false; status: number; message: string };

function hasUnsafePathChars(raw: string): boolean {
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

/**
 * Validates and resolves an incoming `/api/fuel/...` pathname strictly to an
 * allowlisted `https://fuel.gazebosim.org/1.0/<owner>/<models|worlds>/<name>...` URL.
 */
export function resolveFuelProxyUpstream(reqPathname: string): FuelProxyResolution {
  const prefix = "/api/fuel/";
  if (!reqPathname.startsWith(prefix)) {
    return {
      ok: false,
      status: 403,
      message: "Forbidden: invalid Fuel proxy path.",
    };
  }

  const rawSubpath = reqPathname.slice(prefix.length);
  if (!rawSubpath || rawSubpath.startsWith("/") || hasUnsafePathChars(rawSubpath)) {
    return {
      ok: false,
      status: 403,
      message: "Forbidden: unsafe or empty Fuel path.",
    };
  }

  let apiPath: string | null = null;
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
      message:
        "Forbidden: only https://fuel.gazebosim.org/1.0/ resources are permitted.",
    };
  }

  // Reject any second scheme or protocol-relative injection inside apiPath.
  if (apiPath.startsWith("//") || /^[a-z][a-z0-9+.-]*:/i.test(apiPath.slice(1))) {
    return {
      ok: false,
      status: 403,
      message: "Forbidden: disallowed scheme in Fuel path.",
    };
  }

  let upstream: URL;
  try {
    upstream = new URL(apiPath, FUEL_UPSTREAM_ORIGIN);
  } catch {
    return {
      ok: false,
      status: 403,
      message: "Forbidden: malformed Fuel URL.",
    };
  }

  if (
    upstream.origin !== FUEL_UPSTREAM_ORIGIN ||
    !upstream.pathname.startsWith("/1.0/") ||
    hasUnsafePathChars(upstream.pathname)
  ) {
    return {
      ok: false,
      status: 403,
      message: "Forbidden: upstream host or path outside allowlist.",
    };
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
      message:
        "Forbidden: Fuel path must target /1.0/<owner>/<models|worlds>/<name>.",
    };
  }

  return { ok: true, upstreamUrl: upstream.toString() };
}

async function fetchAllowlistedFuel(
  startUrl: string,
  fetchImpl: typeof fetch,
): Promise<Response> {
  let currentUrl = startUrl;
  for (let hop = 0; hop <= MAX_REDIRECTS; hop++) {
    const resp = await fetchImpl(currentUrl, {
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
      if (!loc || hop === MAX_REDIRECTS) {
        return resp;
      }
      const next = new URL(loc, FUEL_UPSTREAM_ORIGIN);
      if (
        next.origin !== FUEL_UPSTREAM_ORIGIN ||
        !next.pathname.startsWith("/1.0/")
      ) {
        return new Response("Forbidden: disallowed upstream redirect.", {
          status: 403,
          headers: {
            ...BASE_HEADERS,
            "Content-Type": "text/plain; charset=utf-8",
            "Cache-Control": "no-store",
          },
        });
      }
      currentUrl = next.toString();
      continue;
    }

    return resp;
  }
  return new Response("Bad Gateway: too many Fuel redirects.", {
    status: 502,
    headers: {
      ...BASE_HEADERS,
      "Content-Type": "text/plain; charset=utf-8",
      "Cache-Control": "no-store",
    },
  });
}

export default async function handler(
  request: Request,
  _context?: unknown,
  fetchImpl: typeof fetch = fetch,
): Promise<Response> {
  if (request.method === "OPTIONS") {
    return new Response(null, {
      status: 204,
      headers: {
        ...BASE_HEADERS,
        "Cache-Control": "public, max-age=3600",
      },
    });
  }

  if (request.method !== "GET") {
    return new Response("Method Not Allowed", {
      status: 405,
      headers: {
        ...BASE_HEADERS,
        Allow: "GET, OPTIONS",
        "Content-Type": "text/plain; charset=utf-8",
        "Cache-Control": "no-store",
      },
    });
  }

  let reqUrl: URL;
  try {
    reqUrl = new URL(request.url);
  } catch {
    return new Response("Bad Request", {
      status: 400,
      headers: {
        ...BASE_HEADERS,
        "Content-Type": "text/plain; charset=utf-8",
      },
    });
  }

  // Also check raw URL path before URL normalization collapses `..` segments.
  const rawPath = request.url.replace(/^https?:\/\/[^/?#]+/i, "").split("?")[0].split("#")[0];
  if (rawPath && hasUnsafePathChars(rawPath)) {
    return new Response("Forbidden: path traversal is not allowed.", {
      status: 403,
      headers: {
        ...BASE_HEADERS,
        "Content-Type": "text/plain; charset=utf-8",
        "Cache-Control": "no-store",
      },
    });
  }

  const resolved = resolveFuelProxyUpstream(reqUrl.pathname);
  if (!resolved.ok) {
    return new Response(resolved.message, {
      status: resolved.status,
      headers: {
        ...BASE_HEADERS,
        "Content-Type": "text/plain; charset=utf-8",
        "Cache-Control": "no-store",
      },
    });
  }

  let upstreamResp: Response;
  try {
    upstreamResp = await fetchAllowlistedFuel(resolved.upstreamUrl, fetchImpl);
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err);
    return new Response(`Upstream Fuel fetch failed: ${msg}`, {
      status: 502,
      headers: {
        ...BASE_HEADERS,
        "Content-Type": "text/plain; charset=utf-8",
        "Cache-Control": "no-store",
      },
    });
  }

  const headers = new Headers(BASE_HEADERS);
  headers.set(
    "Cache-Control",
    upstreamResp.ok ? "public, max-age=3600" : "no-store",
  );
  const wasCompressed = Boolean(upstreamResp.headers.get("content-encoding"));
  for (const h of [
    "content-type",
    "etag",
    "last-modified",
    "x-ign-resource-version",
  ]) {
    const val = upstreamResp.headers.get(h);
    if (val) {
      headers.set(h, val);
    }
  }
  if (!wasCompressed) {
    const cl = upstreamResp.headers.get("content-length");
    if (cl) {
      headers.set("content-length", cl);
    }
  }

  return new Response(upstreamResp.body, {
    status: upstreamResp.status,
    statusText: upstreamResp.statusText,
    headers,
  });
}

export const config = {
  path: "/api/fuel/*",
};
