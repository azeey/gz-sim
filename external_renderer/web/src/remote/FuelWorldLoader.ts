/**
 * Client-side Gazebo Fuel model & world loader for Serverless Gazebo.
 *
 * Supports:
 *  - Parsing & normalizing all Gazebo Fuel URI formats:
 *      * `https://fuel.gazebosim.org/1.0/<owner>/<models|worlds>/<name>[/<version>]`
 *      * `https://fuel.ignitionrobotics.org/1.0/<owner>/<models|worlds>/<name>[/<version>]`
 *      * `https://app.gazebosim.org/<owner>/fuel/<models|worlds>/<name>[/<version>]`
 *      * `https://app.ignitionrobotics.org/<owner>/fuel/<models|worlds>/<name>[/<version>]`
 *  - Fetching `/files` JSON tree + referenced SDF/mesh/texture files through the
 *    COEP-safe `/api/fuel/*` proxy with live progress callbacks.
 *  - Standalone Fuel **models** auto-wrapped in a studio `<world>` with ground
 *    plane, sun light, and AABB-fitted 3/4 framing camera pose.
 *  - Full Fuel **worlds** with recursive `<include>` expansion & per-model
 *    deduplication (N copies of the same Fuel model download & convert ONCE!).
 *  - Shared async Fuel `<include>` expander used by `ZipWorldLoader` so uploaded
 *    `.zip` worlds can seamlessly `<include>` live Gazebo Fuel models!
 */

import {
  applyIncludeOverridesToEntity,
  dirnamePosix,
  extOf,
  extractFirstBalancedElement,
  finalizeSdfWorldAssets,
  joinRelativePosix,
  LoadedCustomWorld,
  MeshConverterFn,
  normalizePosixPath,
  resolvePathInFileMap,
  rewriteRelativeUrisInXml,
  sanitizeWorldName,
  stripXmlComments,
  wrapStandaloneModelInWorld,
} from "./SdfAssetPipeline";

export interface FuelUriParts {
  owner: string;
  type: "models" | "worlds";
  name: string;
  version: string;
  filePath: string | null;
  canonicalUri: string;
  proxyBaseUrl: string;
  cacheKey: string;
  storagePrefix: string;
}

export interface FuelWorldLoadOptions {
  /** Base path for the COEP-safe Fuel proxy. Defaults to `"/api/fuel"`. */
  proxyPrefix?: string;
  /** Override URL for the lazy-loaded Three.js converter ES module. */
  converterModuleUrl?: string;
  /** Optional injected mesh converter (primarily for unit tests). */
  meshConverter?: MeshConverterFn;
  /** Optional fetch implementation override (primarily for unit tests). */
  fetchFn?: typeof fetch;
  /** Progress callback while fetching Fuel resources and converting meshes. */
  onProgress?: (stage: string, detail?: string) => void;
}

export interface LoadedFuelWorld extends LoadedCustomWorld {
  fuelUri: string;
  resourceType: "models" | "worlds";
  fetchedModels: string[];
  deduplicatedIncludes: number;
}

export interface FuelFetchContext {
  proxyPrefix: string;
  fetchFn: typeof fetch;
  onProgress?: (stage: string, detail?: string) => void;
  warnings: string[];
  files: Map<string, Uint8Array>;
  cache: Map<string, Promise<FetchedFuelResource>>;
  fetchedModels: string[];
  dedupHits: number;
}

interface FuelTreeNode {
  name?: string;
  path?: string;
  children?: FuelTreeNode[];
}

export interface FetchedFuelResource {
  parsed: FuelUriParts;
  resolvedVersion: string;
  storagePrefix: string;
  primarySdfRelPath: string;
  primarySdfPath: string;
  primarySdfXml: string;
  localRelPaths: Set<string>;
  downloadedCount: number;
}

const FUEL_API_HOSTS = new Set([
  "fuel.gazebosim.org",
  "fuel.ignitionrobotics.org",
]);

const FUEL_APP_HOSTS = new Set([
  "app.gazebosim.org",
  "app.ignitionrobotics.org",
]);

const MESH_EXTS = new Set(["dae", "obj", "glb", "gltf", "stl"]);
const SUPPORTING_ASSET_EXTS = new Set([
  "mtl",
  "bin",
  "png",
  "jpg",
  "jpeg",
  "webp",
  "hdr",
  "exr",
  "tga",
  "bmp",
  "gif",
]);

const MAX_PARALLEL_FETCHES = 6;

function safeDecodeSegment(raw: string): string | null {
  try {
    const decoded = decodeURIComponent(raw);
    if (!decoded || decoded.includes("\0") || decoded.includes("\\")) {
      return null;
    }
    return decoded;
  } catch {
    return null;
  }
}

function slugSegment(raw: string): string {
  const cleaned = raw
    .replace(/[^a-zA-Z0-9_-]+/g, "_")
    .replace(/^_+|_+$/g, "");
  return cleaned || "resource";
}

function encodePosixSegments(relPath: string): string {
  return relPath
    .split("/")
    .filter((s) => s.length > 0)
    .map(encodeURIComponent)
    .join("/");
}

/**
 * Parses & normalizes any Gazebo Fuel model/world URI (including
 * `fuel.gazebosim.org`, legacy `fuel.ignitionrobotics.org`, and browser URLs
 * on `app.gazebosim.org` / `app.ignitionrobotics.org`).
 *
 * Returns `null` if the string is not a valid Gazebo Fuel URI.
 */
export function parseFuelUri(
  rawUri: string,
  proxyPrefix: string = "/api/fuel",
): FuelUriParts | null {
  if (typeof rawUri !== "string") return null;
  const trimmed = rawUri.trim();
  if (!trimmed || !/^https?:\/\//i.test(trimmed)) {
    return null;
  }

  let url: URL;
  try {
    url = new URL(trimmed);
  } catch {
    return null;
  }

  const host = url.hostname.toLowerCase();
  const isApiHost = FUEL_API_HOSTS.has(host);
  const isAppHost = FUEL_APP_HOSTS.has(host);
  if (!isApiHost && !isAppHost) {
    return null;
  }

  const rawSegments = url.pathname
    .split("/")
    .filter((s) => s.length > 0);

  let rawOwner = "";
  let rawType = "";
  let rawName = "";
  let rawVersion = "tip";
  let rawFileSegments: string[] = [];

  if (isApiHost) {
    // /1.0/<owner>/<models|worlds>/<name>[/<ver>[/files/<relPath...>]]
    if (rawSegments.length < 4 || rawSegments[0] !== "1.0") {
      return null;
    }
    rawOwner = rawSegments[1];
    rawType = rawSegments[2].toLowerCase();
    rawName = rawSegments[3];
    if (rawSegments.length >= 5) {
      if (rawSegments[4].toLowerCase() === "files") {
        rawVersion = "tip";
        rawFileSegments = rawSegments.slice(5);
      } else {
        rawVersion = rawSegments[4];
        if (
          rawSegments.length >= 6 &&
          rawSegments[5].toLowerCase() === "files"
        ) {
          rawFileSegments = rawSegments.slice(6);
        }
      }
    }
  } else {
    // /<owner>/fuel/<models|worlds>/<name>[/<ver>[/files/<relPath...>]]
    if (
      rawSegments.length < 4 ||
      rawSegments[1].toLowerCase() !== "fuel"
    ) {
      return null;
    }
    rawOwner = rawSegments[0];
    rawType = rawSegments[2].toLowerCase();
    rawName = rawSegments[3];
    if (rawSegments.length >= 5) {
      const candidateVer = rawSegments[4];
      if (/^(?:tip|\d+)$/i.test(candidateVer)) {
        rawVersion = candidateVer.toLowerCase();
        if (
          rawSegments.length >= 6 &&
          rawSegments[5].toLowerCase() === "files"
        ) {
          rawFileSegments = rawSegments.slice(6);
        }
      }
    }
  }

  if (rawType !== "models" && rawType !== "worlds") {
    return null;
  }

  const owner = safeDecodeSegment(rawOwner);
  const name = safeDecodeSegment(rawName);
  const version = safeDecodeSegment(rawVersion)?.toLowerCase() ?? "";
  if (
    !owner ||
    !name ||
    owner === ".." ||
    name === ".." ||
    owner.includes("/") ||
    name.includes("/") ||
    !/^(?:tip|\d+)$/.test(version)
  ) {
    return null;
  }

  let filePath: string | null = null;
  if (rawFileSegments.length > 0) {
    const decodedParts: string[] = [];
    for (const seg of rawFileSegments) {
      const dec = safeDecodeSegment(seg);
      if (!dec || dec === ".." || dec === ".") return null;
      decodedParts.push(dec);
    }
    filePath = normalizePosixPath(decodedParts.join("/"));
    if (!filePath) return null;
  }

  const cleanProxy = proxyPrefix.replace(/\/+$/, "") || "/api/fuel";
  const encOwner = encodeURIComponent(owner);
  const encName = encodeURIComponent(name);
  const proxyBaseUrl = `${cleanProxy}/1.0/${encOwner}/${rawType}/${encName}`;
  const versionSuffix = version !== "tip" ? `/${version}` : "";
  const fileSuffix = filePath
    ? `/${version}/files/${encodePosixSegments(filePath)}`
    : versionSuffix;
  const canonicalUri = `https://fuel.gazebosim.org/1.0/${encOwner}/${rawType}/${encName}${fileSuffix}`;
  const cacheKey = `${owner.toLowerCase()}/${rawType}/${name.toLowerCase()}/${version}`;
  const storagePrefix = `fuel/${slugSegment(owner)}/${slugSegment(name)}${
    version !== "tip" ? `_v${version}` : ""
  }`;

  return {
    owner,
    type: rawType,
    name,
    version,
    filePath,
    canonicalUri,
    proxyBaseUrl,
    cacheKey,
    storagePrefix,
  };
}

export function isFuelUri(rawUri: string): boolean {
  return parseFuelUri(rawUri) !== null;
}

// ---------------------------------------------------------------------------
// Fuel API Tree Flattening & Selective File Fetching
// ---------------------------------------------------------------------------

function flattenFuelFileTree(nodes: FuelTreeNode[] | undefined): string[] {
  const out: string[] = [];
  const walk = (list: FuelTreeNode[] | undefined) => {
    if (!Array.isArray(list)) return;
    for (const node of list) {
      if (!node || typeof node !== "object") continue;
      if (Array.isArray(node.children) && node.children.length > 0) {
        walk(node.children);
      } else if (typeof node.path === "string" && node.path.trim()) {
        const norm = normalizePosixPath(node.path);
        if (norm) out.push(norm);
      }
    }
  };
  walk(nodes);
  return out;
}

function shouldSkipFuelTreeEntry(relPath: string): boolean {
  const lower = relPath.toLowerCase();
  if (
    lower.startsWith("thumbnails/") ||
    lower.includes("/thumbnails/") ||
    lower.startsWith("__macosx/") ||
    lower.includes("/__macosx/") ||
    lower.startsWith(".git/") ||
    lower.includes("/.git/")
  ) {
    return true;
  }
  const base = lower.split("/").pop() || "";
  if (
    base === ".ds_store" ||
    base.startsWith("._") ||
    base.startsWith("readme") ||
    base.startsWith("license")
  ) {
    return true;
  }
  return false;
}

async function fetchFuelBytes(
  url: string,
  fetchFn: typeof fetch,
  label: string,
): Promise<Uint8Array> {
  const resp = await fetchFn(url, { method: "GET" });
  if (!resp || !resp.ok) {
    const status = resp ? `${resp.status} ${resp.statusText}` : "network error";
    throw new Error(`Fuel request failed (${status}) for ${label}`);
  }
  const ab = await resp.arrayBuffer();
  return new Uint8Array(ab);
}

async function fetchFuelJson(
  url: string,
  fetchFn: typeof fetch,
  label: string,
): Promise<any> {
  const resp = await fetchFn(url, { method: "GET" });
  if (!resp || !resp.ok) {
    const status = resp ? `${resp.status} ${resp.statusText}` : "network error";
    throw new Error(`Fuel metadata request failed (${status}) for ${label}`);
  }
  return resp.json();
}

async function runWithConcurrency<T>(
  items: T[],
  limit: number,
  worker: (item: T, index: number) => Promise<void>,
): Promise<void> {
  let cursor = 0;
  const count = Math.max(1, Math.min(limit, items.length));
  const workers: Promise<void>[] = [];
  for (let w = 0; w < count; w++) {
    workers.push(
      (async () => {
        while (cursor < items.length) {
          const idx = cursor++;
          await worker(items[idx], idx);
        }
      })(),
    );
  }
  await Promise.all(workers);
}

function pickPrimarySdfPath(
  allRelPaths: string[],
  configXml: string | null,
  configDir: string,
  resourceType: "models" | "worlds",
): string | null {
  const relSet = new Set(allRelPaths);
  const lowerMap = new Map<string, string>();
  for (const p of allRelPaths) lowerMap.set(p.toLowerCase(), p);

  if (configXml) {
    const matches = Array.from(configXml.matchAll(/<sdf[^>]*>([^<]+)<\/sdf>/gi));
    for (let i = matches.length - 1; i >= 0; i--) {
      const target = matches[i][1].trim();
      const joined = joinRelativePosix(configDir, target);
      if (joined && relSet.has(joined)) return joined;
      if (joined && lowerMap.has(joined.toLowerCase())) {
        return lowerMap.get(joined.toLowerCase())!;
      }
      const norm = normalizePosixPath(target);
      if (norm && relSet.has(norm)) return norm;
      if (norm && lowerMap.has(norm.toLowerCase())) {
        return lowerMap.get(norm.toLowerCase())!;
      }
    }
  }

  const sdfs = allRelPaths
    .filter((p) => extOf(p) === "sdf")
    .sort((a, b) => a.split("/").length - b.split("/").length || a.localeCompare(b));
  if (sdfs.length === 0) return null;

  if (resourceType === "models") {
    const exactModel = sdfs.find((p) => p.toLowerCase() === "model.sdf");
    if (exactModel) return exactModel;
    const nonLegacy = sdfs.find((p) => !/^model-\d/i.test(p.split("/").pop() || ""));
    if (nonLegacy) return nonLegacy;
  }
  return sdfs[0];
}

function collectReferencedTokensInSdf(sdfXml: string): {
  paths: Set<string>;
  basenames: Set<string>;
} {
  const paths = new Set<string>();
  const basenames = new Set<string>();
  const re =
    /<(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)\b[^>]*>([^<]+)<\//gi;
  let m: RegExpExecArray | null;
  while ((m = re.exec(sdfXml)) !== null) {
    const raw = m[1].trim();
    if (!raw) continue;
    let decoded = raw;
    try {
      decoded = decodeURIComponent(raw);
    } catch {
      decoded = raw;
    }
    const stripped = decoded
      .replace(/^(?:model|file|package):\/\//i, "")
      .replace(/\\/g, "/")
      .replace(/^\/+/, "")
      .toLowerCase();
    paths.add(stripped);
    const slash = stripped.indexOf("/");
    if (slash > 0) {
      paths.add(stripped.slice(slash + 1));
    }
    const base = stripped.split("/").pop() || "";
    if (base) basenames.add(base);
  }
  return { paths, basenames };
}

function selectFilesToDownload(
  allRelPaths: string[],
  primarySdfRelPath: string,
  primarySdfXml: string,
  resourceType: "models" | "worlds",
): string[] {
  const refs = collectReferencedTokensInSdf(primarySdfXml);
  const allMeshes = allRelPaths.filter((p) => MESH_EXTS.has(extOf(p)));
  const downloadAllMeshes = allMeshes.length <= 3;

  const selected: string[] = [];
  for (const rel of allRelPaths) {
    if (rel === primarySdfRelPath) continue;
    const ext = extOf(rel);
    const lower = rel.toLowerCase();
    const base = lower.split("/").pop() || "";

    if (MESH_EXTS.has(ext)) {
      if (downloadAllMeshes) {
        selected.push(rel);
        continue;
      }
      // Download mesh if referenced by suffix or basename in primary SDF.
      let referenced = refs.basenames.has(base);
      if (!referenced) {
        for (const token of refs.paths) {
          if (token === lower || token.endsWith("/" + lower) || lower.endsWith("/" + token)) {
            referenced = true;
            break;
          }
        }
      }
      if (referenced) {
        selected.push(rel);
      }
      continue;
    }

    if (SUPPORTING_ASSET_EXTS.has(ext)) {
      selected.push(rel);
      continue;
    }

    // For Fuel worlds, also download bundled nested model.sdf / model.config files.
    if (
      resourceType === "worlds" &&
      (ext === "sdf" || base === "model.config")
    ) {
      selected.push(rel);
    }
  }
  return selected;
}

/**
 * Fetches a Gazebo Fuel model or world via the COEP-safe `/api/fuel/*` proxy,
 * caching by `parsed.cacheKey` so duplicate `<include>`s download ONLY ONCE!
 */
export async function fetchFuelResource(
  parsed: FuelUriParts,
  ctx: FuelFetchContext,
): Promise<FetchedFuelResource> {
  const existing = ctx.cache.get(parsed.cacheKey);
  if (existing) {
    return existing;
  }

  const task = (async (): Promise<FetchedFuelResource> => {
    const label = `${parsed.owner}/${parsed.name}`;
    ctx.onProgress?.(`Fetching Fuel ${parsed.type === "worlds" ? "world" : "model"} "${parsed.name}"…`, label);

    const treeUrl = `${parsed.proxyBaseUrl}/${parsed.version}/files`;
    const treeJson = await fetchFuelJson(treeUrl, ctx.fetchFn, label);
    const resolvedVersion =
      treeJson && treeJson.version != null
        ? String(treeJson.version)
        : parsed.version;

    const rawRelPaths = flattenFuelFileTree(treeJson?.file_tree).filter(
      (p) => !shouldSkipFuelTreeEntry(p),
    );
    if (rawRelPaths.length === 0) {
      throw new Error(`Gazebo Fuel resource "${label}" returned an empty file list.`);
    }

    const fileUrl = (relPath: string) =>
      `${parsed.proxyBaseUrl}/${encodeURIComponent(resolvedVersion)}/files/${encodePosixSegments(relPath)}`;

    // Fetch model.config / world.config first when present to pick the exact newest <sdf>.
    const configRel = rawRelPaths.find((p) => {
      const low = p.toLowerCase();
      return low === "model.config" || low === "world.config";
    });
    let configXml: string | null = null;
    const decoder = new TextDecoder("utf-8");
    if (configRel) {
      try {
        const cfgBytes = await fetchFuelBytes(
          fileUrl(configRel),
          ctx.fetchFn,
          `${label}/${configRel}`,
        );
        ctx.files.set(`${parsed.storagePrefix}/${configRel}`, cfgBytes);
        configXml = decoder.decode(cfgBytes);
      } catch {
        // Optional config; fall back to heuristic SDF selection.
      }
    }

    const primarySdfRelPath = pickPrimarySdfPath(
      rawRelPaths,
      configXml,
      configRel ? dirnamePosix(configRel) : "",
      parsed.type,
    );
    if (!primarySdfRelPath) {
      throw new Error(
        `No .sdf file found inside Gazebo Fuel ${parsed.type === "worlds" ? "world" : "model"} "${label}".`,
      );
    }

    const primarySdfBytes = await fetchFuelBytes(
      fileUrl(primarySdfRelPath),
      ctx.fetchFn,
      `${label}/${primarySdfRelPath}`,
    );
    const primarySdfPath = `${parsed.storagePrefix}/${primarySdfRelPath}`;
    ctx.files.set(primarySdfPath, primarySdfBytes);
    const primarySdfXml = decoder.decode(primarySdfBytes);

    const toDownload = selectFilesToDownload(
      rawRelPaths,
      primarySdfRelPath,
      primarySdfXml,
      parsed.type,
    );

    const localRelPaths = new Set<string>([primarySdfRelPath]);
    if (configRel) localRelPaths.add(configRel);

    let doneFiles = 0;
    await runWithConcurrency(toDownload, MAX_PARALLEL_FETCHES, async (relPath) => {
      try {
        const bytes = await fetchFuelBytes(
          fileUrl(relPath),
          ctx.fetchFn,
          `${label}/${relPath}`,
        );
        ctx.files.set(`${parsed.storagePrefix}/${relPath}`, bytes);
        localRelPaths.add(relPath);
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        ctx.warnings.push(`Skipped optional Fuel asset "${label}/${relPath}": ${msg}`);
      } finally {
        doneFiles++;
        ctx.onProgress?.(
          `Downloading "${parsed.name}" (${doneFiles}/${toDownload.length} files)…`,
          relPath,
        );
      }
    });

    if (parsed.type === "models") {
      ctx.fetchedModels.push(`${parsed.owner}/${parsed.name}`);
    }

    return {
      parsed,
      resolvedVersion,
      storagePrefix: parsed.storagePrefix,
      primarySdfRelPath,
      primarySdfPath,
      primarySdfXml,
      localRelPaths,
      downloadedCount: localRelPaths.size,
    };
  })();

  ctx.cache.set(parsed.cacheKey, task);
  return task;
}

// ---------------------------------------------------------------------------
// Scoped URI Rewriting Inside Each Fuel Resource
// ---------------------------------------------------------------------------

function resolveRelPathWithinFuelModel(
  rawUri: string,
  sdfRelDir: string,
  localRelPaths: Set<string>,
  ownerModel: FuelUriParts,
): string | null {
  const trimmed = rawUri.trim();
  if (!trimmed || trimmed.startsWith("data:") || trimmed.startsWith("/__gz_virtual/")) {
    return null;
  }

  // Direct Fuel file URL pointing to THIS model
  if (/^https?:\/\//i.test(trimmed)) {
    const parsedFile = parseFuelUri(trimmed);
    if (
      parsedFile &&
      parsedFile.filePath &&
      parsedFile.owner.toLowerCase() === ownerModel.owner.toLowerCase() &&
      parsedFile.name.toLowerCase() === ownerModel.name.toLowerCase()
    ) {
      if (localRelPaths.has(parsedFile.filePath)) {
        return parsedFile.filePath;
      }
      const lowerTarget = parsedFile.filePath.toLowerCase();
      for (const rel of localRelPaths) {
        if (rel.toLowerCase() === lowerTarget) return rel;
      }
    }
    return null;
  }

  // Skip Gazebo Ogre script URIs like `file://media/materials/scripts/gazebo.material`
  if (/^file:\/\/media\//i.test(trimmed)) {
    return null;
  }

  let decoded = trimmed;
  try {
    decoded = decodeURIComponent(trimmed);
  } catch {
    decoded = trimmed;
  }

  const lowerLookup = new Map<string, string>();
  for (const rel of localRelPaths) {
    lowerLookup.set(rel.toLowerCase(), rel);
  }

  const hasScheme = /^(?:model|package|file):\/\//i.test(decoded);
  const stripped = decoded
    .replace(/^(?:model|package|file):\/\//i, "")
    .replace(/\\/g, "/")
    .replace(/^\/+/, "");
  if (!stripped) return null;

  const candidates: string[] = [];
  if (!hasScheme && sdfRelDir) {
    const joined = joinRelativePosix(sdfRelDir, stripped);
    if (joined) candidates.push(joined);
  }
  const norm = normalizePosixPath(stripped);
  if (norm) candidates.push(norm);

  // For `model://<legacy_model_slug>/<rest>`, prioritize `<rest>` inside THIS model!
  if (hasScheme && norm) {
    const slashIdx = norm.indexOf("/");
    if (slashIdx > 0) {
      const rest = norm.slice(slashIdx + 1);
      if (rest) candidates.unshift(rest);
    }
  }

  // 1. Exact (or case-insensitive exact) match inside this model
  for (const c of candidates) {
    if (localRelPaths.has(c)) return c;
    const ci = lowerLookup.get(c.toLowerCase());
    if (ci) return ci;
  }

  // 2. Suffix match inside this model
  for (const c of candidates) {
    const lc = c.toLowerCase();
    for (const rel of localRelPaths) {
      if (rel.toLowerCase().endsWith("/" + lc)) {
        return rel;
      }
    }
  }

  // 3. Unique basename match strictly scoped to THIS model
  const baseName = (stripped.split("/").pop() || "").toLowerCase();
  if (baseName) {
    const hits: string[] = [];
    for (const rel of localRelPaths) {
      if ((rel.split("/").pop() || "").toLowerCase() === baseName) {
        hits.push(rel);
      }
    }
    if (hits.length === 1) {
      return hits[0];
    }
  }

  return null;
}

/**
 * Rewrites relative, `model://`, and self-pointing Fuel URLs inside a fetched
 * Fuel resource's SDF so every mesh/texture points to `${storagePrefix}/${rel}`.
 */
export function rewriteFuelResourceUrisInXml(
  xml: string,
  resource: FetchedFuelResource,
): string {
  const sdfRelDir = dirnamePosix(resource.primarySdfRelPath);
  return xml.replace(
    /(<(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)\b[^>]*>)([^<]+)(<\/(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)>)/gi,
    (full, openTag, rawVal, closeTag) => {
      const trimmed = rawVal.trim();
      const matchedRel = resolveRelPathWithinFuelModel(
        trimmed,
        sdfRelDir,
        resource.localRelPaths,
        resource.parsed,
      );
      if (matchedRel) {
        return `${openTag}${resource.storagePrefix}/${matchedRel}${closeTag}`;
      }
      return full;
    },
  );
}

// ---------------------------------------------------------------------------
// Unified Async Recursive `<include>` Expander (Local Zip + Remote Fuel)
// ---------------------------------------------------------------------------

export type LocalModelSdfFinder = (
  includeUri: string,
  baseDir: string,
  files: Map<string, Uint8Array>,
) => string | null;

/**
 * Downloads any standalone direct Fuel file URLs embedded in `<uri>` / `<*_map>`
 * tags (e.g. `https://fuel.gazebosim.org/1.0/owner/models/foo/1/files/meshes/bar.dae`)
 * and rewrites them to local `fuel/...` paths in `ctx.files`.
 */
async function resolveDirectFuelFileUrisAsync(
  xml: string,
  ctx: FuelFetchContext,
  baseDir: string = "",
): Promise<string> {
  const uriTagRe =
    /(<(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)\b[^>]*>)([^<]+)(<\/(?:uri|albedo_map|normal_map|roughness_map|metalness_map|emissive_map|environment_map|diffuse_map|specular_map)>)/gi;

  const directFileUrls = new Map<string, FuelUriParts>();
  let m: RegExpExecArray | null;
  while ((m = uriTagRe.exec(xml)) !== null) {
    const trimmed = m[2].trim();
    const parsed = parseFuelUri(trimmed, ctx.proxyPrefix);
    if (parsed && parsed.filePath) {
      directFileUrls.set(trimmed, parsed);
    }
  }
  if (directFileUrls.size === 0) return xml;

  const rewrittenByRaw = new Map<string, string>();
  const remoteToFetch: Array<[string, FuelUriParts]> = [];

  for (const [raw, parsed] of directFileUrls.entries()) {
    // Prefer matching local archive file first (e.g. uploaded Spot zip bundling
    // `meshes/body.dae` + `meshes/spot_mat.png` while its SDF cites a legacy
    // `fuel.ignitionrobotics.org/.../files/meshes/body.dae` URI). This avoids
    // redundant Fuel downloads and preserves co-located local textures!
    const localMatch = parsed.filePath
      ? resolvePathInFileMap(parsed.filePath, baseDir, ctx.files)
      : null;
    if (localMatch && !localMatch.startsWith("fuel/")) {
      rewrittenByRaw.set(raw, localMatch);
      continue;
    }
    remoteToFetch.push([raw, parsed]);
  }

  await runWithConcurrency(remoteToFetch, MAX_PARALLEL_FETCHES, async ([raw, parsed]) => {
    const destPath = `${parsed.storagePrefix}/${parsed.filePath}`;
    if (!ctx.files.has(destPath)) {
      const fetchUrl = `${parsed.proxyBaseUrl}/${encodeURIComponent(parsed.version)}/files/${encodePosixSegments(parsed.filePath!)}`;
      try {
        const bytes = await fetchFuelBytes(fetchUrl, ctx.fetchFn, raw);
        ctx.files.set(destPath, bytes);
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        ctx.warnings.push(`Failed to fetch direct Fuel file "${raw}": ${msg}`);
        return;
      }
    }
    rewrittenByRaw.set(raw, destPath);
  });

  if (rewrittenByRaw.size === 0) return xml;
  return xml.replace(uriTagRe, (full, openTag, rawVal, closeTag) => {
    const hit = rewrittenByRaw.get(rawVal.trim());
    return hit ? `${openTag}${hit}${closeTag}` : full;
  });
}

function extractEntityNameAttr(entityXml: string): string | null {
  const m = entityXml.match(/<(?:model|light|actor)\b[^>]*\bname\s*=\s*["']([^"']+)["']/i);
  return m && m[1] ? m[1].trim() : null;
}

/**
 * Recursively expands `<include><uri>...</uri></include>` tags supporting BOTH:
 *  1. Remote Gazebo Fuel URIs (`fuel.gazebosim.org`, `fuel.ignitionrobotics.org`,
 *     `app.gazebosim.org`) — fetched & deduplicated via `ctx.cache`!
 *  2. Local `.zip` / bundled world models via `findLocalModelSdf`.
 *
 * Preserves `<name>`, `<pose>`, and `<static>` overrides, and handles `<model>`,
 * `<light>` (e.g. `OpenRobotics/models/Sun`), and `<actor>` includes cleanly.
 */
export async function expandIncludesWithFuelAsync(
  sdfXml: string,
  baseDir: string,
  ctx: FuelFetchContext,
  findLocalModelSdf?: LocalModelSdfFinder,
  depth: number = 0,
  usedNames: Set<string> = new Set(),
  seenFuelKeys: Set<string> = new Set(),
): Promise<string> {
  if (depth > 4) {
    ctx.warnings.push("Stopped recursive <include> expansion at max depth 4.");
    return sdfXml;
  }

  // Strip XML comments before scanning for `<include>` so commented-out
  // includes (e.g. Fuel `Jetty World`) are never expanded or corrupted by
  // comments inside included model SDFs.
  const cleanSdfXml = stripXmlComments(sdfXml);

  const includeRe = /<include\b[^>]*>[\s\S]*?<\/include>/gi;
  const matches: Array<{ start: number; end: number; block: string }> = [];
  let m: RegExpExecArray | null;
  while ((m = includeRe.exec(cleanSdfXml)) !== null) {
    matches.push({ start: m.index, end: m.index + m[0].length, block: m[0] });
  }
  if (matches.length === 0) {
    return depth === 0 ? resolveDirectFuelFileUrisAsync(cleanSdfXml, ctx, baseDir) : cleanSdfXml;
  }

  // Prefetch all unique Fuel includes at this level in bounded parallel batches
  // so multi-model worlds (e.g. Tugbot in Warehouse) download super fast!
  const uniqueFuelParses = new Map<string, FuelUriParts>();
  for (const item of matches) {
    const uriMatch = item.block.match(/<uri\b[^>]*>([^<]+)<\/uri>/i);
    if (!uriMatch) continue;
    const parsed = parseFuelUri(uriMatch[1].trim(), ctx.proxyPrefix);
    if (parsed && !uniqueFuelParses.has(parsed.cacheKey)) {
      uniqueFuelParses.set(parsed.cacheKey, parsed);
    }
  }
  if (uniqueFuelParses.size > 0) {
    const uniqueList = Array.from(uniqueFuelParses.values());
    await runWithConcurrency(uniqueList, 3, async (parsed) => {
      try {
        await fetchFuelResource(parsed, ctx);
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        ctx.warnings.push(`Failed to fetch Fuel include "${parsed.canonicalUri}": ${msg}`);
      }
    });
  }

  const decoder = new TextDecoder("utf-8");
  const pieces: string[] = [];
  let lastIndex = 0;

  for (const item of matches) {
    pieces.push(cleanSdfXml.slice(lastIndex, item.start));
    lastIndex = item.end;

    const uriMatch = item.block.match(/<uri\b[^>]*>([^<]+)<\/uri>/i);
    if (!uriMatch) {
      ctx.warnings.push("Skipped <include> block missing <uri>.");
      continue;
    }

    const rawUri = uriMatch[1].trim();
    const nameMatch = item.block.match(/<name\b[^>]*>([^<]+)<\/name>/i);
    const poseMatch = item.block.match(/<pose\b[^>]*>([^<]+)<\/pose>/i);
    const staticMatch = item.block.match(/<static\b[^>]*>([^<]+)<\/static>/i);
    let overrideName = nameMatch ? nameMatch[1].trim() : null;
    const overridePose = poseMatch ? poseMatch[1].trim() : null;
    const overrideStatic = staticMatch ? staticMatch[1].trim() : null;

    let nestedDir = "";
    let entityXml = "";
    let entityTag = "model";

    const fuelParsed = parseFuelUri(rawUri, ctx.proxyPrefix);
    if (fuelParsed) {
      let fetched: FetchedFuelResource;
      try {
        fetched = await fetchFuelResource(fuelParsed, ctx);
      } catch {
        // Warning already recorded during prefetch
        continue;
      }
      if (seenFuelKeys.has(fuelParsed.cacheKey)) {
        ctx.dedupHits++;
      } else {
        seenFuelKeys.add(fuelParsed.cacheKey);
      }

      const extracted = extractFirstBalancedElement(fetched.primarySdfXml, [
        "model",
        "light",
        "actor",
      ]);
      if (!extracted) {
        ctx.warnings.push(
          `Included Fuel resource "${fuelParsed.owner}/${fuelParsed.name}" contains no <model> or <light> tag.`,
        );
        continue;
      }
      entityTag = extracted.tagName;
      entityXml = rewriteFuelResourceUrisInXml(extracted.xml, fetched);
      nestedDir = dirnamePosix(fetched.primarySdfPath);
    } else if (findLocalModelSdf) {
      const localSdfPath = findLocalModelSdf(rawUri, baseDir, ctx.files);
      if (!localSdfPath) {
        ctx.warnings.push(`Unresolved <include> URI skipped: ${rawUri}`);
        continue;
      }
      nestedDir = dirnamePosix(localSdfPath);
      const localXml = decoder.decode(ctx.files.get(localSdfPath)!);
      const extracted = extractFirstBalancedElement(localXml, [
        "model",
        "light",
        "actor",
      ]);
      if (!extracted) {
        ctx.warnings.push(
          `Included SDF "${localSdfPath}" contains no <model> or <light> tag.`,
        );
        continue;
      }
      entityTag = extracted.tagName;
      entityXml = rewriteRelativeUrisInXml(extracted.xml, nestedDir, ctx.files);
    } else {
      ctx.warnings.push(`Unresolved <include> URI skipped: ${rawUri}`);
      continue;
    }

    // Deduplicate colliding entity names when repeated includes omit `<name>`.
    const baseEntityName = overrideName || extractEntityNameAttr(entityXml);
    if (baseEntityName) {
      const key = `${entityTag}:${baseEntityName}`;
      if (!overrideName && usedNames.has(key)) {
        let suffix = 2;
        while (usedNames.has(`${entityTag}:${baseEntityName}_${suffix}`)) {
          suffix++;
        }
        overrideName = `${baseEntityName}_${suffix}`;
        usedNames.add(`${entityTag}:${overrideName}`);
      } else {
        usedNames.add(key);
      }
    }

    entityXml = applyIncludeOverridesToEntity(
      entityXml,
      entityTag,
      overrideName,
      overridePose,
      overrideStatic,
    );

    const expandedChild = await expandIncludesWithFuelAsync(
      entityXml,
      nestedDir,
      ctx,
      findLocalModelSdf,
      depth + 1,
      usedNames,
      seenFuelKeys,
    );
    pieces.push(expandedChild);
  }

  pieces.push(cleanSdfXml.slice(lastIndex));
  const combined = pieces.join("");
  return depth === 0 ? resolveDirectFuelFileUrisAsync(combined, ctx, baseDir) : combined;
}

// ---------------------------------------------------------------------------
// Public Main Entry: `loadFuelWorld(fuelUri, options)`
// ---------------------------------------------------------------------------

/**
 * Loads a live Gazebo Fuel model or world directly in the browser via the
 * COEP-safe `/api/fuel/*` proxy, recursively expanding & deduplicating any
 * nested Fuel `<include>` models, converting Collada `.dae`/`.obj` meshes to
 * binary `.glb`, replacing `.dae`/`.glb` colliders with scaled AABB `<box>`
 * colliders, and registering all assets in `/__gz_virtual/` for BOTH Filament
 * WebGL2 and Bevy WebGPU.
 */
export async function loadFuelWorld(
  rawFuelUri: string,
  options: FuelWorldLoadOptions = {},
): Promise<LoadedFuelWorld> {
  const proxyPrefix = options.proxyPrefix ?? "/api/fuel";
  const parsed = parseFuelUri(rawFuelUri, proxyPrefix);
  if (!parsed) {
    throw new Error(
      `Unsupported Gazebo Fuel URI: "${rawFuelUri}". Expected https://fuel.gazebosim.org/1.0/<owner>/<models|worlds>/<name> or https://app.gazebosim.org/<owner>/fuel/<models|worlds>/<name>.`,
    );
  }

  const fetchFn =
    options.fetchFn ??
    (typeof fetch === "function" ? fetch.bind(globalThis) : null);
  if (!fetchFn) {
    throw new Error("Global fetch() is unavailable; cannot fetch Gazebo Fuel resources.");
  }

  const ctx: FuelFetchContext = {
    proxyPrefix,
    fetchFn,
    onProgress: options.onProgress,
    warnings: [],
    files: new Map<string, Uint8Array>(),
    cache: new Map<string, Promise<FetchedFuelResource>>(),
    fetchedModels: [],
    dedupHits: 0,
  };

  const rootRes = await fetchFuelResource(parsed, ctx);
  const rewrittenRoot = rewriteFuelResourceUrisInXml(
    rootRes.primarySdfXml,
    rootRes,
  );

  let worldName = sanitizeWorldName(parsed.name);
  let worldXml = rewrittenRoot;
  let autoWrappedModel = false;

  if (parsed.type === "worlds" && /<world\b/i.test(rewrittenRoot)) {
    const wm = rewrittenRoot.match(/<world\b[^>]*\bname\s*=\s*["']([^"']+)["']/i);
    if (wm && wm[1] && wm[1].trim().toLowerCase() !== "default") {
      worldName = wm[1].trim();
    } else {
      worldName = sanitizeWorldName(parsed.name);
    }
  } else if (/<world\b/i.test(rewrittenRoot)) {
    const wm = rewrittenRoot.match(/<world\b[^>]*\bname\s*=\s*["']([^"']+)["']/i);
    if (wm && wm[1]) worldName = wm[1].trim();
  } else {
    const wrapped = wrapStandaloneModelInWorld(rewrittenRoot, parsed.name);
    worldName = wrapped.worldName;
    worldXml = wrapped.worldXml;
    autoWrappedModel = true;
  }

  const rootDir = dirnamePosix(rootRes.primarySdfPath);
  options.onProgress?.(`Expanding Fuel <include> models for "${parsed.name}"…`, parsed.canonicalUri);

  const expandedXml = await expandIncludesWithFuelAsync(
    worldXml,
    rootDir,
    ctx,
  );

  const finalized = await finalizeSdfWorldAssets({
    worldName,
    expandedXml,
    rootDir,
    files: ctx.files,
    warnings: ctx.warnings,
    autoWrappedModel,
    converterModuleUrl: options.converterModuleUrl,
    meshConverter: options.meshConverter,
    onProgress: options.onProgress,
  });

  return {
    ...finalized,
    fuelUri: parsed.canonicalUri,
    resourceType: parsed.type,
    fetchedModels: ctx.fetchedModels,
    deduplicatedIncludes: ctx.dedupHits,
  };
}
