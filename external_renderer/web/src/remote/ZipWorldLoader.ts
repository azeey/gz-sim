/**
 * Client-side zipped SDF + assets loader for Serverless Gazebo.
 *
 * Supports:
 *  - Zero-dependency ZIP extraction (Store method 0 + Deflate method 8 via
 *    browser native `DecompressionStream("deflate-raw")`, with Node `zlib`
 *    fallback in Jest/Node environments).
 *  - World `.sdf` discovery OR auto-wrapping standalone `model.sdf` zips into
 *    a studio `<world>` with ground plane + sun light.
 *  - Unified recursive `<include>` expansion supporting BOTH nested local
 *    `model://...` directories inside the zip AND remote Gazebo Fuel URIs
 *    (`fuel.gazebosim.org`, `fuel.ignitionrobotics.org`, `app.gazebosim.org`)!
 *  - Lazy-loaded Three.js Collada (`.dae`) & Wavefront (`.obj` + `.mtl`) ->
 *    `.glb` conversion with exact Gazebo Z-up AABB `<box>` collision fallback.
 *  - Multi-file `.gltf` `.bin`/texture URI rewriting and in-memory virtual
 *    asset registration (`/__gz_virtual/<id>/...`) working seamlessly in both
 *    Bevy WebGPU and Filament WebGL2 with zero backend uploads.
 */

import {
  expandIncludesWithFuelAsync,
  FetchedFuelResource,
  FuelFetchContext,
} from "./FuelWorldLoader";
import {
  applyIncludeOverridesToEntity,
  ConvertedMeshResult,
  dirnamePosix,
  extOf,
  extractFirstBalancedElement,
  finalizeSdfWorldAssets,
  GazeboAabb,
  LoadedCustomWorld,
  MeshConverterFn,
  normalizePosixPath,
  resolvePathInFileMap,
  rewriteRelativeUrisInXml,
  sanitizeWorldName,
  stripXmlComments,
  wrapStandaloneModelInWorld,
} from "./SdfAssetPipeline";

export { ConvertedMeshResult, GazeboAabb, MeshConverterFn };

export interface ZipWorldLoadOptions {
  /** Override URL for the lazy-loaded Three.js converter ES module. */
  converterModuleUrl?: string;
  /** Optional injected mesh converter (primarily for unit tests). */
  meshConverter?: MeshConverterFn;
  /** Base path for COEP-safe Fuel proxy when zip contains Fuel `<include>`s. Defaults to `"/api/fuel"`. */
  proxyPrefix?: string;
  /** Optional fetch implementation override (for Fuel `<include>`s in unit tests). */
  fetchFn?: typeof fetch;
  /** Progress callback while extracting/fetching/converting meshes. */
  onProgress?: (stage: string, detail?: string) => void;
  /** Original archive filename (used for fallback world naming). */
  fileName?: string;
}

export interface LoadedZipWorld extends LoadedCustomWorld {
  fetchedFuelModels?: string[];
}

// ---------------------------------------------------------------------------
// 1. Zero-Dependency ZIP Reader (Method 0 Store + Method 8 Deflate)
// ---------------------------------------------------------------------------

async function inflateRawBytes(compressed: Uint8Array): Promise<Uint8Array> {
  if (typeof DecompressionStream !== "undefined") {
    const copy = new Uint8Array(compressed.byteLength);
    copy.set(compressed);
    const ds = new DecompressionStream("deflate-raw");
    const stream = new Blob([copy.buffer]).stream().pipeThrough(ds);
    const outAb = await new Response(stream).arrayBuffer();
    return new Uint8Array(outAb);
  }

  // Fallback for Node/Jest runtimes where global DecompressionStream may be absent.
  const g = globalThis as Record<string, any>;
  if (typeof g.process !== "undefined" && g.process?.versions?.node) {
    // Use indirect require so browser bundlers never pull Node builtins.
    const req = Function("return typeof require === 'function' ? require : null")();
    if (req) {
      const zlib = req("zlib");
      const out = zlib.inflateRawSync(Buffer.from(compressed));
      return new Uint8Array(out.buffer, out.byteOffset, out.byteLength);
    }
  }

  throw new Error(
    "This browser does not support DecompressionStream('deflate-raw') required to extract compressed .zip files.",
  );
}

/**
 * Extracts all regular files from a standard ZIP archive into a Map keyed by
 * clean POSIX paths (skipping `__MACOSX/`, `.DS_Store`, and rejecting `..`).
 */
export async function extractZipEntries(
  input: ArrayBuffer | Uint8Array,
): Promise<Map<string, Uint8Array>> {
  const bytes =
    input instanceof Uint8Array
      ? input
      : new Uint8Array(input);
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);

  if (bytes.byteLength < 22) {
    throw new Error("Invalid .zip archive: file is too small.");
  }

  // Locate End of Central Directory (EOCD) signature 0x06054b50
  const minEocd = Math.max(0, bytes.byteLength - 65557);
  let eocdOffset = -1;
  for (let i = bytes.byteLength - 22; i >= minEocd; i--) {
    if (dv.getUint32(i, true) === 0x06054b50) {
      eocdOffset = i;
      break;
    }
  }
  if (eocdOffset < 0) {
    throw new Error("Invalid .zip archive: End of Central Directory not found.");
  }

  const totalEntries = dv.getUint16(eocdOffset + 10, true);
  const cdSize = dv.getUint32(eocdOffset + 12, true);
  const cdOffset = dv.getUint32(eocdOffset + 16, true);
  if (cdOffset + cdSize > bytes.byteLength) {
    throw new Error("Invalid .zip archive: Central Directory is out of bounds.");
  }

  const decoder = new TextDecoder("utf-8");
  const files = new Map<string, Uint8Array>();
  let pos = cdOffset;

  for (let idx = 0; idx < totalEntries; idx++) {
    if (pos + 46 > bytes.byteLength || dv.getUint32(pos, true) !== 0x02014b50) {
      throw new Error(`Invalid .zip archive: bad Central Directory entry #${idx}.`);
    }
    const method = dv.getUint16(pos + 10, true);
    const compressedSize = dv.getUint32(pos + 20, true);
    const nameLen = dv.getUint16(pos + 28, true);
    const extraLen = dv.getUint16(pos + 30, true);
    const commentLen = dv.getUint16(pos + 32, true);
    const localHdrOff = dv.getUint32(pos + 42, true);

    const rawName = decoder.decode(bytes.subarray(pos + 46, pos + 46 + nameLen));
    pos += 46 + nameLen + extraLen + commentLen;

    // Skip directories and macOS resource forks.
    if (rawName.endsWith("/") || rawName.endsWith("\\")) continue;
    const normName = normalizePosixPath(rawName);
    if (!normName) continue;
    if (
      normName.startsWith("__MACOSX/") ||
      normName.includes("/__MACOSX/") ||
      normName.endsWith("/.DS_Store") ||
      normName === ".DS_Store" ||
      (normName.split("/").pop() || "").startsWith("._")
    ) {
      continue;
    }

    if (
      localHdrOff + 30 > bytes.byteLength ||
      dv.getUint32(localHdrOff, true) !== 0x04034b50
    ) {
      throw new Error(`Invalid .zip archive: bad local header for ${normName}.`);
    }
    const lfhNameLen = dv.getUint16(localHdrOff + 26, true);
    const lfhExtraLen = dv.getUint16(localHdrOff + 28, true);
    const dataStart = localHdrOff + 30 + lfhNameLen + lfhExtraLen;
    if (dataStart + compressedSize > bytes.byteLength) {
      throw new Error(`Invalid .zip archive: truncated data for ${normName}.`);
    }

    const compressedSlice = bytes.subarray(dataStart, dataStart + compressedSize);
    let data: Uint8Array;
    if (method === 0) {
      data = new Uint8Array(compressedSlice.byteLength);
      data.set(compressedSlice);
    } else if (method === 8) {
      data = await inflateRawBytes(compressedSlice);
    } else {
      throw new Error(
        `Unsupported ZIP compression method (${method}) for ${normName}. Use standard Deflate or Store.`,
      );
    }
    files.set(normName, data);
  }

  return files;
}

// ---------------------------------------------------------------------------
// 2. Local Zip Model Discovery & Synchronous Local `<include>` Expander
// ---------------------------------------------------------------------------

function findModelSdfInZip(
  includeUri: string,
  baseDir: string,
  files: Map<string, Uint8Array>,
): string | null {
  const stripped = includeUri
    .trim()
    .replace(/^(?:file|model|package):\/\//i, "")
    .replace(/\\/g, "/")
    .replace(/^\/+|\/+$/g, "");
  if (!stripped) return null;

  if (stripped.toLowerCase().endsWith(".sdf")) {
    return resolvePathInFileMap(stripped, baseDir, files);
  }

  const configPath = resolvePathInFileMap(`${stripped}/model.config`, baseDir, files);
  if (configPath) {
    const cfgDir = dirnamePosix(configPath);
    const cfgXml = new TextDecoder("utf-8").decode(files.get(configPath)!);
    const sdfMatches = Array.from(cfgXml.matchAll(/<sdf[^>]*>([^<]+)<\/sdf>/gi));
    if (sdfMatches.length > 0) {
      const targetSdf = sdfMatches[sdfMatches.length - 1][1].trim();
      const hit = resolvePathInFileMap(targetSdf, cfgDir, files);
      if (hit) return hit;
    }
  }

  const directModelSdf = resolvePathInFileMap(`${stripped}/model.sdf`, baseDir, files);
  if (directModelSdf) return directModelSdf;

  const lowerSuffix = `/${stripped.toLowerCase()}/`;
  const lowerPrefix = `${stripped.toLowerCase()}/`;
  for (const k of files.keys()) {
    const lk = k.toLowerCase();
    if (!lk.endsWith(".sdf")) continue;
    if (lk.startsWith(lowerPrefix) || lk.includes(lowerSuffix)) {
      return k;
    }
  }

  return null;
}

/**
 * Synchronous local-only `<include><uri>model://...</uri></include>` expander
 * against nested `model.sdf` files in an extracted zip archive (preserved for
 * direct synchronous callers and unit tests).
 */
export function expandSdfIncludes(
  sdfXml: string,
  baseDir: string,
  files: Map<string, Uint8Array>,
  warnings: string[],
  depth: number = 0,
): string {
  if (depth > 4) {
    warnings.push("Stopped recursive <include> expansion at max depth 4.");
    return sdfXml;
  }

  const decoder = new TextDecoder("utf-8");
  const cleanXml = stripXmlComments(sdfXml);
  return cleanXml.replace(/<include\b[^>]*>[\s\S]*?<\/include>/gi, (block) => {
    const uriMatch = block.match(/<uri\b[^>]*>([^<]+)<\/uri>/i);
    if (!uriMatch) {
      warnings.push("Skipped <include> block missing <uri>.");
      return "";
    }
    const uri = uriMatch[1].trim();
    const nameMatch = block.match(/<name\b[^>]*>([^<]+)<\/name>/i);
    const poseMatch = block.match(/<pose\b[^>]*>([^<]+)<\/pose>/i);
    const staticMatch = block.match(/<static\b[^>]*>([^<]+)<\/static>/i);

    const modelSdfPath = findModelSdfInZip(uri, baseDir, files);
    if (!modelSdfPath) {
      warnings.push(`Unresolved <include> URI skipped: ${uri}`);
      return "";
    }

    const nestedDir = dirnamePosix(modelSdfPath);
    const nestedXml = decoder.decode(files.get(modelSdfPath)!);
    const extracted = extractFirstBalancedElement(nestedXml, [
      "model",
      "light",
      "actor",
    ]);
    if (!extracted) {
      warnings.push(`Included SDF "${modelSdfPath}" contains no <model> tag.`);
      return "";
    }

    let entityXml = rewriteRelativeUrisInXml(extracted.xml, nestedDir, files);
    entityXml = applyIncludeOverridesToEntity(
      entityXml,
      extracted.tagName,
      nameMatch ? nameMatch[1].trim() : null,
      poseMatch ? poseMatch[1].trim() : null,
      staticMatch ? staticMatch[1].trim() : null,
    );

    return expandSdfIncludes(entityXml, nestedDir, files, warnings, depth + 1);
  });
}

// ---------------------------------------------------------------------------
// 3. Public Main Entry: `loadZippedWorld(buffer, options)`
// ---------------------------------------------------------------------------

/**
 * Extracts a client-side `.zip` containing an SDF world (or standalone
 * `model.sdf`) + meshes/textures, recursively expands BOTH local zip models AND
 * remote Gazebo Fuel `<include>`s, converts `.dae`/`.obj` visual meshes to
 * binary `.glb`, replaces non-MuJoCo `.dae`/`.glb` collision meshes with exact
 * AABB `<box>` colliders, registers all virtual assets under `/__gz_virtual/`,
 * and returns a `LoadedZipWorld` ready for `ServerlessGazebo.loadCustomWorld`.
 */
export async function loadZippedWorld(
  zipBuffer: ArrayBuffer | Uint8Array,
  options: ZipWorldLoadOptions = {},
): Promise<LoadedZipWorld> {
  const warnings: string[] = [];
  options.onProgress?.("Extracting .zip archive…");

  const files = await extractZipEntries(zipBuffer);
  if (files.size === 0) {
    throw new Error("The uploaded .zip archive is empty.");
  }

  // 1. Locate root world .sdf (or auto-wrap standalone model.sdf).
  const sdfPaths = Array.from(files.keys())
    .filter((p) => extOf(p) === "sdf")
    .sort((a, b) => a.split("/").length - b.split("/").length || a.localeCompare(b));
  if (sdfPaths.length === 0) {
    throw new Error(
      "No .sdf file found inside the uploaded .zip archive. Include a world .sdf or model.sdf.",
    );
  }

  const decoder = new TextDecoder("utf-8");
  let rootSdfPath = "";
  let rootSdfXml = "";
  let worldName = sanitizeWorldName(options.fileName || "uploaded_world");
  let autoWrappedModel = false;

  for (const p of sdfPaths) {
    const txt = decoder.decode(files.get(p)!);
    if (/<world\b/i.test(txt)) {
      rootSdfPath = p;
      rootSdfXml = txt;
      const wm = txt.match(/<world\b[^>]*\bname\s*=\s*["']([^"']+)["']/i);
      if (wm && wm[1]) worldName = wm[1].trim();
      break;
    }
  }

  if (!rootSdfPath) {
    for (const p of sdfPaths) {
      const txt = decoder.decode(files.get(p)!);
      if (/<model\b/i.test(txt)) {
        rootSdfPath = p;
        const wrapped = wrapStandaloneModelInWorld(txt, worldName);
        worldName = wrapped.worldName;
        rootSdfXml = wrapped.worldXml;
        autoWrappedModel = true;
        warnings.push(
          `Auto-wrapped standalone "${p}" into studio world "${worldName}".`,
        );
        break;
      }
    }
  }

  if (!rootSdfPath) {
    throw new Error(
      "No <world> or <model> element found in any .sdf file inside the .zip archive.",
    );
  }

  const rootDir = dirnamePosix(rootSdfPath);
  options.onProgress?.("Expanding SDF <include> models…", rootSdfPath);

  // 2. Expand nested <include> tags against BOTH local zip models AND remote Fuel models!
  const fetchFn: typeof fetch =
    options.fetchFn ??
    (typeof fetch === "function"
      ? fetch.bind(globalThis)
      : (() => {
          throw new Error("fetch() is unavailable for remote Fuel <include>.");
        }) as unknown as typeof fetch);

  const fuelCtx: FuelFetchContext = {
    proxyPrefix: options.proxyPrefix ?? "/api/fuel",
    fetchFn,
    onProgress: options.onProgress,
    warnings,
    files,
    cache: new Map<string, Promise<FetchedFuelResource>>(),
    fetchedModels: [],
    dedupHits: 0,
  };

  const expandedXml = await expandIncludesWithFuelAsync(
    rootSdfXml,
    rootDir,
    fuelCtx,
    findModelSdfInZip,
  );

  const finalized = await finalizeSdfWorldAssets({
    worldName,
    expandedXml,
    rootDir,
    files,
    warnings,
    autoWrappedModel,
    converterModuleUrl: options.converterModuleUrl,
    meshConverter: options.meshConverter,
    onProgress: options.onProgress,
  });

  return {
    ...finalized,
    fetchedFuelModels: fuelCtx.fetchedModels,
  };
}
