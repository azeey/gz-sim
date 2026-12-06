//! Sandboxed canonicalized HTTP asset & static file server with MIME types,
//! `ETag` / `If-None-Match` (`304 Not Modified`), and strict traversal defense.

use std::collections::HashSet;
use std::path::{Component, Path, PathBuf};
use std::time::UNIX_EPOCH;

use axum::body::Body;
use axum::http::{HeaderMap, HeaderValue, StatusCode, header};
use axum::response::{IntoResponse, Response};
use percent_encoding::{AsciiSet, CONTROLS, percent_decode_str, utf8_percent_encode};
use serde::Serialize;

/// Percent-encode everything unsafe in a URL path segment (preserving `/` only when joining).
const PATH_SEGMENT_ENCODE_SET: &AsciiSet = &CONTROLS
    .add(b' ')
    .add(b'"')
    .add(b'#')
    .add(b'%')
    .add(b'<')
    .add(b'>')
    .add(b'?')
    .add(b'`')
    .add(b'{')
    .add(b'}')
    .add(b'\\');

#[derive(Clone, Debug, Serialize)]
pub struct AssetRootInfo {
    pub idx: usize,
    pub label: String,
    pub path: String,
}

#[derive(Clone, Debug)]
pub struct AssetRoot {
    pub idx: usize,
    pub label: String,
    pub canonical: PathBuf,
}

#[derive(Clone, Debug)]
pub struct AssetStore {
    roots: Vec<AssetRoot>,
}

#[derive(Debug, PartialEq, Eq)]
pub enum ResolveError {
    Forbidden(String),
    NotFound(String),
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
pub struct ResolvedAsset {
    pub url: String,
    pub root_idx: usize,
    pub rel_path: String,
    #[serde(skip_serializing)]
    pub canonical_path: PathBuf,
}

impl AssetStore {
    pub fn from_candidates<I: IntoIterator<Item = PathBuf>>(candidates: I) -> Self {
        let mut seen: HashSet<PathBuf> = HashSet::new();
        let mut roots: Vec<AssetRoot> = Vec::new();
        for cand in candidates {
            if cand.as_os_str().is_empty() {
                continue;
            }
            let Ok(canon) = std::fs::canonicalize(&cand) else {
                continue;
            };
            if !canon.is_dir() {
                continue;
            }
            // Refuse to expose filesystem root `/` as an asset root.
            if canon.parent().is_none() {
                continue;
            }
            if seen.insert(canon.clone()) {
                let idx = roots.len();
                let label = canon
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("root")
                    .to_string();
                roots.push(AssetRoot {
                    idx,
                    label,
                    canonical: canon,
                });
            }
        }
        Self { roots }
    }

    pub fn roots(&self) -> &[AssetRoot] {
        &self.roots
    }

    pub fn manifest(&self) -> Vec<AssetRootInfo> {
        self.roots
            .iter()
            .map(|r| AssetRootInfo {
                idx: r.idx,
                label: r.label.clone(),
                path: r.canonical.display().to_string(),
            })
            .collect()
    }

    /// Resolve a request to `/assets/r/<root_idx>/<rel_path>` with strict sandboxing.
    pub fn resolve_by_root(&self, root_idx: usize, raw_rel: &str) -> Result<PathBuf, ResolveError> {
        let root = self
            .roots
            .get(root_idx)
            .ok_or_else(|| ResolveError::NotFound(format!("Unknown asset root {root_idx}")))?;
        resolve_under_root(&root.canonical, raw_rel)
    }

    /// Resolve an arbitrary Gazebo asset URI (`model://`, `file://`, `package://`,
    /// Fuel URL, absolute host path, or relative path) into a sandboxed
    /// `/assets/r/<root_idx>/<rel_path>` target.
    pub fn resolve_uri(&self, raw_uri: &str) -> Result<ResolvedAsset, ResolveError> {
        let trimmed = raw_uri.trim();
        if trimmed.is_empty() {
            return Err(ResolveError::NotFound("Empty asset URI".to_string()));
        }
        if trimmed.contains('\0') {
            return Err(ResolveError::Forbidden("Null byte in URI".to_string()));
        }
        // Reject explicit path traversal attempts anywhere in the URI.
        if has_traversal_segment(trimmed) {
            return Err(ResolveError::Forbidden(
                "Path traversal not permitted".to_string(),
            ));
        }

        // 1. file:// URI -> absolute path
        if let Some(rest) = trimmed.strip_prefix("file://") {
            return self.resolve_absolute_path(Path::new(rest));
        }

        // 2. model://<model_name>/<rel_path>
        if let Some(rest) = trimmed.strip_prefix("model://") {
            return self.resolve_model_uri(rest);
        }

        // 3. package://<pkg>/<rel_path>
        if let Some(rest) = trimmed.strip_prefix("package://") {
            return self.resolve_relative_across_roots(rest);
        }

        // 4. https://fuel.gazebosim.org/... or http://fuel.gazebosim.org/...
        if let Some(rest) = trimmed
            .strip_prefix("https://")
            .or_else(|| trimmed.strip_prefix("http://"))
        {
            return self.resolve_fuel_http_uri(rest);
        }

        // 5. Absolute filesystem path
        let path = Path::new(trimmed);
        if path.is_absolute() {
            return self.resolve_absolute_path(path);
        }

        // 6. Relative path against registered roots in priority order
        self.resolve_relative_across_roots(trimmed)
    }

    fn resolve_absolute_path(&self, abs: &Path) -> Result<ResolvedAsset, ResolveError> {
        // Canonicalize first if it exists; if it doesn't exist, check whether its
        // lexical path is even inside an allowed root before returning 404 vs 403.
        let canon = match std::fs::canonicalize(abs) {
            Ok(p) => p,
            Err(_) => {
                // If an absolute path doesn't exist, check if any root is a prefix
                // to distinguish missing asset (404) from sandbox escape (403).
                let inside_any = self.roots.iter().any(|r| abs.starts_with(&r.canonical));
                if inside_any {
                    return Err(ResolveError::NotFound(format!(
                        "Asset not found: {}",
                        abs.display()
                    )));
                } else {
                    return Err(ResolveError::Forbidden(
                        "Path outside allowed asset roots".to_string(),
                    ));
                }
            }
        };

        if !canon.is_file() {
            return Err(ResolveError::NotFound(format!(
                "Not a regular file: {}",
                canon.display()
            )));
        }

        // Pick the most specific matching root (longest canonical prefix) for cleanest URLs.
        let mut best: Option<(&AssetRoot, PathBuf)> = None;
        for root in &self.roots {
            if let Ok(rel) = canon.strip_prefix(&root.canonical) {
                let replace = match &best {
                    None => true,
                    Some((prev_root, _)) => {
                        root.canonical.as_os_str().len() > prev_root.canonical.as_os_str().len()
                    }
                };
                if replace {
                    best = Some((root, rel.to_path_buf()));
                }
            }
        }

        let Some((root, rel)) = best else {
            return Err(ResolveError::Forbidden(
                "Asset path is outside allowed roots".to_string(),
            ));
        };

        Ok(build_resolved(root.idx, &rel, canon))
    }

    fn resolve_model_uri(&self, rest: &str) -> Result<ResolvedAsset, ResolveError> {
        let rest = rest.trim_start_matches('/');
        if rest.is_empty() || has_traversal_segment(rest) {
            return Err(ResolveError::Forbidden("Invalid model URI".to_string()));
        }

        // First try direct `<root>/<model>/<rel>` and `<root>/models/<model>/<rel>`
        if let Ok(found) = self.resolve_relative_across_roots(rest) {
            return Ok(found);
        }
        let under_models = format!("models/{rest}");
        if let Ok(found) = self.resolve_relative_across_roots(&under_models) {
            return Ok(found);
        }

        // Also scan Gazebo Fuel cache structure:
        // <fuel_root>/fuel.gazebosim.org/<owner>/models/<model>/<ver>/<rel>
        if let Some((model_name, sub_rel)) = rest.split_once('/') {
            for root in &self.roots {
                if let Some(found) = search_fuel_model(&root.canonical, model_name, sub_rel) {
                    if let Ok(canon) = std::fs::canonicalize(&found) {
                        if canon.is_file() && canon.starts_with(&root.canonical) {
                            if let Ok(rel) = canon.strip_prefix(&root.canonical).map(|p| p.to_path_buf()) {
                                return Ok(build_resolved(root.idx, &rel, canon));
                            }
                        }
                    }
                }
            }
        }

        Err(ResolveError::NotFound(format!(
            "Model asset not found: model://{rest}"
        )))
    }

    fn resolve_fuel_http_uri(&self, rest: &str) -> Result<ResolvedAsset, ResolveError> {
        // Strip `/1.0/` API version segment if present in Gazebo Fuel URLs.
        let normalized = rest.replace("/1.0/", "/");
        for cand in [rest, normalized.as_str()] {
            if let Ok(found) = self.resolve_relative_across_roots(cand) {
                return Ok(found);
            }
        }
        Err(ResolveError::NotFound(format!(
            "Fuel asset not found locally: {rest}"
        )))
    }

    fn resolve_relative_across_roots(&self, rel: &str) -> Result<ResolvedAsset, ResolveError> {
        let clean = rel.trim_start_matches('/');
        if clean.is_empty() || has_traversal_segment(clean) {
            return Err(ResolveError::Forbidden(
                "Invalid relative asset path".to_string(),
            ));
        }

        for root in &self.roots {
            match resolve_under_root(&root.canonical, clean) {
                Ok(canon) => {
                    if let Ok(stripped) = canon.strip_prefix(&root.canonical).map(|p| p.to_path_buf()) {
                        return Ok(build_resolved(root.idx, &stripped, canon));
                    }
                }
                Err(ResolveError::Forbidden(msg)) => return Err(ResolveError::Forbidden(msg)),
                Err(ResolveError::NotFound(_)) => continue,
            }
        }

        Err(ResolveError::NotFound(format!(
            "Asset not found in any root: {clean}"
        )))
    }
}

fn search_fuel_model(root: &Path, model_name: &str, sub_rel: &str) -> Option<PathBuf> {
    // Check `<root>/fuel.gazebosim.org/<owner>/models/<model>/<ver>/<sub_rel>`
    let fuel_host = root.join("fuel.gazebosim.org");
    let owners_dir = if fuel_host.is_dir() {
        fuel_host
    } else {
        root.to_path_buf()
    };
    let owners = std::fs::read_dir(&owners_dir).ok()?;
    for owner_entry in owners.flatten() {
        let models_dir = owner_entry.path().join("models").join(model_name);
        if !models_dir.is_dir() {
            continue;
        }
        // Direct file under model dir or highest numeric version dir
        let direct = models_dir.join(sub_rel);
        if direct.is_file() {
            return Some(direct);
        }
        let mut versions: Vec<(u64, PathBuf)> = Vec::new();
        if let Ok(vdirs) = std::fs::read_dir(&models_dir) {
            for ve in vdirs.flatten() {
                let p = ve.path();
                if p.is_dir() {
                    let vnum = ve
                        .file_name()
                        .to_str()
                        .and_then(|s| s.parse::<u64>().ok())
                        .unwrap_or(0);
                    versions.push((vnum, p));
                }
            }
        }
        versions.sort_by(|a, b| b.0.cmp(&a.0));
        for (_, vdir) in versions {
            let cand = vdir.join(sub_rel);
            if cand.is_file() {
                return Some(cand);
            }
        }
    }
    None
}

fn build_resolved(root_idx: usize, rel: &Path, canonical_path: PathBuf) -> ResolvedAsset {
    let mut parts: Vec<String> = Vec::new();
    let mut raw_parts: Vec<String> = Vec::new();
    for comp in rel.components() {
        if let Component::Normal(os) = comp {
            let s = os.to_string_lossy();
            raw_parts.push(s.to_string());
            parts.push(utf8_percent_encode(&s, PATH_SEGMENT_ENCODE_SET).to_string());
        }
    }
    let rel_path = raw_parts.join("/");
    let encoded_rel = parts.join("/");
    let url = format!("/assets/r/{root_idx}/{encoded_rel}");
    ResolvedAsset {
        url,
        root_idx,
        rel_path,
        canonical_path,
    }
}

pub fn has_traversal_segment(raw: &str) -> bool {
    let decoded = percent_decode_str(raw).decode_utf8_lossy();
    if decoded.contains('\0') || decoded.contains('\\') {
        return true;
    }
    // Check both raw and percent-decoded segments for `..`
    for s in [raw, decoded.as_ref()] {
        for seg in s.split('/') {
            if seg == ".." {
                return true;
            }
        }
    }
    false
}

/// Safely resolve `raw_rel` underneath a canonical directory `root_canon`.
/// Rejects `..`, null bytes, backslashes, and symlink escapes with `Forbidden`.
pub fn resolve_under_root(root_canon: &Path, raw_rel: &str) -> Result<PathBuf, ResolveError> {
    let decoded = percent_decode_str(raw_rel).decode_utf8_lossy();
    if decoded.contains('\0') || decoded.contains('\\') || has_traversal_segment(raw_rel) {
        return Err(ResolveError::Forbidden(
            "Invalid path or traversal attempt".to_string(),
        ));
    }

    let trimmed = decoded.trim_start_matches('/');
    let rel_path = Path::new(trimmed);
    let mut joined = root_canon.to_path_buf();
    for comp in rel_path.components() {
        match comp {
            Component::Normal(seg) => joined.push(seg),
            Component::CurDir => {}
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                return Err(ResolveError::Forbidden(
                    "Path traversal rejected".to_string(),
                ));
            }
        }
    }

    let canon = match std::fs::canonicalize(&joined) {
        Ok(p) => p,
        Err(_) => {
            return Err(ResolveError::NotFound(format!(
                "File not found: {}",
                trimmed
            )));
        }
    };

    if !canon.starts_with(root_canon) {
        return Err(ResolveError::Forbidden(
            "Symlink escape outside allowed root rejected".to_string(),
        ));
    }
    if !canon.is_file() {
        return Err(ResolveError::NotFound(format!(
            "Not a regular file: {}",
            trimmed
        )));
    }
    Ok(canon)
}

pub fn mime_type_for_path(path: &Path) -> &'static str {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .map(|s| s.to_ascii_lowercase());
    match ext.as_deref() {
        Some("glb") => "model/gltf-binary",
        Some("gltf") => "model/gltf+json",
        Some("bin") => "application/octet-stream",
        Some("hdr") => "image/vnd.radiance",
        Some("exr") => "image/x-exr",
        Some("png") => "image/png",
        Some("jpg") | Some("jpeg") => "image/jpeg",
        Some("webp") => "image/webp",
        Some("svg") => "image/svg+xml",
        Some("obj") => "model/obj",
        Some("stl") => "model/stl",
        Some("dae") => "model/vnd.collada+xml",
        Some("mtl") => "text/plain; charset=utf-8",
        Some("cube") => "text/plain; charset=utf-8",
        Some("wasm") => "application/wasm",
        Some("js") | Some("mjs") => "application/javascript; charset=utf-8",
        Some("ts") => "text/typescript; charset=utf-8",
        Some("html") | Some("htm") => "text/html; charset=utf-8",
        Some("css") => "text/css; charset=utf-8",
        Some("json") | Some("map") => "application/json; charset=utf-8",
        Some("sdf") | Some("xml") => "application/xml; charset=utf-8",
        Some("txt") | Some("md") => "text/plain; charset=utf-8",
        Some("ico") => "image/x-icon",
        _ => "application/octet-stream",
    }
}

pub fn compute_etag(meta: &std::fs::Metadata) -> String {
    let len = meta.len();
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    format!("W/\"{len:x}-{mtime_ns:x}\"")
}

/// Serve a canonicalized file with MIME type, `ETag` / `If-None-Match`, and `HEAD` support.
pub async fn serve_canonical_file(
    path: PathBuf,
    req_headers: &HeaderMap,
    head_only: bool,
    cache_control: &'static str,
) -> Response {
    let meta = match tokio::fs::metadata(&path).await {
        Ok(m) if m.is_file() => m,
        _ => return (StatusCode::NOT_FOUND, "Not Found").into_response(),
    };
    let etag = compute_etag(&meta);
    let mime = mime_type_for_path(&path);

    if let Some(inm) = req_headers.get(header::IF_NONE_MATCH) {
        if let Ok(s) = inm.to_str() {
            if s.split(',').any(|tok| tok.trim() == etag || tok.trim() == "*") {
                let mut resp = StatusCode::NOT_MODIFIED.into_response();
                let h = resp.headers_mut();
                if let Ok(v) = HeaderValue::from_str(&etag) {
                    h.insert(header::ETAG, v);
                }
                h.insert(header::CACHE_CONTROL, HeaderValue::from_static(cache_control));
                return resp;
            }
        }
    }

    let mut resp = if head_only {
        Response::new(Body::empty())
    } else {
        match tokio::fs::read(&path).await {
            Ok(bytes) => Response::new(Body::from(bytes)),
            Err(_) => return (StatusCode::NOT_FOUND, "Not Found").into_response(),
        }
    };

    let h = resp.headers_mut();
    h.insert(header::CONTENT_TYPE, HeaderValue::from_static(mime));
    h.insert(header::CONTENT_LENGTH, HeaderValue::from(meta.len()));
    if let Ok(v) = HeaderValue::from_str(&etag) {
        h.insert(header::ETAG, v);
    }
    h.insert(header::CACHE_CONTROL, HeaderValue::from_static(cache_control));
    resp
}

/// Helper to collect default Gazebo resource roots from environment variables
/// (`GZ_SIM_RESOURCE_PATH`, `GZ_RENDERING_RESOURCE_PATH`, `SDF_PATH`,
/// `IGN_GAZEBO_RESOURCE_PATH`), `~/.gz/fuel`, `<ws_root>/install/share/gz`,
/// optional world directory, optional external_renderer directory, and explicit CLI roots.
pub fn collect_asset_roots(
    explicit_roots: &[PathBuf],
    world_dir: Option<&Path>,
    external_renderer_dir: Option<&Path>,
    workspace_root: Option<&Path>,
) -> AssetStore {
    let mut candidates: Vec<PathBuf> = Vec::new();
    for r in explicit_roots {
        candidates.push(r.clone());
    }
    if let Some(wd) = world_dir {
        candidates.push(wd.to_path_buf());
        let models = wd.join("models");
        if models.is_dir() {
            candidates.push(models);
        }
        let assets = wd.join("assets");
        if assets.is_dir() {
            candidates.push(assets);
        }
        if let Some(parent) = wd.parent() {
            // Only add parent if it contains an `assets/` or `models/` directory (like gltf_showcase/scenes -> gltf_showcase)
            if parent.join("assets").is_dir() || parent.join("models").is_dir() {
                candidates.push(parent.to_path_buf());
            }
        }
    }
    for env_key in [
        "GZ_SIM_RESOURCE_PATH",
        "GZ_RENDERING_RESOURCE_PATH",
        "SDF_PATH",
        "IGN_GAZEBO_RESOURCE_PATH",
    ] {
        if let Ok(val) = std::env::var(env_key) {
            for part in std::env::split_paths(&val) {
                if !part.as_os_str().is_empty() {
                    candidates.push(part);
                }
            }
        }
    }
    if let Ok(home) = std::env::var("HOME") {
        let fuel = PathBuf::from(home).join(".gz/fuel");
        if fuel.is_dir() {
            candidates.push(fuel);
        }
    }
    if let Some(ws) = workspace_root {
        let gz_share = ws.join("install/share/gz");
        if gz_share.is_dir() {
            candidates.push(gz_share);
        }
    }
    if let Some(ext) = external_renderer_dir {
        candidates.push(ext.to_path_buf());
    }
    AssetStore::from_candidates(candidates)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_temp_dir(name: &str) -> PathBuf {
        let p = std::env::temp_dir().join(format!(
            "gz_ws_bridge_test_{}_{}",
            name,
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&p);
        std::fs::create_dir_all(&p).unwrap();
        p
    }

    #[test]
    fn resolves_relative_absolute_file_and_model_uris_and_blocks_traversal() {
        let root = make_temp_dir("assets");
        let outside = make_temp_dir("outside");
        let secret = outside.join("secret.txt");
        std::fs::write(&secret, b"top-secret").unwrap();

        let glb_dir = root.join("assets/DamagedHelmet");
        std::fs::create_dir_all(&glb_dir).unwrap();
        let glb = glb_dir.join("DamagedHelmet.glb");
        std::fs::write(&glb, b"glTF_binary").unwrap();

        let model_dir = root.join("warehouse/meshes");
        std::fs::create_dir_all(&model_dir).unwrap();
        let dae = model_dir.join("warehouse.dae");
        std::fs::write(&dae, b"<COLLADA/>").unwrap();

        // Symlink inside root pointing outside root (must be rejected with 403!)
        #[cfg(unix)]
        {
            let link = root.join("escape.txt");
            std::os::unix::fs::symlink(&secret, &link).unwrap();
        }

        let store = AssetStore::from_candidates([root.clone()]);
        assert_eq!(store.roots().len(), 1);

        // 1. Relative URI
        let r1 = store
            .resolve_uri("assets/DamagedHelmet/DamagedHelmet.glb")
            .unwrap();
        assert_eq!(r1.url, "/assets/r/0/assets/DamagedHelmet/DamagedHelmet.glb");
        assert_eq!(mime_type_for_path(&r1.canonical_path), "model/gltf-binary");

        // 2. Absolute + file:// URI
        let r2 = store.resolve_uri(&glb.display().to_string()).unwrap();
        assert_eq!(r2.url, r1.url);
        let r3 = store
            .resolve_uri(&format!("file://{}", glb.display()))
            .unwrap();
        assert_eq!(r3.url, r1.url);

        // 3. model:// URI
        let r4 = store
            .resolve_uri("model://warehouse/meshes/warehouse.dae")
            .unwrap();
        assert_eq!(r4.url, "/assets/r/0/warehouse/meshes/warehouse.dae");
        assert_eq!(
            mime_type_for_path(&r4.canonical_path),
            "model/vnd.collada+xml"
        );

        // 4. Reject .. traversal, percent-encoded traversal, outside absolute path, and symlink escape!
        assert!(matches!(
            store.resolve_by_root(0, "../../etc/passwd"),
            Err(ResolveError::Forbidden(_))
        ));
        assert!(matches!(
            store.resolve_by_root(0, "%2e%2e/%2e%2e/etc/passwd"),
            Err(ResolveError::Forbidden(_))
        ));
        assert!(matches!(
            store.resolve_uri(&secret.display().to_string()),
            Err(ResolveError::Forbidden(_))
        ));
        #[cfg(unix)]
        assert!(matches!(
            store.resolve_by_root(0, "escape.txt"),
            Err(ResolveError::Forbidden(_))
        ));

        let _ = std::fs::remove_dir_all(&root);
        let _ = std::fs::remove_dir_all(&outside);
    }

    #[test]
    fn mime_types_cover_web_and_3d_formats() {
        assert_eq!(mime_type_for_path(Path::new("a.glb")), "model/gltf-binary");
        assert_eq!(mime_type_for_path(Path::new("a.gltf")), "model/gltf+json");
        assert_eq!(mime_type_for_path(Path::new("a.hdr")), "image/vnd.radiance");
        assert_eq!(mime_type_for_path(Path::new("a.exr")), "image/x-exr");
        assert_eq!(mime_type_for_path(Path::new("a.wasm")), "application/wasm");
        assert_eq!(mime_type_for_path(Path::new("a.webp")), "image/webp");
    }
}
