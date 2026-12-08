import { SceneEntityInfo, Vec3Tuple } from "./types";

export type SceneNodeKind =
  | "world"
  | "model"
  | "link"
  | "visual"
  | "sensor"
  | "light";

/**
 * Structured hierarchical entity record emitted by `gz_sim_worker` in
 * `ready.entities`, `scene_info.scene.entities`, and `/world/<w>/scene/info`.
 */
export interface SceneTreeEntityInfo {
  id: number;
  name: string;
  parent_id: number;
  kind: SceneNodeKind;
  visual_id?: number;
  model_id?: number;
  scoped_name?: string;
  is_static?: boolean;
  sensor_type?: string;
  light_type?: string;
  topic?: string;
  visibility_flags?: number;
  gui_only?: boolean;
}

export interface SceneTreeNode {
  key: string;
  id: number;
  parentId: number;
  name: string;
  scopedName: string;
  kind: SceneNodeKind;
  selectableId: number;
  visualId: number;
  modelId: number;
  isStatic: boolean;
  sensorType?: string;
  lightType?: string;
  topic?: string;
  worldPose: Vec3Tuple;
  children: SceneTreeNode[];
}

export interface FilteredSceneTree {
  roots: SceneTreeNode[];
  matchedKeys: Set<string>;
  autoExpandedKeys: Set<string>;
  totalNodes: number;
  selectableCount: number;
}

const GUI_OVERLAY_PATTERNS = [
  /^nav_goal(?:_|$)/i,
  /::nav_goal(?:_|$)/i,
  /^selection_(?:box|wireframe|overlay)/i,
  /^force_arrow(?:_|$)/i,
  /^__gz_gui_/i,
];

/**
 * Returns true for GUI-only overlay entities (e.g. `nav_goal_beacon`,
 * selection wireframe, MouseDrag force arrow) that must never appear in the
 * user-facing Entity Tree.
 */
export function isGuiOverlayEntity(item: {
  name?: string;
  scoped_name?: string;
  scopedName?: string;
  visibility_flags?: number;
  visibilityFlags?: number;
  gui_only?: boolean;
  guiOnly?: boolean;
}): boolean {
  if (!item) return true;
  if (item.gui_only === true || item.guiOnly === true) return true;
  const flags = item.visibility_flags ?? item.visibilityFlags;
  if (typeof flags === "number" && flags === 1) return true;
  const names = [item.name || "", item.scoped_name || "", item.scopedName || ""];
  for (const n of names) {
    if (!n) continue;
    for (const re of GUI_OVERLAY_PATTERNS) {
      if (re.test(n)) return true;
    }
  }
  return false;
}

const KIND_ORDER: Record<SceneNodeKind, number> = {
  world: 0,
  model: 1,
  link: 2,
  sensor: 3,
  visual: 4,
  light: 5,
};

function sortChildrenRecursive(nodes: SceneTreeNode[]): void {
  nodes.sort((a, b) => {
    const ka = KIND_ORDER[a.kind] ?? 9;
    const kb = KIND_ORDER[b.kind] ?? 9;
    if (ka !== kb) return ka - kb;
    return a.name.localeCompare(b.name);
  });
  for (const n of nodes) {
    if (n.children.length > 0) {
      sortChildrenRecursive(n.children);
    }
  }
}

function findFirstSelectableDescendant(node: SceneTreeNode): number {
  if (node.visualId > 0) return node.visualId;
  if (node.selectableId > 0 && node.kind !== "world") return node.selectableId;
  for (const child of node.children) {
    const found = findFirstSelectableDescendant(child);
    if (found > 0) return found;
  }
  return node.id;
}

function countNodes(nodes: SceneTreeNode[]): { total: number; selectable: number } {
  let total = 0;
  let selectable = 0;
  for (const n of nodes) {
    total++;
    if (n.kind !== "world") selectable++;
    const sub = countNodes(n.children);
    total += sub.total;
    selectable += sub.selectable;
  }
  return { total, selectable };
}

/**
 * Builds a clean hierarchical Entity Tree from `@wasm-sim`'s structured
 * `entities` array (enriched with live renderer poses/visual IDs), with a
 * graceful `::`-delimited fallback when only flat renderer entities exist.
 *
 * Strictly filters out all GUI-only overlay entities (`nav_goal_*`, etc.).
 */
export function buildSceneHierarchy(
  structuredEntities: ReadonlyArray<SceneTreeEntityInfo> | null | undefined,
  runtimeEntities: ReadonlyArray<SceneEntityInfo> = [],
  worldName: string = "world",
): SceneTreeNode[] {
  // Index runtime renderer entities by visualId, entityId, and name for pose/pick enrichment.
  const runtimeByVisual = new Map<number, SceneEntityInfo>();
  const runtimeByEntity = new Map<number, SceneEntityInfo>();
  const runtimeByName = new Map<string, SceneEntityInfo>();
  for (const r of runtimeEntities) {
    if (isGuiOverlayEntity(r)) continue;
    if (r.visualId > 0) runtimeByVisual.set(r.visualId, r);
    if (r.entityId > 0 && !runtimeByEntity.has(r.entityId)) {
      runtimeByEntity.set(r.entityId, r);
    }
    if (r.name) runtimeByName.set(r.name, r);
  }

  // Primary path: structured parent-linked tree from gz_sim_worker.
  if (Array.isArray(structuredEntities) && structuredEntities.length > 0) {
    const byId = new Map<number, SceneTreeNode>();
    for (const raw of structuredEntities) {
      if (!raw || typeof raw.id !== "number") continue;
      if (isGuiOverlayEntity(raw)) continue;

      const visualId = Number(raw.visual_id ?? 0);
      const modelId = Number(raw.model_id ?? (raw.kind === "model" ? raw.id : 0));
      const scoped = String(raw.scoped_name || raw.name || `entity_${raw.id}`);
      const rt =
        (visualId > 0 ? runtimeByVisual.get(visualId) : undefined) ??
        runtimeByEntity.get(raw.id) ??
        runtimeByName.get(scoped) ??
        runtimeByName.get(raw.name);

      const pose: Vec3Tuple = rt?.worldPose
        ? [rt.worldPose[0], rt.worldPose[1], rt.worldPose[2]]
        : [0, 0, 0];

      const selectableId =
        visualId > 0
          ? visualId
          : rt
            ? rt.entityId || rt.visualId
            : 0;

      byId.set(raw.id, {
        key: `${raw.kind}:${raw.id}`,
        id: raw.id,
        parentId: Number(raw.parent_id ?? 0),
        name: String(raw.name || `entity_${raw.id}`),
        scopedName: scoped,
        kind: raw.kind || "visual",
        selectableId,
        visualId,
        modelId,
        isStatic: Boolean(raw.is_static),
        sensorType: raw.sensor_type,
        lightType: raw.light_type,
        topic: raw.topic,
        worldPose: pose,
        children: [],
      });
    }

    const roots: SceneTreeNode[] = [];
    for (const node of byId.values()) {
      const parent = node.parentId > 0 ? byId.get(node.parentId) : undefined;
      if (parent && parent !== node) {
        parent.children.push(node);
      } else {
        roots.push(node);
      }
    }

    // Back-fill selectableId / worldPose on models & links from their first visual child
    // so clicking a model or link highlights and focuses it in the viewport.
    const enrichParents = (nodes: SceneTreeNode[]) => {
      for (const n of nodes) {
        enrichParents(n.children);
        if (n.kind !== "world" && n.selectableId === 0) {
          const childSel = findFirstSelectableDescendant(n);
          n.selectableId = childSel > 0 ? childSel : n.modelId || n.id;
        }
        if (n.kind === "model" || n.kind === "link") {
          if (
            n.worldPose[0] === 0 &&
            n.worldPose[1] === 0 &&
            n.worldPose[2] === 0 &&
            n.children.length > 0
          ) {
            const firstWithPose = n.children.find(
              (c) =>
                c.worldPose[0] !== 0 ||
                c.worldPose[1] !== 0 ||
                c.worldPose[2] !== 0,
            );
            if (firstWithPose) {
              n.worldPose = [...firstWithPose.worldPose] as Vec3Tuple;
            }
          }
        }
      }
    };
    enrichParents(roots);
    sortChildrenRecursive(roots);
    return roots;
  }

  // Fallback path: synthesize World -> Model -> Link -> Visual hierarchy from `::` names.
  const worldRoot: SceneTreeNode = {
    key: "world:1",
    id: 1,
    parentId: 0,
    name: worldName || "world",
    scopedName: worldName || "world",
    kind: "world",
    selectableId: 0,
    visualId: 0,
    modelId: 0,
    isStatic: true,
    worldPose: [0, 0, 0],
    children: [],
  };

  const syntheticByPath = new Map<string, SceneTreeNode>();
  let syntheticId = 1_000_000;

  for (const rt of runtimeEntities) {
    if (isGuiOverlayEntity(rt)) continue;
    const rawName = (rt.name || "").trim();
    if (!rawName && !rt.entityId && !rt.visualId) continue;

    const parts = rawName ? rawName.split("::").filter(Boolean) : [`entity_${rt.entityId || rt.visualId}`];
    let parent = worldRoot;
    let accum = "";

    for (let i = 0; i < parts.length; i++) {
      const part = parts[i];
      accum = accum ? `${accum}::${part}` : part;
      const isLeaf = i === parts.length - 1;
      const inferredKind: SceneNodeKind =
        i === 0
          ? /light|sun|lamp/i.test(part) && isLeaf
            ? "light"
            : "model"
          : i === 1
            ? isLeaf && /sensor|camera|lidar|imu/i.test(part)
              ? "sensor"
              : "link"
            : /sensor|camera|lidar|imu/i.test(part)
              ? "sensor"
              : "visual";

      let node = syntheticByPath.get(accum);
      if (!node) {
        const id = isLeaf ? rt.entityId || rt.visualId || ++syntheticId : ++syntheticId;
        node = {
          key: `${inferredKind}:${accum}`,
          id,
          parentId: parent.id,
          name: part,
          scopedName: accum,
          kind: inferredKind,
          selectableId: isLeaf ? rt.entityId || rt.visualId : 0,
          visualId: isLeaf ? rt.visualId : 0,
          modelId: i === 0 ? id : parent.modelId,
          isStatic: false,
          worldPose: isLeaf
            ? [rt.worldPose[0], rt.worldPose[1], rt.worldPose[2]]
            : [0, 0, 0],
          children: [],
        };
        syntheticByPath.set(accum, node);
        parent.children.push(node);
      } else if (isLeaf && rt.visualId > 0) {
        node.visualId = rt.visualId;
        node.selectableId = rt.entityId || rt.visualId;
        node.worldPose = [rt.worldPose[0], rt.worldPose[1], rt.worldPose[2]];
      }
      parent = node;
    }
  }

  if (worldRoot.children.length === 0) {
    return [];
  }

  const fillFallbackSelectables = (nodes: SceneTreeNode[]) => {
    for (const n of nodes) {
      fillFallbackSelectables(n.children);
      if (n.selectableId === 0 && n.kind !== "world") {
        n.selectableId = findFirstSelectableDescendant(n);
      }
    }
  };
  fillFallbackSelectables(worldRoot.children);
  sortChildrenRecursive([worldRoot]);
  return [worldRoot];
}

/**
 * Filters a scene tree by substring match (name, scopedName, kind, or numeric ID),
 * keeping every ancestor of a matching node and returning `autoExpandedKeys` so
 * the UI expands directly to all search hits.
 */
export function filterSceneTree(
  roots: ReadonlyArray<SceneTreeNode>,
  rawQuery: string,
): FilteredSceneTree {
  const query = (rawQuery || "").trim().toLowerCase();
  const matchedKeys = new Set<string>();
  const autoExpandedKeys = new Set<string>();

  if (!query) {
    const counts = countNodes(roots as SceneTreeNode[]);
    return {
      roots: roots as SceneTreeNode[],
      matchedKeys,
      autoExpandedKeys,
      totalNodes: counts.total,
      selectableCount: counts.selectable,
    };
  }

  const walk = (node: SceneTreeNode): SceneTreeNode | null => {
    const selfMatch =
      node.name.toLowerCase().includes(query) ||
      node.scopedName.toLowerCase().includes(query) ||
      node.kind.toLowerCase().includes(query) ||
      String(node.id).includes(query) ||
      (node.sensorType && node.sensorType.toLowerCase().includes(query));

    const keptChildren: SceneTreeNode[] = [];
    for (const child of node.children) {
      const kept = walk(child);
      if (kept) keptChildren.push(kept);
    }

    if (selfMatch) {
      matchedKeys.add(node.key);
    }
    if (keptChildren.length > 0) {
      autoExpandedKeys.add(node.key);
    }

    if (selfMatch || keptChildren.length > 0) {
      return {
        ...node,
        children: keptChildren.length > 0 ? keptChildren : selfMatch ? node.children : [],
      };
    }
    return null;
  };

  const filteredRoots: SceneTreeNode[] = [];
  for (const r of roots) {
    const kept = walk(r);
    if (kept) filteredRoots.push(kept);
  }
  const counts = countNodes(filteredRoots);
  return {
    roots: filteredRoots,
    matchedKeys,
    autoExpandedKeys,
    totalNodes: counts.total,
    selectableCount: counts.selectable,
  };
}
