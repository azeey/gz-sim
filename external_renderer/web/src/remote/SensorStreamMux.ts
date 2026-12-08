/**
 * Per-topic sensor frame multiplexer and stream selector for multi-sensor
 * robots (e.g. Tugbot's front/back RGB + Depth + 4x Lidar, or Spot's 15 vision
 * sensors).
 *
 * Guarantees each sensor preview canvas locks onto ONE selected topic at a time
 * so multiple cameras/lidars of the same kind never alternate/overwrite each
 * other on the same canvas, while caching the latest frame per topic so
 * switching sensors via the dropdown repaints instantaneously.
 */

export type SensorStreamKind = "rgb" | "depth" | "lidar";

export interface SensorTopicChoice {
  topic: string;
  label: string;
  frameCount: number;
}

export interface IngestSensorResult {
  shouldRender: boolean;
  selectedTopic: string;
  topicListChanged: boolean;
  frameCountForTopic: number;
}

/**
 * Classifies a Gazebo topic + msg_type into `"rgb" | "depth" | "lidar" | null`.
 */
export function classifySensorTopic(
  topic: string,
  msgType: string = "",
): SensorStreamKind | null {
  const t = String(topic || "").toLowerCase();
  const mt = String(msgType || "").toLowerCase();
  if (!t) return null;
  if (t.includes("depth")) return "depth";
  if (t.includes("camera") || t.includes("image") || mt.includes("image")) {
    return "rgb";
  }
  if (
    t.includes("lidar") ||
    t.includes("scan") ||
    t.includes("points") ||
    mt.includes("laserscan") ||
    mt.includes("pointcloud")
  ) {
    return "lidar";
  }
  return null;
}

/**
 * Computes a priority score (higher = preferred default) for picking the best
 * initial sensor topic of a given kind when multiple sensors exist.
 */
export function scoreDefaultSensorTopic(
  kind: SensorStreamKind,
  topic: string,
  label: string = "",
): number {
  const text = `${topic} ${label}`.toLowerCase();
  const t = topic.toLowerCase();
  let score = 0;

  // Strongly prefer canonical primary single-sensor topics and front/omni views.
  if (kind === "rgb") {
    if (t === "/camera" || t === "/rgbd_camera/image") score += 40;
    if (/\bfront\b|_front|front_|camera_front|front_camera/.test(text)) score += 35;
    if (/color|rgb/.test(text)) score += 5;
  } else if (kind === "depth") {
    if (t === "/depth_camera" || t === "/rgbd_camera/depth_image") score += 40;
    if (/\bfront\b|_front|front_|camera_front|front_camera/.test(text)) score += 35;
  } else if (kind === "lidar") {
    if (t === "/lidar" || t === "/lidar/points") score += 40;
    if (/omni/.test(text)) score += 38;
    if (/\bfront\b|_front|front_|scan_front|front_laser/.test(text)) score += 30;
    if (/contact|bumper/.test(text)) score -= 60;
  }

  // Demote rear/side/auxiliary cameras as initial default (still selectable!).
  if (/\b(?:back|rear)\b|_back|_rear|back_|rear_/.test(text)) score -= 30;
  if (/\b(?:left|right)\b|_left|_right|left_|right_/.test(text)) score -= 15;
  if (/fisheye/.test(text)) score -= 10;

  return score;
}

/**
 * Picks the best initial default topic from a non-empty list of topics.
 */
export function pickBestDefaultSensorTopic(
  kind: SensorStreamKind,
  topics: readonly string[],
  labelsByTopic?: ReadonlyMap<string, string>,
): string | null {
  if (topics.length === 0) return null;
  let best = topics[0];
  let bestScore = scoreDefaultSensorTopic(kind, best, labelsByTopic?.get(best) || "");
  for (let i = 1; i < topics.length; i++) {
    const candidate = topics[i];
    const score = scoreDefaultSensorTopic(
      kind,
      candidate,
      labelsByTopic?.get(candidate) || "",
    );
    if (score > bestScore) {
      bestScore = score;
      best = candidate;
    }
  }
  return best;
}

/**
 * Normalizes paired lidar topics (`<base>` + `<base>/points`) onto a single
 * canonical sensor key `<base>` so each physical lidar appears once in the
 * dropdown and 2D/3D frames for the same lidar never create duplicate entries.
 */
export function normalizeSensorTopicKey(
  kind: SensorStreamKind,
  topic: string,
): string {
  const clean = String(topic || "").trim();
  if (!clean) return "";
  if (kind === "lidar" && /\/points$/i.test(clean) && clean.length > 7) {
    return clean.replace(/\/points$/i, "");
  }
  return clean;
}

/**
 * Formats a concise human-readable label for a sensor topic or SDF scoped name
 * (e.g. `"/camera_back/color"` -> `"camera_back · color"`,
 * `"tugbot::camera_front::color"` -> `"camera_front · color"`,
 * `"tugbot::scan_front::scan_front"` -> `"scan_front"`).
 */
export function formatSensorTopicLabel(
  topic: string,
  scopedName?: string,
): string {
  const scoped = String(scopedName || "").trim();
  if (scoped) {
    const parts = scoped
      .split("::")
      .map((p) => p.trim())
      .filter((p) => p.length > 0);
    if (parts.length >= 2) {
      const a = parts[parts.length - 2];
      const b = parts[parts.length - 1];
      return a.toLowerCase() === b.toLowerCase() ? b : `${a} · ${b}`;
    }
    if (parts.length === 1) {
      return parts[0];
    }
  }

  const segs = String(topic || "")
    .split("/")
    .map((s) => s.trim())
    .filter((s) => s.length > 0);
  if (segs.length === 0) return "sensor";
  if (segs.length >= 2) {
    const a = segs[segs.length - 2];
    const b = segs[segs.length - 1];
    return a.toLowerCase() === b.toLowerCase() ? b : `${a} · ${b}`;
  }
  return segs[0];
}

interface KindBucket<T> {
  topics: string[];
  labels: Map<string, string>;
  frames: Map<string, T>;
  counts: Map<string, number>;
  selectedTopic: string | null;
  userLocked: boolean;
  hasRenderedFrame: boolean;
}

function createBucket<T>(): KindBucket<T> {
  return {
    topics: [],
    labels: new Map<string, string>(),
    frames: new Map<string, T>(),
    counts: new Map<string, number>(),
    selectedTopic: null,
    userLocked: false,
    hasRenderedFrame: false,
  };
}

/**
 * Stateful per-kind sensor stream multiplexer storing the latest frame per
 * topic and enforcing strict single-topic canvas locking per sensor card.
 */
export class SensorStreamMux<TRgb = any, TDepth = any, TLidar = any> {
  private buckets: {
    rgb: KindBucket<TRgb>;
    depth: KindBucket<TDepth>;
    lidar: KindBucket<TLidar>;
  } = {
    rgb: createBucket<TRgb>(),
    depth: createBucket<TDepth>(),
    lidar: createBucket<TLidar>(),
  };

  public reset(): void {
    this.buckets = {
      rgb: createBucket<TRgb>(),
      depth: createBucket<TDepth>(),
      lidar: createBucket<TLidar>(),
    };
  }

  public registerTopics(
    topics: ReadonlyArray<{ topic: string; msg_type?: string; label?: string }>,
  ): { changedKinds: SensorStreamKind[] } {
    const changed = new Set<SensorStreamKind>();
    for (const item of topics) {
      const kind = classifySensorTopic(item.topic, item.msg_type || "");
      if (!kind) continue;
      if (this.registerTopic(kind, item.topic, item.label)) {
        changed.add(kind);
      }
    }
    return { changedKinds: Array.from(changed) };
  }

  public registerTopic(
    kind: SensorStreamKind,
    topic: string,
    label?: string,
  ): boolean {
    const cleanTopic = normalizeSensorTopicKey(kind, topic);
    if (!cleanTopic) return false;
    const bucket = this.buckets[kind] as KindBucket<any>;
    let changed = false;

    if (!bucket.topics.includes(cleanTopic)) {
      bucket.topics.push(cleanTopic);
      bucket.counts.set(cleanTopic, bucket.counts.get(cleanTopic) ?? 0);
      changed = true;
    }

    const nextLabel = label
      ? formatSensorTopicLabel(cleanTopic, label)
      : bucket.labels.get(cleanTopic) || formatSensorTopicLabel(cleanTopic);
    if (bucket.labels.get(cleanTopic) !== nextLabel) {
      bucket.labels.set(cleanTopic, nextLabel);
      changed = true;
    }

    // Lock onto the highest-priority default BEFORE the first frame renders.
    // Once a frame has been rendered (or the user picked a topic), NEVER
    // silently jump to another topic!
    if (!bucket.selectedTopic) {
      bucket.selectedTopic = pickBestDefaultSensorTopic(
        kind,
        bucket.topics,
        bucket.labels,
      );
      changed = true;
    } else if (!bucket.userLocked && !bucket.hasRenderedFrame) {
      const best = pickBestDefaultSensorTopic(kind, bucket.topics, bucket.labels);
      if (best && best !== bucket.selectedTopic) {
        bucket.selectedTopic = best;
        changed = true;
      }
    }

    return changed;
  }

  public ingestFrame<K extends SensorStreamKind>(
    kind: K,
    topic: string,
    frame: K extends "rgb" ? TRgb : K extends "depth" ? TDepth : TLidar,
    label?: string,
  ): IngestSensorResult {
    const cleanTopic = normalizeSensorTopicKey(kind, topic) || `/${kind}`;
    const topicListChanged = this.registerTopic(kind, cleanTopic, label);
    const bucket = this.buckets[kind] as KindBucket<any>;

    // For lidar, if we already received a richer 3D point cloud frame on
    // `<base>/points`, avoid overwriting it with the paired 2D LaserScan on `<base>`.
    const existing = bucket.frames.get(cleanTopic);
    const isPaired2dDowngrade =
      kind === "lidar" &&
      existing &&
      Boolean((existing as any).points) &&
      !Boolean((frame as any).points);

    if (!isPaired2dDowngrade) {
      bucket.frames.set(cleanTopic, frame);
    }
    const nextCount = (bucket.counts.get(cleanTopic) ?? 0) + 1;
    bucket.counts.set(cleanTopic, nextCount);

    if (!bucket.selectedTopic) {
      bucket.selectedTopic = cleanTopic;
    }
    const shouldRender = bucket.selectedTopic === cleanTopic && !isPaired2dDowngrade;
    if (shouldRender) {
      bucket.hasRenderedFrame = true;
    }
    return {
      shouldRender,
      selectedTopic: bucket.selectedTopic,
      topicListChanged,
      frameCountForTopic: nextCount,
    };
  }

  public selectTopic<K extends SensorStreamKind>(
    kind: K,
    topic: string,
  ): {
    selectedTopic: string | null;
    cachedFrame: (K extends "rgb" ? TRgb : K extends "depth" ? TDepth : TLidar) | null;
    frameCount: number;
  } {
    const bucket = this.buckets[kind] as KindBucket<any>;
    const cleanTopic = normalizeSensorTopicKey(kind, topic);
    if (!cleanTopic || !bucket.topics.includes(cleanTopic)) {
      return {
        selectedTopic: bucket.selectedTopic,
        cachedFrame: bucket.selectedTopic
          ? bucket.frames.get(bucket.selectedTopic) ?? null
          : null,
        frameCount: bucket.selectedTopic
          ? bucket.counts.get(bucket.selectedTopic) ?? 0
          : 0,
      };
    }
    bucket.selectedTopic = cleanTopic;
    bucket.userLocked = true;
    const cachedFrame = bucket.frames.get(cleanTopic) ?? null;
    if (cachedFrame !== null) {
      bucket.hasRenderedFrame = true;
    }
    return {
      selectedTopic: cleanTopic,
      cachedFrame,
      frameCount: bucket.counts.get(cleanTopic) ?? 0,
    };
  }

  public getSelectedTopic(kind: SensorStreamKind): string | null {
    return this.buckets[kind].selectedTopic;
  }

  public getSelectedFrame<K extends SensorStreamKind>(
    kind: K,
  ): (K extends "rgb" ? TRgb : K extends "depth" ? TDepth : TLidar) | null {
    const bucket = this.buckets[kind] as KindBucket<any>;
    if (!bucket.selectedTopic) return null;
    return bucket.frames.get(bucket.selectedTopic) ?? null;
  }

  public getTopics(kind: SensorStreamKind): SensorTopicChoice[] {
    const bucket = this.buckets[kind] as KindBucket<any>;
    return bucket.topics.map((topic) => ({
      topic,
      label: bucket.labels.get(topic) || formatSensorTopicLabel(topic),
      frameCount: bucket.counts.get(topic) ?? 0,
    }));
  }

  public getFrameCount(kind: SensorStreamKind, topic?: string): number {
    const bucket = this.buckets[kind] as KindBucket<any>;
    const target = topic ?? bucket.selectedTopic;
    if (!target) return 0;
    return bucket.counts.get(target) ?? 0;
  }
}
