/**
 * Lightweight ring-buffered in-app Console Log store for Serverless Gazebo.
 *
 * Captures `[sim]`, `[fuel]`, `[zip]`, `[render]`, and `[ui]` events with
 * timestamps, unread warn/error badge counts, level filtering, and clipboard
 * text formatting.
 */

export type ConsoleLogLevel = "info" | "warn" | "error";
export type ConsoleLogSource = "sim" | "fuel" | "zip" | "render" | "ui";
export type ConsoleLogFilter = "all" | ConsoleLogLevel;

export interface ConsoleLogEntry {
  id: number;
  timestampMs: number;
  level: ConsoleLogLevel;
  source: ConsoleLogSource;
  message: string;
}

export type ConsoleLogListener = (store: ConsoleLogStore) => void;

export function inferLogSource(message: string): ConsoleLogSource {
  const s = String(message || "");
  if (/\[(?:sim|gz-wasm|mujoco|sdf|worker)\b/i.test(s) || /\b(?:mujoco|sdformat|gz_sim_worker)\b/i.test(s)) {
    return "sim";
  }
  if (/\[fuel\b/i.test(s) || /\b(?:gazebo fuel|fuel (?:uri|load|model|world|request)|fuel\.gazebosim|\/api\/fuel)\b/i.test(s)) {
    return "fuel";
  }
  if (/\[zip\b/i.test(s) || /\b(?:collada|meshconverter|\.zip\b|three\.colladaloader|gltfexporter)\b/i.test(s)) {
    return "zip";
  }
  if (/\[render\b/i.test(s) || /\b(?:bevy|filament|webgpu|webgl2|wgpu|shader|swapchain)\b/i.test(s)) {
    return "render";
  }
  return "ui";
}

export function formatLogTimestamp(tsMs: number): string {
  const d = new Date(tsMs);
  const hh = String(d.getHours()).padStart(2, "0");
  const mm = String(d.getMinutes()).padStart(2, "0");
  const ss = String(d.getSeconds()).padStart(2, "0");
  const ms = String(d.getMilliseconds()).padStart(3, "0");
  return `${hh}:${mm}:${ss}.${ms}`;
}

export class ConsoleLogStore {
  private readonly maxEntries: number;
  private entries: ConsoleLogEntry[] = [];
  private nextId: number = 1;
  private drawerOpen: boolean = false;
  private unreadWarnCount: number = 0;
  private unreadErrorCount: number = 0;
  private listeners = new Set<ConsoleLogListener>();

  constructor(maxEntries: number = 500) {
    this.maxEntries = Math.max(20, maxEntries);
  }

  public add(
    level: ConsoleLogLevel,
    source: ConsoleLogSource,
    message: string,
    timestampMs: number = Date.now(),
  ): ConsoleLogEntry {
    const clean = String(message ?? "").trim();
    const entry: ConsoleLogEntry = {
      id: this.nextId++,
      timestampMs,
      level,
      source,
      message: clean || "(empty)",
    };
    this.entries.push(entry);
    if (this.entries.length > this.maxEntries) {
      this.entries.splice(0, this.entries.length - this.maxEntries);
    }
    if (!this.drawerOpen) {
      if (level === "warn") this.unreadWarnCount++;
      else if (level === "error") this.unreadErrorCount++;
    }
    this.notify();
    return entry;
  }

  public setDrawerOpen(open: boolean): void {
    const next = Boolean(open);
    if (this.drawerOpen === next) return;
    this.drawerOpen = next;
    if (next) {
      this.unreadWarnCount = 0;
      this.unreadErrorCount = 0;
    }
    this.notify();
  }

  public isDrawerOpen(): boolean {
    return this.drawerOpen;
  }

  public getUnreadWarnCount(): number {
    return this.unreadWarnCount;
  }

  public getUnreadErrorCount(): number {
    return this.unreadErrorCount;
  }

  public getUnreadBadgeCount(): number {
    return this.unreadWarnCount + this.unreadErrorCount;
  }

  public getEntries(filter: ConsoleLogFilter = "all"): ConsoleLogEntry[] {
    if (filter === "all") {
      return this.entries.slice();
    }
    return this.entries.filter((e) => e.level === filter);
  }

  public getCounts(): { total: number; info: number; warn: number; error: number } {
    let info = 0;
    let warn = 0;
    let error = 0;
    for (const e of this.entries) {
      if (e.level === "info") info++;
      else if (e.level === "warn") warn++;
      else if (e.level === "error") error++;
    }
    return { total: this.entries.length, info, warn, error };
  }

  public formatForCopy(filter: ConsoleLogFilter = "all"): string {
    return this.getEntries(filter)
      .map(
        (e) =>
          `[${formatLogTimestamp(e.timestampMs)}] [${e.level.toUpperCase()}] [${e.source}] ${e.message}`,
      )
      .join("\n");
  }

  public clear(): void {
    this.entries = [];
    this.unreadWarnCount = 0;
    this.unreadErrorCount = 0;
    this.notify();
  }

  public subscribe(listener: ConsoleLogListener): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  private notify(): void {
    for (const cb of this.listeners) {
      cb(this);
    }
  }
}
