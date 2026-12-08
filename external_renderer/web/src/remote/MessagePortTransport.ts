/**
 * Lightweight, zero-dependency in-browser `MessagePort` gz-transport client.
 *
 * Used directly by `ServerlessGazebo` (keeping `dist/gzweb-remote.module.js`
 * free of external bundler dependencies) and wrapped by `Transport.ts` when
 * `transport.connectMessagePort(port)` is active.
 */

import { SceneTreeEntityInfo } from "./SceneTree";
import { WorkerLogEntry } from "./types";

export interface MessagePortLike {
  postMessage(message: any, transfer?: any[]): void;
  onmessage: ((event: any) => any) | null;
  start?(): void;
  close?(): void;
}

export interface TopicInfo {
  topic: string;
  msg_type: string;
}

export interface LoadedPluginInfo {
  name: string;
  filename: string;
  model: string;
  topics: string[];
}

export type TopicCallback = (msg: any) => void;
export type StatusCallback = (status: string) => void;

/**
 * Bidirectional JSON + TypedArray pub/sub and service RPC client over a
 * browser `MessagePort` connected to the `gz-sim` + MuJoCo Wasm Worker.
 */
export class MessagePortTransport {
  private port: MessagePortLike | null = null;
  private status: string = "disconnected";
  private world: string = "";
  private availableTopics: TopicInfo[] = [];
  private loadedPlugins: LoadedPluginInfo[] = [];
  private sceneTreeEntities: SceneTreeEntityInfo[] = [];
  private readyWarnings: string[] = [];
  private readyCameraPose: number[] | string | null = null;
  private subscribers = new Map<string, Set<TopicCallback>>();
  private statusListeners = new Set<StatusCallback>();
  private readyListeners = new Set<() => void>();
  private sceneInfoListeners = new Set<(scene: any) => void>();
  private errorListeners = new Set<(message: string) => void>();
  private logListeners = new Set<(entry: WorkerLogEntry) => void>();
  private nextReqId: number = 1;
  private pendingRequests = new Map<number, (resp: any) => void>();

  public isConnected(): boolean {
    return this.port !== null;
  }

  public isMessagePortMode(): boolean {
    return this.port !== null;
  }

  public getStatus(): string {
    return this.status;
  }

  public getWorld(): string {
    return this.world;
  }

  public getAvailableTopics(): TopicInfo[] {
    return this.availableTopics;
  }

  public getLoadedPlugins(): LoadedPluginInfo[] {
    return this.loadedPlugins;
  }

  public getSceneTreeEntities(): SceneTreeEntityInfo[] {
    return this.sceneTreeEntities;
  }

  public getReadyWarnings(): string[] {
    return this.readyWarnings;
  }

  public getReadyCameraPose(): number[] | string | null {
    return this.readyCameraPose;
  }

  public onStatus(cb: StatusCallback): () => void {
    this.statusListeners.add(cb);
    cb(this.status);
    return () => {
      this.statusListeners.delete(cb);
    };
  }

  public onReady(cb: () => void): () => void {
    this.readyListeners.add(cb);
    return () => {
      this.readyListeners.delete(cb);
    };
  }

  public onSceneInfo(cb: (scene: any) => void): () => void {
    this.sceneInfoListeners.add(cb);
    return () => {
      this.sceneInfoListeners.delete(cb);
    };
  }

  public onError(cb: (message: string) => void): () => void {
    this.errorListeners.add(cb);
    return () => {
      this.errorListeners.delete(cb);
    };
  }

  public onLog(cb: (entry: WorkerLogEntry) => void): () => void {
    this.logListeners.add(cb);
    return () => {
      this.logListeners.delete(cb);
    };
  }

  public connect(port: MessagePortLike): void {
    this.disconnect();
    this.port = port;
    this.port.onmessage = (ev) => this.handleMessage(ev?.data);
    this.port.start?.();
    this.setStatus("connected");

    // Re-register any pre-existing subscriptions.
    for (const topic of this.subscribers.keys()) {
      this.port.postMessage({ type: "sub", topic });
    }
  }

  public disconnect(): void {
    if (this.port) {
      this.port.onmessage = null;
      this.port.close?.();
      this.port = null;
    }
    this.world = "";
    this.availableTopics = [];
    this.loadedPlugins = [];
    this.sceneTreeEntities = [];
    this.readyWarnings = [];
    this.readyCameraPose = null;
    this.pendingRequests.clear();
    this.setStatus("disconnected");
  }

  public subscribe(topic: string, cb: TopicCallback): () => void {
    let set = this.subscribers.get(topic);
    const isFirst = !set;
    if (!set) {
      set = new Set<TopicCallback>();
      this.subscribers.set(topic, set);
    }
    set.add(cb);
    if (isFirst && this.port) {
      this.port.postMessage({ type: "sub", topic });
    }
    return () => this.unsubscribe(topic, cb);
  }

  public unsubscribe(topic: string, cb?: TopicCallback): void {
    const set = this.subscribers.get(topic);
    if (!set) {
      return;
    }
    if (cb) {
      set.delete(cb);
    } else {
      set.clear();
    }
    if (set.size === 0) {
      this.subscribers.delete(topic);
      if (this.port) {
        this.port.postMessage({ type: "unsub", topic });
      }
    }
  }

  public publishObject(
    topic: string,
    msgTypeName: string,
    data: any,
    transfer?: any[],
  ): void {
    if (!this.port) {
      return;
    }
    this.port.postMessage(
      {
        type: "pub",
        topic,
        msg_type: msgTypeName,
        data,
      },
      transfer,
    );
  }

  public requestService(
    service: string,
    msgTypeName: string,
    data: Record<string, any>,
    cb?: (resp: any) => void,
  ): number {
    const reqId = this.nextReqId++;
    if (!this.port) {
      return reqId;
    }
    if (cb) {
      this.pendingRequests.set(reqId, cb);
    }
    this.port.postMessage({
      type: "req",
      req_id: reqId,
      service,
      msg_type: msgTypeName,
      data,
    });
    return reqId;
  }

  public postRaw(message: any, transfer?: any[]): void {
    this.port?.postMessage(message, transfer);
  }

  private setStatus(next: string): void {
    if (this.status !== next) {
      this.status = next;
      for (const cb of this.statusListeners) {
        cb(next);
      }
    }
  }

  private handleMessage(msg: any): void {
    if (!msg || typeof msg !== "object") {
      return;
    }
    switch (msg.type) {
      case "ready": {
        if (typeof msg.world === "string") {
          this.world = msg.world;
        }
        if (Array.isArray(msg.topics)) {
          this.availableTopics = msg.topics;
        }
        if (Array.isArray(msg.plugins)) {
          this.loadedPlugins = msg.plugins.map((p: any) => ({
            name: String(p.name ?? ""),
            filename: String(p.filename ?? ""),
            model: String(p.model ?? ""),
            topics: Array.isArray(p.topics) ? p.topics.map(String) : [],
          }));
        } else {
          this.loadedPlugins = [];
        }
        if (Array.isArray(msg.entities)) {
          this.sceneTreeEntities = msg.entities as SceneTreeEntityInfo[];
        }
        if (Array.isArray(msg.warnings)) {
          this.readyWarnings = msg.warnings.map(String);
        } else {
          this.readyWarnings = [];
        }
        if (
          (Array.isArray(msg.camera_pose) && msg.camera_pose.length >= 6) ||
          typeof msg.camera_pose === "string"
        ) {
          this.readyCameraPose = msg.camera_pose;
        } else {
          this.readyCameraPose = null;
        }
        if (this.port) {
          for (const topic of this.subscribers.keys()) {
            this.port.postMessage({ type: "sub", topic });
          }
        }
        this.setStatus("ready");
        for (const cb of this.readyListeners) {
          cb();
        }
        break;
      }
      case "topics": {
        if (Array.isArray(msg.topics)) {
          this.availableTopics = msg.topics;
        }
        break;
      }
      case "scene_info": {
        if (typeof msg.world === "string" && msg.world) {
          this.world = msg.world;
        }
        const payload = msg.scene ?? msg.data ?? null;
        if (payload && Array.isArray(payload.entities)) {
          this.sceneTreeEntities = payload.entities as SceneTreeEntityInfo[];
        } else if (Array.isArray(msg.entities)) {
          this.sceneTreeEntities = msg.entities as SceneTreeEntityInfo[];
        }
        for (const cb of this.sceneInfoListeners) {
          cb(payload);
        }
        if (this.status !== "ready") {
          this.setStatus("ready");
        }
        break;
      }
      case "pub": {
        const topicName = String(msg.topic ?? "");
        const cbs = this.subscribers.get(topicName);
        if (cbs) {
          for (const cb of cbs) {
            cb(msg.data);
          }
        }
        break;
      }
      case "rep":
      case "res": {
        const reqId = Number(msg.req_id);
        const resolver = this.pendingRequests.get(reqId);
        if (resolver) {
          this.pendingRequests.delete(reqId);
          resolver(msg.data ?? msg);
        }
        break;
      }
      case "log": {
        const rawLevel = String(msg.level ?? "info").toLowerCase();
        const level: "info" | "warn" | "error" =
          rawLevel === "error" || rawLevel === "err"
            ? "error"
            : rawLevel === "warn" || rawLevel === "warning"
              ? "warn"
              : "info";
        const entry: WorkerLogEntry = {
          level,
          source: String(msg.source ?? "sim"),
          message: String(msg.message ?? ""),
        };
        for (const cb of this.logListeners) {
          cb(entry);
        }
        break;
      }
      case "error": {
        const errText = String(msg.message ?? "Worker transport error");
        for (const cb of this.errorListeners) {
          cb(errText);
        }
        if (msg.fatal) {
          this.setStatus("error");
        }
        break;
      }
      default:
        break;
    }
  }
}
