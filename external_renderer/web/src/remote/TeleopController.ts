/**
 * Simultaneous multi-key WASD / Arrow-key differential-drive teleop combiner.
 *
 * Tracks all held directional keys in a `Set` so combinations like `W+A`,
 * `W+D`, `S+A`, `S+D` combine linear and angular velocities smoothly, and
 * releasing one key preserves the remaining held direction(s) cleanly.
 */

export interface TeleopDirections {
  forward: boolean;
  backward: boolean;
  left: boolean;
  right: boolean;
}

export interface TeleopTwistOutput {
  linearX: number;
  angularZ: number;
  active: boolean;
  directions: TeleopDirections;
}

export interface TeleopKeyConfig {
  maxLinear?: number;
  maxReverse?: number;
  maxAngular?: number;
}

const KEY_TO_DIR: Readonly<Record<string, keyof TeleopDirections>> = {
  w: "forward",
  arrowup: "forward",
  s: "backward",
  arrowdown: "backward",
  a: "left",
  arrowleft: "left",
  d: "right",
  arrowright: "right",
};

export function normalizeTeleopKey(rawKey: string): string | null {
  if (typeof rawKey !== "string") return null;
  const lower = rawKey.toLowerCase();
  if (lower in KEY_TO_DIR) return lower;
  return null;
}

/**
 * Computes combined `(linearX, angularZ)` twist from a set of held keys.
 */
export function computeTeleopTwist(
  heldKeys: ReadonlySet<string>,
  config: TeleopKeyConfig = {},
): TeleopTwistOutput {
  const maxLin = config.maxLinear ?? 0.8;
  const maxRev = config.maxReverse ?? 0.6;
  const maxAng = config.maxAngular ?? 1.2;

  const directions: TeleopDirections = {
    forward: false,
    backward: false,
    left: false,
    right: false,
  };

  for (const raw of heldKeys) {
    const dir = KEY_TO_DIR[raw.toLowerCase()];
    if (dir) {
      directions[dir] = true;
    }
  }

  let linearX = 0;
  if (directions.forward && !directions.backward) {
    linearX = maxLin;
  } else if (directions.backward && !directions.forward) {
    linearX = -maxRev;
  }

  let angularZ = 0;
  if (directions.left && !directions.right) {
    angularZ = maxAng;
  } else if (directions.right && !directions.left) {
    angularZ = -maxAng;
  }

  const active =
    directions.forward ||
    directions.backward ||
    directions.left ||
    directions.right;

  return { linearX, angularZ, active, directions };
}

export class TeleopKeyState {
  private readonly held = new Set<string>();
  private readonly config: TeleopKeyConfig;

  constructor(config: TeleopKeyConfig = {}) {
    this.config = config;
  }

  public keyDown(rawKey: string): (TeleopTwistOutput & { changed: boolean }) | null {
    const norm = normalizeTeleopKey(rawKey);
    if (!norm) return null;
    const prev = this.compute();
    const had = this.held.has(norm);
    this.held.add(norm);
    const next = this.compute();
    const changed =
      !had ||
      next.linearX !== prev.linearX ||
      next.angularZ !== prev.angularZ;
    return { ...next, changed };
  }

  public keyUp(rawKey: string): (TeleopTwistOutput & { changed: boolean }) | null {
    const norm = normalizeTeleopKey(rawKey);
    if (!norm) return null;
    const prev = this.compute();
    const removed = this.held.delete(norm);
    const next = this.compute();
    const changed =
      removed ||
      next.linearX !== prev.linearX ||
      next.angularZ !== prev.angularZ;
    return { ...next, changed };
  }

  public clear(): TeleopTwistOutput & { hadHeld: boolean } {
    const hadHeld = this.held.size > 0;
    this.held.clear();
    return { ...this.compute(), hadHeld };
  }

  public isActive(): boolean {
    return this.held.size > 0;
  }

  public getHeldKeys(): string[] {
    return Array.from(this.held);
  }

  public compute(): TeleopTwistOutput {
    return computeTeleopTwist(this.held, this.config);
  }
}
