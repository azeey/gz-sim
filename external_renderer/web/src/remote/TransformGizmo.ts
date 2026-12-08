import { CameraPoseInfo, EntityPoseInfo, QuatTuple, Vec3Tuple } from "./types";

/**
 * Transform gizmo modes matching Wasm `set_transform_gizmo(mode, ...)`.
 */
export const GIZMO_MODE = {
  NONE: 0,
  TRANSLATE: 1,
  ROTATE: 2,
} as const;

export type GizmoModeCode = (typeof GIZMO_MODE)[keyof typeof GIZMO_MODE];

/**
 * Transform gizmo axis codes matching Wasm `set_transform_gizmo(..., active_axis)`.
 */
export const GIZMO_AXIS = {
  NONE: 0,
  X: 1,
  Y: 2,
  Z: 3,
  XY: 4,
} as const;

export type GizmoAxisCode = (typeof GIZMO_AXIS)[keyof typeof GIZMO_AXIS];

export interface Ray3 {
  origin: Vec3Tuple;
  dir: Vec3Tuple;
}

const WORLD_AXES: Record<1 | 2 | 3, Vec3Tuple> = {
  1: [1, 0, 0],
  2: [0, 1, 0],
  3: [0, 0, 1],
};

function dot3(a: Vec3Tuple, b: Vec3Tuple): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function sub3(a: Vec3Tuple, b: Vec3Tuple): Vec3Tuple {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function add3(a: Vec3Tuple, b: Vec3Tuple): Vec3Tuple {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function scale3(v: Vec3Tuple, s: number): Vec3Tuple {
  return [v[0] * s, v[1] * s, v[2] * s];
}

function cross3(a: Vec3Tuple, b: Vec3Tuple): Vec3Tuple {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function len3(v: Vec3Tuple): number {
  return Math.hypot(v[0], v[1], v[2]);
}

function normalize3(v: Vec3Tuple): Vec3Tuple {
  const l = len3(v);
  if (l < 1e-9) return [1, 0, 0];
  return [v[0] / l, v[1] / l, v[2] / l];
}

export function normalizeQuat(q: QuatTuple): QuatTuple {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (n < 1e-9) return [0, 0, 0, 1];
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/**
 * Hamilton quaternion multiplication `a * b` in `[x, y, z, w]` convention.
 */
export function mulQuat(a: QuatTuple, b: QuatTuple): QuatTuple {
  const [ax, ay, az, aw] = a;
  const [bx, by, bz, bw] = b;
  return normalizeQuat([
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ]);
}

/**
 * Builds a unit quaternion rotating by `angleRad` around unit `axis`.
 */
export function axisAngleToQuat(axis: Vec3Tuple, angleRad: number): QuatTuple {
  const u = normalize3(axis);
  const half = angleRad * 0.5;
  const s = Math.sin(half);
  return normalizeQuat([u[0] * s, u[1] * s, u[2] * s, Math.cos(half)]);
}

/**
 * Rotates a 3D vector by unit quaternion `[qx, qy, qz, qw]`.
 */
export function rotateVecByQuat(v: Vec3Tuple, q: QuatTuple): Vec3Tuple {
  const [qx, qy, qz, qw] = q;
  const [vx, vy, vz] = v;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  ];
}

/**
 * Converts a Gazebo Z-up unit quaternion `[qx, qy, qz, qw]` into extrinsic XYZ /
 * intrinsic ZYX Euler angles `[roll, pitch, yaw]` in radians (exact inverse of
 * `eulerRpyToQuat`).
 */
export function quatToEulerRpy(q: QuatTuple): Vec3Tuple {
  const [x, y, z, w] = normalizeQuat(q);
  const sinrCosp = 2 * (w * x + y * z);
  const cosrCosp = 1 - 2 * (x * x + y * y);
  const roll = Math.atan2(sinrCosp, cosrCosp);

  const sinp = 2 * (w * y - z * x);
  const pitch =
    Math.abs(sinp) >= 1 ? Math.sign(sinp) * (Math.PI * 0.5) : Math.asin(sinp);

  const sinyCosp = 2 * (w * z + x * y);
  const cosyCosp = 1 - 2 * (y * y + z * z);
  const yaw = Math.atan2(sinyCosp, cosyCosp);

  return [roll, pitch, yaw];
}

/**
 * Constructs a world-space Gazebo Z-up ray from normalized viewport coordinates
 * `(u, v)` in `[0, 1]^2` (`u=0` left, `v=0` top) using Gazebo camera convention
 * (`+X` forward, `+Y` left, `+Z` up).
 */
export function cameraRayFromUv(
  cam: CameraPoseInfo,
  u: number,
  v: number,
): Ray3 {
  const aspect =
    cam.aspect > 0
      ? cam.aspect
      : cam.height > 0
        ? cam.width / cam.height
        : 1.5;
  const hfov = Math.max(0.05, Math.min(3.0, cam.hfovRad || 1.0472));
  const tanHalfH = Math.tan(hfov * 0.5);
  const tanHalfV = tanHalfH / aspect;

  const ndcX = 2 * u - 1;
  const ndcY = 1 - 2 * v;
  const localDir = normalize3([1.0, -ndcX * tanHalfH, ndcY * tanHalfV]);
  const worldDir = normalize3(rotateVecByQuat(localDir, cam.quat));

  return {
    origin: [cam.pos[0], cam.pos[1], cam.pos[2]],
    dir: worldDir,
  };
}

/**
 * Computes a legible world-space gizmo scale from entity AABB radius and camera
 * distance so the gizmo stays easy to grab for both small props and large robots.
 */
export function computeGizmoScale(
  pose: Pick<EntityPoseInfo, "pos" | "radius">,
  cam: CameraPoseInfo | null,
): number {
  const baseRadius = Math.max(0.25, Number(pose.radius) || 0.5);
  let camBased = baseRadius * 1.15;
  if (cam) {
    const dist = len3(sub3(pose.pos, cam.pos));
    if (Number.isFinite(dist) && dist > 0.1) {
      camBased = Math.max(baseRadius * 1.05, dist * 0.14);
    }
  }
  return Math.max(0.35, Math.min(4.0, camBased));
}

/**
 * Closest distance between a ray `(origin, dir)` (`t >= 0`) and a line segment
 * `[segA, segB]`. Also returns ray parameter `rayT` and segment parameter `segU`.
 */
export function rayToSegmentDistance(
  ray: Ray3,
  segA: Vec3Tuple,
  segB: Vec3Tuple,
): { dist: number; rayT: number; segU: number } {
  const u = ray.dir;
  const v = sub3(segB, segA);
  const w0 = sub3(ray.origin, segA);
  const a = dot3(u, u);
  const b = dot3(u, v);
  const c = dot3(v, v);
  const d = dot3(u, w0);
  const e = dot3(v, w0);
  const denom = a * c - b * b;

  let rayT = 0;
  let segU = 0;
  if (denom < 1e-8) {
    segU = c > 1e-8 ? Math.max(0, Math.min(1, e / c)) : 0;
    const ptOnSeg = add3(segA, scale3(v, segU));
    rayT = Math.max(0, dot3(sub3(ptOnSeg, ray.origin), u));
  } else {
    rayT = (b * e - c * d) / denom;
    segU = (a * e - b * d) / denom;
    if (segU < 0) {
      segU = 0;
      rayT = Math.max(0, -d / a);
    } else if (segU > 1) {
      segU = 1;
      rayT = Math.max(0, (b - d) / a);
    } else if (rayT < 0) {
      rayT = 0;
      segU = Math.max(0, Math.min(1, e / c));
    }
  }

  const pRay = add3(ray.origin, scale3(u, rayT));
  const pSeg = add3(segA, scale3(v, segU));
  return {
    dist: len3(sub3(pRay, pSeg)),
    rayT,
    segU,
  };
}

/**
 * Intersects a ray with a plane `(planePoint, planeNormal)`. Returns the 3D hit
 * point and positive ray parameter `t`, or `null` if nearly parallel or behind.
 */
export function intersectRayPlane(
  ray: Ray3,
  planePoint: Vec3Tuple,
  planeNormal: Vec3Tuple,
): { point: Vec3Tuple; t: number } | null {
  const denom = dot3(ray.dir, planeNormal);
  if (Math.abs(denom) < 1e-5) {
    return null;
  }
  const t = dot3(sub3(planePoint, ray.origin), planeNormal) / denom;
  if (!Number.isFinite(t) || t <= 0.01) {
    return null;
  }
  return {
    point: add3(ray.origin, scale3(ray.dir, t)),
    t,
  };
}

/**
 * Closest scalar coordinate `s` along infinite line `lineOrigin + s * lineDir`
 * to `ray` (used for 1D axis dragging).
 */
export function projectRayOntoAxis(
  ray: Ray3,
  lineOrigin: Vec3Tuple,
  lineDir: Vec3Tuple,
): number | null {
  const u = ray.dir;
  const v = normalize3(lineDir);
  const w0 = sub3(ray.origin, lineOrigin);
  const a = dot3(u, u);
  const b = dot3(u, v);
  const c = dot3(v, v);
  const d = dot3(u, w0);
  const e = dot3(v, w0);
  const denom = a * c - b * b;
  if (Math.abs(denom) < 1e-6) {
    return null;
  }
  const s = (a * e - b * d) / denom;
  return Number.isFinite(s) ? s : null;
}

/**
 * Analytical hit-test against a Translate gizmo (center XY handle + X/Y/Z arrows).
 */
export function hitTestTranslateGizmo(
  ray: Ray3,
  origin: Vec3Tuple,
  scale: number,
): GizmoAxisCode {
  const s = Math.max(0.1, scale);
  // 1. Center handle sphere -> XY ground-plane drag
  const toCenter = sub3(origin, ray.origin);
  const centerT = dot3(toCenter, ray.dir);
  if (centerT > 0.01) {
    const closest = add3(ray.origin, scale3(ray.dir, centerT));
    if (len3(sub3(closest, origin)) <= 0.17 * s) {
      return GIZMO_AXIS.XY;
    }
  }

  // 2. X, Y, Z axis arrow segments (starting just outside center handle to tip)
  const threshold = 0.14 * s;
  let bestAxis: GizmoAxisCode = GIZMO_AXIS.NONE;
  let bestScore = Infinity;

  for (const axisCode of [GIZMO_AXIS.X, GIZMO_AXIS.Y, GIZMO_AXIS.Z] as const) {
    const dir = WORLD_AXES[axisCode];
    const segA = add3(origin, scale3(dir, 0.12 * s));
    const segB = add3(origin, scale3(dir, 1.08 * s));
    const hit = rayToSegmentDistance(ray, segA, segB);
    if (hit.dist <= threshold && hit.rayT > 0.01) {
      // Tie-break slightly favoring closer hits along the ray
      const score = hit.dist + hit.rayT * 1e-4;
      if (score < bestScore) {
        bestScore = score;
        bestAxis = axisCode;
      }
    }
  }

  return bestAxis;
}

/**
 * Analytical hit-test against a Rotate gizmo (3 orthogonal rings in YZ, XZ, XY).
 */
export function hitTestRotateGizmo(
  ray: Ray3,
  origin: Vec3Tuple,
  scale: number,
): GizmoAxisCode {
  const r = Math.max(0.1, scale);
  const band = 0.17 * r;
  let bestAxis: GizmoAxisCode = GIZMO_AXIS.NONE;
  let bestT = Infinity;

  for (const axisCode of [GIZMO_AXIS.X, GIZMO_AXIS.Y, GIZMO_AXIS.Z] as const) {
    const normal = WORLD_AXES[axisCode];
    const hit = intersectRayPlane(ray, origin, normal);
    if (!hit) continue;
    const radial = len3(sub3(hit.point, origin));
    if (Math.abs(radial - r) <= band && hit.t < bestT) {
      bestT = hit.t;
      bestAxis = axisCode;
    }
  }

  return bestAxis;
}

function snapValue(val: number, step: number): number {
  if (!Number.isFinite(step) || step <= 0) return val;
  return Math.round(val / step) * step;
}

/**
 * Computes the updated entity world position `[x, y, z]` while dragging a
 * Translate gizmo axis (`X`, `Y`, `Z`, or `XY` plane).
 */
export function computeTranslateDragPos(
  currentRay: Ray3,
  startRay: Ray3,
  startPos: Vec3Tuple,
  axis: GizmoAxisCode,
  snapMeters: number = 0,
): Vec3Tuple {
  if (axis === GIZMO_AXIS.XY) {
    const hit0 = intersectRayPlane(startRay, startPos, [0, 0, 1]);
    const hit1 = intersectRayPlane(currentRay, startPos, [0, 0, 1]);
    if (!hit0 || !hit1) return [...startPos] as Vec3Tuple;
    const dx = snapValue(hit1.point[0] - hit0.point[0], snapMeters);
    const dy = snapValue(hit1.point[1] - hit0.point[1], snapMeters);
    return [startPos[0] + dx, startPos[1] + dy, startPos[2]];
  }

  if (axis === GIZMO_AXIS.X || axis === GIZMO_AXIS.Y || axis === GIZMO_AXIS.Z) {
    const dir = WORLD_AXES[axis];
    const s0 = projectRayOntoAxis(startRay, startPos, dir);
    const s1 = projectRayOntoAxis(currentRay, startPos, dir);
    if (s0 === null || s1 === null) return [...startPos] as Vec3Tuple;
    const delta = snapValue(s1 - s0, snapMeters);
    return [
      startPos[0] + dir[0] * delta,
      startPos[1] + dir[1] * delta,
      startPos[2] + dir[2] * delta,
    ];
  }

  return [...startPos] as Vec3Tuple;
}

/**
 * Computes the updated entity world orientation `[qx, qy, qz, qw]` while
 * dragging a Rotate gizmo ring (`X`, `Y`, or `Z`).
 */
export function computeRotateDragQuat(
  currentRay: Ray3,
  startRay: Ray3,
  origin: Vec3Tuple,
  startQuat: QuatTuple,
  axis: GizmoAxisCode,
  snapRad: number = 0,
  fallbackDeltaPx: number = 0,
): QuatTuple {
  if (axis !== GIZMO_AXIS.X && axis !== GIZMO_AXIS.Y && axis !== GIZMO_AXIS.Z) {
    return normalizeQuat(startQuat);
  }
  const axisVec = WORLD_AXES[axis];
  const hit0 = intersectRayPlane(startRay, origin, axisVec);
  const hit1 = intersectRayPlane(currentRay, origin, axisVec);

  let angleRad = 0;
  if (hit0 && hit1) {
    const v0 = sub3(hit0.point, origin);
    const v1 = sub3(hit1.point, origin);
    if (len3(v0) > 1e-4 && len3(v1) > 1e-4) {
      const n0 = normalize3(v0);
      const n1 = normalize3(v1);
      const sinA = dot3(axisVec, cross3(n0, n1));
      const cosA = dot3(n0, n1);
      angleRad = Math.atan2(sinA, cosA);
    }
  } else if (Number.isFinite(fallbackDeltaPx) && fallbackDeltaPx !== 0) {
    angleRad = fallbackDeltaPx * 0.01;
  }

  if (snapRad > 0) {
    angleRad = snapValue(angleRad, snapRad);
  }
  if (!Number.isFinite(angleRad) || Math.abs(angleRad) < 1e-7) {
    return normalizeQuat(startQuat);
  }
  return mulQuat(axisAngleToQuat(axisVec, angleRad), startQuat);
}
