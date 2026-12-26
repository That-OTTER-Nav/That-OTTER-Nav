/** Heading of a quaternion [w, x, y, z], in degrees. */
export const quaternionYawDeg = (q: number[]): number =>
  (Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3])) * 180) / Math.PI;

const same = (a: unknown, b: unknown): boolean => JSON.stringify(a) === JSON.stringify(b);

/**
 * Takes over what changed on the server into a form that is being edited, and leaves what the user
 * has changed in it alone. The server wins where both changed.
 */
export const mergeServerChanges = <T extends object>(draft: T, before: T, now: T): T => {
  const out = { ...draft };
  for (const key of Object.keys(now) as (keyof T)[]) {
    if (!same(before[key], now[key])) out[key] = structuredClone(now[key]);
  }
  return out;
};

/** Whether every number in a form is filled in. */
export const numbersComplete = (value: unknown): boolean => {
  if (typeof value === "number") return Number.isFinite(value);
  if (value !== null && typeof value === "object") return Object.values(value).every(numbersComplete);
  return true;
};

/** A size as people read it: 512 MB, 3.4 GB. */
export const formatBytes = (bytes: number): string =>
  bytes < 999.5e6 ? `${Math.round(bytes / 1e6)} MB` : `${(bytes / 1e9).toFixed(1)} GB`;

/** A duration as minutes and seconds: 2:05. */
export const formatDuration = (seconds: number): string => {
  const s = Math.floor(seconds);
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`;
};

/** Adds a point to a path, thinning the older part once it is long. */
export const appendToPath = (path: [number, number][], x: number, y: number, maxPoints = 600): [number, number][] => {
  const last = path[path.length - 1];
  if (last && Math.hypot(last[0] - x, last[1] - y) < 0.01) return path;
  const kept = path.length >= maxPoints ? path.filter((_, i) => i % 2 === 0) : path;
  return [...kept, [x, y]];
};
