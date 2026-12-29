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

/**
 * The image sizes VIO can track on, for a list: the cameras' own, then smaller ones in the same
 * proportions. VIO never enlarges images, so a saved width the cameras do not exceed is full size.
 */
export const trackingSizes = (
  camera: { width: number; height: number } | undefined,
  saved: number
): { name: string; value: number }[] => {
  const widths = [1280, 960, 800, 640, 480, 320].filter((w) => !camera || w < camera.width);
  const full = camera && saved >= camera.width ? saved : 0;
  if (saved > 0 && saved !== full && !widths.includes(saved)) widths.push(saved);
  widths.sort((a, b) => b - a);
  const name = (w: number) => (camera ? `${w}x${Math.round((camera.height * w) / camera.width)}` : `${w} wide`);
  return [
    { name: camera ? `${camera.width}x${camera.height} (full size)` : "Full size", value: full },
    ...widths.map((w) => ({ name: name(w), value: w }))
  ];
};

/** How far a direction in the IMU's axes is from the nearest of them (deg): 0 for an IMU mounted square */
export const degreesFromAxis = (direction: number[]): number =>
  (Math.acos(Math.min(1, Math.max(...direction.map(Math.abs)) / Math.hypot(...direction))) * 180) / Math.PI;
