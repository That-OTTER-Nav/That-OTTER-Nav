export interface ProgramFile {
  version: string;
  arch: string;
}

// that-otter-nav-2026-R303-linuxarm64.jar, or PhotonVision's photonvision-v2026.3.4-linuxarm64.jar, to go back to it
const programFileRegex = /^(?:that-otter-nav|photonvision)-((?:dev-)?v?20\d\d[\w.-]*)-((?:linux|win|mac)\w+)\.jar$/;

/** The version and platform in the name of a program's jar file, or null if it is something else. */
export const parseProgramFileName = (name: string): ProgramFile | null => {
  const match = name.match(programFileRegex);
  return match ? { version: match[1], arch: match[2] } : null;
};

/** The FRC year that a version starts with: 2026 for 2026-R303, dev-2026-R303-3-gf922466 and v2026.3.4. */
export const versionYear = (version: string | undefined): string | undefined =>
  version?.match(/^(?:dev-)?v?(20\d\d)(?!\d)/)?.[1];
