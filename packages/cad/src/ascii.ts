import type {
  KhrCadBodySpec,
  KhrCadDocument,
  KhrCadJointSpec,
  KhrCadParam,
  KhrCadSolid,
  KhrCadSurfaceSpec,
  KhrCadVec2Expr,
  KhrCadVec3Expr,
} from "./index.js";
import type { Vec2, Vec3 } from "./mesh.js";

// ============================================================================
// 1. Public Types & Math Diagnostic Structures
// ============================================================================

export interface Asc2KhrOptions {
  /** Document name override (defaults to semantic title or `"asc2khr_design"`). */
  name?: string;
  /** World meters per ASCII column cell (default `0.12`). */
  cellWidthM?: number;
  /** World meters per ASCII row cell (default `0.14` to respect ~1:1.17 terminal aspect ratio). */
  cellHeightM?: number;
  /** Sub-cell raster supersampling factor for EDT / Poisson / Marching Squares (default `5`). */
  supersample?: number;
  /** Default Z-inflation depth multiplier relative to medial radius (default `0.65`). */
  inflationRatio?: number;
  /** Maximum Poisson SOR solver iterations (default `220`). */
  poissonMaxIters?: number;
}

export interface ManifoldMetrics {
  vertices: number;
  edges: number;
  faces: number;
  boundaryEdges: number;
  eulerCharacteristic: number;
  genus: number;
  signedVolumeM3: number;
  surfaceAreaM2: number;
  watertight: boolean;
}

export interface Asc2KhrComponentReport {
  id: string;
  kind: "ground" | "wheel" | "rotor" | "dome" | "perforated_frame" | "organic_inflated" | "emoji_macro" | "strut";
  cellCount: number;
  holeCount: number;
  maxEdtRadiusM: number;
  maxPoissonZ: number;
  contourVertices: number;
  manifold?: ManifoldMetrics;
}

export interface Asc2KhrReport {
  document: KhrCadDocument;
  expandedAscii: string;
  emojiMacrosUsed: string[];
  components: Asc2KhrComponentReport[];
  kinematics: {
    totalBodies: number;
    fixedBodies: number;
    dynamicBodies: number;
    revoluteJoints: number;
    prismaticJoints: number;
    sphericalJoints: number;
    fixedJoints: number;
    /** Planar Grübler–Kutzbach mobility index: M = 3(L - 1) - 2*J1 - J2 */
    grublerMobilityDof: number;
  };
  mathSummary: {
    totalSignedVolumeM3: number;
    watertightComponents: number;
    totalHoleContours: number;
  };
}

// ============================================================================
// 2. Drawing macro library
// ============================================================================

export interface DrawingMacro {
  name: string;
  ascii: readonly string[];
  role?: string;
  jointKind?: "revolute" | "fixed";
  driveVel?: number;
  solids(scaleM: number): KhrCadSolid[];
}
type Library = Readonly<Record<string, DrawingMacro>>;
const graphemeSegmenter =
  typeof Intl !== "undefined" && "Segmenter" in Intl
    ? new Intl.Segmenter(undefined, { granularity: "grapheme" })
    : null;

export function splitGraphemes(line: string): string[] {
  if (!graphemeSegmenter) return Array.from(line);
  return Array.from(graphemeSegmenter.segment(line), (s) => s.segment);
}


// ============================================================================
// 3. Hard Math Core: 2D Supersampling, O(N) EDT, Poisson SOR & Marching Squares
// ============================================================================

export interface RasterField {
  width: number;
  height: number;
  /** 1 = inside solid domain Omega, 0 = exterior air or cavity. */
  omega: Uint8Array;
  /** Distinct hole mask (1 = enclosed interior cavity). */
  holesMask: Uint8Array;
  /** Number of enclosed interior topological holes found by flood-fill. */
  holeCount: number;
  /** Exact Euclidean distance (in subpixels) to nearest boundary exterior cell. */
  edt: Float64Array;
  /** Solution u to discrete Poisson PDE nabla^2 u = -1, u|_boundary = 0. */
  poisson: Float64Array;
  /** Medial axis ridge mask (local maxima of EDT). */
  medialAxis: Uint8Array;
  maxEdt: number;
  maxPoisson: number;
}

function drawSubLine(
  buf: Uint8Array,
  w: number,
  h: number,
  x0: number,
  y0: number,
  x1: number,
  y1: number,
  radius = 0,
): void {
  const steps = Math.max(1, Math.ceil(Math.hypot(x1 - x0, y1 - y0) * 2));
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const cx = Math.round(x0 + (x1 - x0) * t);
    const cy = Math.round(y0 + (y1 - y0) * t);
    for (let dy = -radius; dy <= radius; dy++) {
      for (let dx = -radius; dx <= radius; dx++) {
        const px = cx + dx;
        const py = cy + dy;
        if (px >= 0 && px < w && py >= 0 && py < h) buf[py * w + px] = 1;
      }
    }
  }
}

function rasterizeGlyphIntoSubgrid(
  buf: Uint8Array,
  w: number,
  h: number,
  gx: number,
  gy: number,
  S: number,
  ch: string,
): void {
  const x0 = gx * S;
  const y0 = gy * S;
  const xm = x0 + Math.floor(S * 0.5);
  const ym = y0 + Math.floor(S * 0.5);
  const x1 = x0 + S - 1;
  const y1 = y0 + S - 1;

  switch (ch) {
    case "-":
      drawSubLine(buf, w, h, x0, ym, x1, ym, 1);
      break;
    case "_":
      drawSubLine(buf, w, h, x0, y1 - 1, x1, y1 - 1, 1);
      break;
    case "=":
      drawSubLine(buf, w, h, x0, y0 + 1, x1, y0 + 1, 1);
      drawSubLine(buf, w, h, x0, y1 - 1, x1, y1 - 1, 1);
      break;
    case "|":
      drawSubLine(buf, w, h, xm, y0, xm, y1, 1);
      break;
    case "/":
      drawSubLine(buf, w, h, x0, y1, x1, y0, 1);
      break;
    case "\\":
      drawSubLine(buf, w, h, x0, y0, x1, y1, 1);
      break;
    case "(":
    case "<":
      drawSubLine(buf, w, h, x1, y0, x0, ym, 1);
      drawSubLine(buf, w, h, x0, ym, x1, y1, 1);
      break;
    case ")":
    case ">":
      drawSubLine(buf, w, h, x0, y0, x1, ym, 1);
      drawSubLine(buf, w, h, x1, ym, x0, y1, 1);
      break;
    case "[":
    case "{":
      drawSubLine(buf, w, h, x1, y0, x0, y0, 1);
      drawSubLine(buf, w, h, x0, y0, x0, y1, 1);
      drawSubLine(buf, w, h, x0, y1, x1, y1, 1);
      break;
    case "]":
    case "}":
      drawSubLine(buf, w, h, x0, y0, x1, y0, 1);
      drawSubLine(buf, w, h, x1, y0, x1, y1, 1);
      drawSubLine(buf, w, h, x1, y1, x0, y1, 1);
      break;
    case "+":
      drawSubLine(buf, w, h, x0, ym, x1, ym, 1);
      drawSubLine(buf, w, h, xm, y0, xm, y1, 1);
      break;
    case '"':
    case "'":
    case "`":
    case "~":
      drawSubLine(buf, w, h, x0, y0 + 1, x1, y0 + 1, 0);
      break;
    case ".":
    case ",":
      drawSubLine(buf, w, h, x0, y1 - 1, x1, y1 - 1, 0);
      break;
    case "#":
    case "*":
    case "@":
      for (let py = y0; py <= y1; py++) {
        for (let px = x0; px <= x1; px++) buf[py * w + px] = 1;
      }
      break;
    case "O":
    case " ":
      // `O` acts as an interior cutout / air void inside perforated frames (`| O O |`).
      break;
    default:
      // Solid interior pixel block for letters/markers inside a component
      drawSubLine(buf, w, h, x0 + 1, ym, x1 - 1, ym, 1);
      break;
  }
}

/**
 * Exact O(N) Felzenszwalb–Huttenlocher 2D Euclidean Distance Transform.
 * Computes Euclidean distance from every interior pixel (omega[i] === 1)
 * to the nearest exterior pixel (omega[j] === 0).
 */
export function exactEdt2D(omega: Uint8Array, width: number, height: number): Float64Array {
  const INF = 1e18;
  const g = new Float64Array(width * height);
  const v = new Int32Array(Math.max(width, height));
  const z = new Float64Array(Math.max(width, height) + 1);
  const f = new Float64Array(Math.max(width, height));

  // Pass 1: 1D squared distance transform along columns
  for (let x = 0; x < width; x++) {
    let best = INF;
    for (let y = 0; y < height; y++) {
      best = omega[y * width + x] === 0 ? 0 : best + 1;
      g[y * width + x] = best * best;
    }
    best = INF;
    for (let y = height - 1; y >= 0; y--) {
      best = omega[y * width + x] === 0 ? 0 : best + 1;
      const d2 = best * best;
      if (d2 < g[y * width + x]!) g[y * width + x] = d2;
    }
  }

  // Pass 2: Parabola lower-envelope along rows
  const out = new Float64Array(width * height);
  for (let y = 0; y < height; y++) {
    const rowOff = y * width;
    for (let q = 0; q < width; q++) f[q] = g[rowOff + q]!;
    let k = 0;
    v[0] = 0;
    z[0] = -INF;
    z[1] = INF;
    for (let q = 1; q < width; q++) {
      let s = 0;
      while (true) {
        const vk = v[k]!;
        s = (f[q]! + q * q - (f[vk]! + vk * vk)) / (2 * q - 2 * vk);
        if (s > z[k]!) break;
        k--;
      }
      k++;
      v[k] = q;
      z[k] = s;
      z[k + 1] = INF;
    }
    k = 0;
    for (let q = 0; q < width; q++) {
      while (z[k + 1]! < q) k++;
      const vk = v[k]!;
      const dx = q - vk;
      out[rowOff + q] = Math.sqrt(dx * dx + f[vk]!);
    }
  }
  return out;
}

/**
 * Solves the 2D Elliptic Poisson PDE:  nabla^2 u = -1  on Omega,  u|_{dOmega} = 0
 * via Red–Black Gauss–Seidel Successive Over-Relaxation (SOR).
 */
export function solvePoissonInflation2D(
  omega: Uint8Array,
  width: number,
  height: number,
  maxIters = 220,
): { field: Float64Array; maxVal: number } {
  const u = new Float64Array(width * height);
  const nScale = Math.max(8, Math.max(width, height));
  const rho = Math.cos(Math.PI / nScale);
  const omegaSor = Math.min(1.92, 2 / (1 + Math.sqrt(Math.max(1e-6, 1 - rho * rho))));
  const h2 = 1.0;

  for (let iter = 0; iter < maxIters; iter++) {
    let maxDelta = 0;
    for (let parity = 0; parity < 2; parity++) {
      for (let y = 1; y < height - 1; y++) {
        const row = y * width;
        const xStart = 1 + ((y + parity) & 1);
        for (let x = xStart; x < width - 1; x += 2) {
          const idx = row + x;
          if (omega[idx] === 0) continue;
          const avg = 0.25 * (u[idx - 1]! + u[idx + 1]! + u[idx - width]! + u[idx + width]! + h2);
          const next = u[idx]! + omegaSor * (avg - u[idx]!);
          const delta = Math.abs(next - u[idx]!);
          if (delta > maxDelta) maxDelta = delta;
          u[idx] = next;
        }
      }
    }
    if (maxDelta < 1e-4) break;
  }

  let maxVal = 0;
  for (let i = 0; i < u.length; i++) {
    if (u[i]! > maxVal) maxVal = u[i]!;
  }
  return { field: u, maxVal };
}

/**
 * Builds a supersampled raster domain Omega with topological hole detection,
 * exact Felzenszwalb-Huttenlocher EDT, Medial Axis ridge, and Poisson PDE field.
 */
export function analyzeAsciiShapeField(
  cells: readonly { x: number; y: number; ch: string }[],
  minX: number,
  minY: number,
  cellW: number,
  cellH: number,
  supersample = 5,
  poissonMaxIters = 220,
  fillEnclosedInterior = true,
): RasterField {
  const pad = 2; // padding cells around silhouette so exterior flood-fill is airtight
  const gw = cellW * supersample + pad * 2 * supersample;
  const gh = cellH * supersample + pad * 2 * supersample;
  const stroke = new Uint8Array(gw * gh);

  for (const c of cells) {
    rasterizeGlyphIntoSubgrid(stroke, gw, gh, c.x - minX + pad, c.y - minY + pad, supersample, c.ch);
  }

  // Seal cell-to-cell bridges between adjacent structural ink cells (e.g. `+` to `|` or `-`)
  // so boundary outlines form airtight watertight Jordan curves for interior flood-fill.
  const cellMap = new Set(cells.filter((c) => c.ch !== "O" && c.ch !== " ").map((c) => `${c.x}:${c.y}`));
  for (const c of cells) {
    if (c.ch === "O" || c.ch === " ") continue;
    const gx = (c.x - minX + pad) * supersample + Math.floor(supersample * 0.5);
    const gy = (c.y - minY + pad) * supersample + Math.floor(supersample * 0.5);
    if (cellMap.has(`${c.x + 1}:${c.y}`)) {
      drawSubLine(stroke, gw, gh, gx, gy, gx + supersample, gy, 1);
    }
    if (cellMap.has(`${c.x}:${c.y + 1}`)) {
      drawSubLine(stroke, gw, gh, gx, gy, gx, gy + supersample, 1);
    }
  }

  // Morphological 1-px closing across 1-px diagonal stroke gaps so `/---\` frames seal tightly
  const closed = new Uint8Array(stroke);
  for (let y = 1; y < gh - 1; y++) {
    for (let x = 1; x < gw - 1; x++) {
      const i = y * gw + x;
      if (stroke[i]) continue;
      const diag1 = stroke[i - gw - 1]! & stroke[i + gw + 1]!;
      const diag2 = stroke[i - gw + 1]! & stroke[i + gw - 1]!;
      const cardH = stroke[i - 1]! & stroke[i + 1]!;
      const cardV = stroke[i - gw]! & stroke[i + gw]!;
      if (diag1 || diag2 || cardH || cardV) closed[i] = 1;
    }
  }

  // Flood-fill exterior from border (0, 0)
  const exterior = new Uint8Array(gw * gh);
  const queue = new Int32Array(gw * gh);
  let head = 0;
  let tail = 0;
  exterior[0] = 1;
  queue[tail++] = 0;
  while (head < tail) {
    const idx = queue[head++]!;
    const x = idx % gw;
    const y = (idx / gw) | 0;
    if (x > 0 && !exterior[idx - 1] && !closed[idx - 1]) {
      exterior[idx - 1] = 1;
      queue[tail++] = idx - 1;
    }
    if (x + 1 < gw && !exterior[idx + 1] && !closed[idx + 1]) {
      exterior[idx + 1] = 1;
      queue[tail++] = idx + 1;
    }
    if (y > 0 && !exterior[idx - gw] && !closed[idx - gw]) {
      exterior[idx - gw] = 1;
      queue[tail++] = idx - gw;
    }
    if (y + 1 < gh && !exterior[idx + gw] && !closed[idx + gw]) {
      exterior[idx + gw] = 1;
      queue[tail++] = idx + gw;
    }
  }

  // Separate solid shell vs enclosed cavities; optionally detect true interior holes
  // (`O`, `[ ]` cutouts surrounded by non-empty stroke walls) vs solid filled regions.
  const omega = new Uint8Array(gw * gh);
  const holesMask = new Uint8Array(gw * gh);
  let holeCount = 0;
  const cavityVisited = new Uint8Array(gw * gh);

  for (let i = 0; i < omega.length; i++) {
    if (closed[i]) {
      omega[i] = 1;
    } else if (!exterior[i]) {
      if (!fillEnclosedInterior) {
        holesMask[i] = 1;
      } else {
        omega[i] = 1;
      }
    }
  }

  if (!fillEnclosedInterior) {
    for (let i = 0; i < holesMask.length; i++) {
      if (!holesMask[i] || cavityVisited[i]) continue;
      let area = 0;
      let h = 0;
      let t = 0;
      cavityVisited[i] = 1;
      queue[t++] = i;
      while (h < t) {
        const idx = queue[h++]!;
        area++;
        const x = idx % gw;
        const y = (idx / gw) | 0;
        const nbs = [
          x > 0 ? idx - 1 : -1,
          x + 1 < gw ? idx + 1 : -1,
          y > 0 ? idx - gw : -1,
          y + 1 < gh ? idx + gw : -1,
        ];
        for (const nb of nbs) {
          if (nb >= 0 && holesMask[nb] && !cavityVisited[nb]) {
            cavityVisited[nb] = 1;
            queue[t++] = nb;
          }
        }
      }
      if (area >= supersample * supersample * 0.6) holeCount++;
    }
  }

  const edt = exactEdt2D(omega, gw, gh);
  let maxEdt = 0;
  for (let i = 0; i < edt.length; i++) {
    if (edt[i]! > maxEdt) maxEdt = edt[i]!;
  }

  const { field: poisson, maxVal: maxPoisson } = solvePoissonInflation2D(omega, gw, gh, poissonMaxIters);

  // Medial axis ridge: local maxima in at least one axial or diagonal cross section
  const medialAxis = new Uint8Array(gw * gh);
  for (let y = 1; y < gh - 1; y++) {
    for (let x = 1; x < gw - 1; x++) {
      const i = y * gw + x;
      const d = edt[i]!;
      if (d <= 1.0) continue;
      const ridgeH = d >= edt[i - 1]! && d >= edt[i + 1]!;
      const ridgeV = d >= edt[i - gw]! && d >= edt[i + gw]!;
      if (ridgeH || ridgeV) medialAxis[i] = 1;
    }
  }

  return {
    width: gw,
    height: gh,
    omega,
    holesMask,
    holeCount,
    edt,
    poisson,
    medialAxis,
    maxEdt,
    maxPoisson,
  };
}

// ============================================================================
// 4. Marching Squares Iso-Contour + Ramer–Douglas–Peucker Simplification
// ============================================================================

function rdpSimplify(pts: readonly Vec2[], eps: number): Vec2[] {
  if (pts.length <= 3) return [...pts];
  let maxDist = 0;
  let splitIdx = 0;
  const [ax, ay] = pts[0]!;
  const [bx, by] = pts[pts.length - 1]!;
  const dx = bx - ax;
  const dy = by - ay;
  const lenSq = dx * dx + dy * dy;

  for (let i = 1; i < pts.length - 1; i++) {
    const [px, py] = pts[i]!;
    const d =
      lenSq > 1e-12
        ? Math.abs(dy * px - dx * py + bx * ay - by * ax) / Math.sqrt(lenSq)
        : Math.hypot(px - ax, py - ay);
    if (d > maxDist) {
      maxDist = d;
      splitIdx = i;
    }
  }
  if (maxDist > eps) {
    const left = rdpSimplify(pts.slice(0, splitIdx + 1), eps);
    const right = rdpSimplify(pts.slice(splitIdx), eps);
    return [...left.slice(0, -1), ...right];
  }
  return [pts[0]!, pts[pts.length - 1]!];
}

function polygonSignedArea(poly: readonly Vec2[]): number {
  let a = 0;
  for (let i = 0; i < poly.length; i++) {
    const [x0, y0] = poly[i]!;
    const [x1, y1] = poly[(i + 1) % poly.length]!;
    a += x0 * y1 - x1 * y0;
  }
  return a * 0.5;
}

/**
 * Extracts closed iso-contours from a binary occupancy field via Marching Squares
 * segment chaining + Ramer–Douglas–Peucker simplification, separating CCW outer hulls
 * from CW interior holes in world meters centered on the blob.
 */
export function extractMarchingSquaresContours(
  field: Uint8Array,
  w: number,
  h: number,
  originPxX: number,
  originPxY: number,
  scaleX: number,
  scaleY: number,
): { outer: Vec2[][]; holes: Vec2[][] } {
  type EdgeSeg = { ax: number; ay: number; bx: number; by: number };
  const segments: EdgeSeg[] = [];

  // Marching squares lookup per 2x2 cell corners (tl, tr, br, bl)
  for (let y = 0; y < h - 1; y++) {
    for (let x = 0; x < w - 1; x++) {
      const tl = field[y * w + x]! ? 8 : 0;
      const tr = field[y * w + x + 1]! ? 4 : 0;
      const br = field[(y + 1) * w + x + 1]! ? 2 : 0;
      const bl = field[(y + 1) * w + x]! ? 1 : 0;
      const mask = tl | tr | br | bl;
      if (mask === 0 || mask === 15) continue;

      const N: [number, number] = [x + 0.5, y];
      const E: [number, number] = [x + 1, y + 0.5];
      const S: [number, number] = [x + 0.5, y + 1];
      const W: [number, number] = [x, y + 0.5];
      const add = (p: [number, number], q: [number, number]) =>
        segments.push({ ax: p[0], ay: p[1], bx: q[0], by: q[1] });

      switch (mask) {
        case 1: add(W, S); break;
        case 2: add(S, E); break;
        case 3: add(W, E); break;
        case 4: add(E, N); break;
        case 5: add(W, N); add(S, E); break;
        case 6: add(S, N); break;
        case 7: add(W, N); break;
        case 8: add(N, W); break;
        case 9: add(N, S); break;
        case 10: add(N, E); add(S, W); break;
        case 11: add(N, E); break;
        case 12: add(E, W); break;
        case 13: add(E, S); break;
        case 14: add(S, W); break;
      }
    }
  }

  const key = (x: number, y: number) => `${Math.round(x * 2)}:${Math.round(y * 2)}`;
  const adj = new Map<string, number[]>();
  segments.forEach((seg, idx) => {
    const k = key(seg.ax, seg.ay);
    const list = adj.get(k);
    if (list) list.push(idx);
    else adj.set(k, [idx]);
  });

  const used = new Uint8Array(segments.length);
  const outer: Vec2[][] = [];
  const holes: Vec2[][] = [];

  for (let i = 0; i < segments.length; i++) {
    if (used[i]) continue;
    const loopPx: Vec2[] = [];
    let cur = i;
    while (cur >= 0 && !used[cur]) {
      used[cur] = 1;
      const s = segments[cur]!;
      loopPx.push([s.ax, s.ay]);
      const nextList = adj.get(key(s.bx, s.by));
      cur = nextList?.find((idx) => !used[idx]) ?? -1;
    }
    if (loopPx.length < 4) continue;
    const worldPts: Vec2[] = loopPx.map(([px, py]) => [
      (px - originPxX) * scaleX,
      -(py - originPxY) * scaleY,
    ]);
    const eps = Math.min(scaleX, scaleY) * 0.75;
    const simplified = rdpSimplify([...worldPts, worldPts[0]!], eps).slice(0, -1);
    if (simplified.length < 3) continue;
    const area = polygonSignedArea(simplified);
    if (Math.abs(area) < scaleX * scaleY * 0.25) continue;
    // Note: Marching Squares traces `omega=1` on the right in Y-down screen space, so after Y-flip:
    //   area < 0 => outer boundary (CW in Y-up -> reverse to CCW!)
    //   area > 0 => interior hole  (CCW in Y-up -> reverse to CW!)
    if (area < 0) {
      outer.push([...simplified].reverse());
    } else {
      holes.push([...simplified].reverse());
    }
  }

  outer.sort((a, b) => Math.abs(polygonSignedArea(b)) - Math.abs(polygonSignedArea(a)));
  return { outer, holes };
}

// ============================================================================
// 5. Watertight Bivariate Poisson-Inflated 2-Manifold Surface & Invariants
// ============================================================================

export function computeManifoldMetrics(
  positions: readonly Vec3[],
  triangles: readonly [number, number, number][],
): ManifoldMetrics {
  const edgeCounts = new Map<string, number>();
  const undirected = new Set<string>();
  let signedVolume6 = 0;
  let area2 = 0;

  for (const [ia, ib, ic] of triangles) {
    const a = positions[ia]!;
    const b = positions[ib]!;
    const c = positions[ic]!;
    // Signed tetrahedron volume * 6 = a . (b x c)
    const cx = b[1] * c[2] - b[2] * c[1];
    const cy = b[2] * c[0] - b[0] * c[2];
    const cz = b[0] * c[1] - b[1] * c[0];
    signedVolume6 += a[0] * cx + a[1] * cy + a[2] * cz;

    const abx = b[0] - a[0], aby = b[1] - a[1], abz = b[2] - a[2];
    const acx = c[0] - a[0], acy = c[1] - a[1], acz = c[2] - a[2];
    const nx = aby * acz - abz * acy;
    const ny = abz * acx - abx * acz;
    const nz = abx * acy - aby * acx;
    area2 += Math.hypot(nx, ny, nz);

    const pairs: [number, number][] = [[ia, ib], [ib, ic], [ic, ia]];
    for (const [u, v] of pairs) {
      const dirKey = `${u}:${v}`;
      edgeCounts.set(dirKey, (edgeCounts.get(dirKey) ?? 0) + 1);
      undirected.add(u < v ? `${u}:${v}` : `${v}:${u}`);
    }
  }

  let boundaryEdges = 0;
  for (const [dirKey, cnt] of edgeCounts) {
    const [u, v] = dirKey.split(":");
    const rev = `${v}:${u}`;
    if (cnt !== 1 || !edgeCounts.has(rev)) boundaryEdges++;
  }

  const V = positions.length;
  const E = undirected.size;
  const F = triangles.length;
  const chi = V - E + F;
  const genus = Math.round((2 - chi) / 2);

  return {
    vertices: V,
    edges: E,
    faces: F,
    boundaryEdges,
    eulerCharacteristic: chi,
    genus,
    signedVolumeM3: Math.abs(signedVolume6) / 6,
    surfaceAreaM2: area2 * 0.5,
    watertight: boundaryEdges === 0 && F >= 4,
  };
}

/**
 * Builds a watertight closed 2-manifold Poisson-inflated mesh from the rasterized
 * Omega mask and Poisson PDE field: z(x, y) = +/- zMax * sqrt(u(x,y) / maxPoisson),
 * plus an open single-sided control surface suitable for `@khr3/cad` `panel` shells.
 */
export function buildPoissonInflatedManifold(
  raster: RasterField,
  originPxX: number,
  originPxY: number,
  scaleX: number,
  scaleY: number,
  zMaxM: number,
): {
  manifold: ManifoldMetrics;
  controlSurface: KhrCadSurfaceSpec;
} {
  const { width: W, height: H, omega, poisson, maxPoisson } = raster;
  const norm = maxPoisson > 1e-9 ? maxPoisson : 1;

  // Coarsen by 2x if large so KhrCadSurfaceSpec stays compact and fast
  const stride = W * H > 2400 ? 2 : 1;
  const gw = Math.ceil(W / stride);
  const gh = Math.ceil(H / stride);

  const active = new Uint8Array(gw * gh);
  const zGrid = new Float64Array(gw * gh);
  for (let cy = 0; cy < gh; cy++) {
    for (let cx = 0; cx < gw; cx++) {
      const px = Math.min(W - 1, cx * stride);
      const py = Math.min(H - 1, cy * stride);
      const idx = py * W + px;
      if (omega[idx]) {
        active[cy * gw + cx] = 1;
        zGrid[cy * gw + cx] = zMaxM * Math.sqrt(Math.max(0, poisson[idx]!) / norm);
      }
    }
  }

  const activeQuad = (qx: number, qy: number): boolean =>
    qx >= 0 &&
    qy >= 0 &&
    qx < gw - 1 &&
    qy < gh - 1 &&
    Boolean(
      active[qy * gw + qx]! &&
      active[qy * gw + qx + 1]! &&
      active[(qy + 1) * gw + qx]! &&
      active[(qy + 1) * gw + qx + 1]!,
    );

  // If a grid vertex is pinched between two diagonally-opposite active quads (`1,0 / 0,1`),
  // split/mark touched vertices cleanly: front (+Z) and back (-Z) surfaces get distinct vertex
  // indices, and every boundary grid edge between an active quad and an inactive quad gets
  // a vertical skirt quad so the closed mesh is strictly watertight 2-manifold (`boundaryEdges === 0`).
  const quadTouch = new Uint8Array(gw * gh);
  for (let qy = 0; qy < gh - 1; qy++) {
    for (let qx = 0; qx < gw - 1; qx++) {
      if (!activeQuad(qx, qy)) continue;
      quadTouch[qy * gw + qx]!++;
      quadTouch[qy * gw + qx + 1]!++;
      quadTouch[(qy + 1) * gw + qx]!++;
      quadTouch[(qy + 1) * gw + qx + 1]!++;
    }
  }

  const frontIdx = new Int32Array(gw * gh).fill(-1);
  const backIdx = new Int32Array(gw * gh).fill(-1);
  const positions: Vec3[] = [];
  const triangles: [number, number, number][] = [];

  // Open single-sided positive surface (for KhrCadSurfaceSpec panel if needed)
  const surfIdx = new Int32Array(gw * gh).fill(-1);
  const surfPos: KhrCadVec3Expr[] = [];
  const surfTris: [number, number, number][] = [];

  const rimHalfLip = Math.max(1e-4, Math.min(scaleX, scaleY) * stride * 0.15);

  for (let gy = 0; gy < gh; gy++) {
    for (let gx = 0; gx < gw; gx++) {
      const k = gy * gw + gx;
      const touch = quadTouch[k]!;
      if (touch === 0) continue;
      const wx = (gx * stride - originPxX) * scaleX;
      const wy = -(gy * stride - originPxY) * scaleY;
      const z = touch < 4 ? rimHalfLip : Math.max(rimHalfLip * 2, zGrid[k]!);

      surfIdx[k] = surfPos.length;
      surfPos.push([Number(wx.toFixed(5)), Number(wy.toFixed(5)), Number(z.toFixed(5))]);

      frontIdx[k] = positions.length;
      positions.push([wx, wy, z]);
      backIdx[k] = positions.length;
      positions.push([wx, wy, -z]);
    }
  }

  const addSkirt = (kA: number, kB: number) => {
    const fA = frontIdx[kA]!;
    const fB = frontIdx[kB]!;
    const bA = backIdx[kA]!;
    const bB = backIdx[kB]!;
    triangles.push([fA, bA, bB], [fA, bB, fB]);
  };

  for (let qy = 0; qy < gh - 1; qy++) {
    for (let qx = 0; qx < gw - 1; qx++) {
      if (!activeQuad(qx, qy)) continue;
      const k00 = qy * gw + qx;
      const k10 = k00 + 1;
      const k01 = k00 + gw;
      const k11 = k01 + 1;

      // Front (+Z) CCW
      const f00 = frontIdx[k00]!, f10 = frontIdx[k10]!, f01 = frontIdx[k01]!, f11 = frontIdx[k11]!;
      triangles.push([f00, f01, f11], [f00, f11, f10]);

      const s00 = surfIdx[k00]!, s10 = surfIdx[k10]!, s01 = surfIdx[k01]!, s11 = surfIdx[k11]!;
      surfTris.push([s00, s01, s11], [s00, s11, s10]);

      // Back (-Z) CW from +Z (outward -Z)
      const b00 = backIdx[k00]!, b10 = backIdx[k10]!, b01 = backIdx[k01]!, b11 = backIdx[k11]!;
      triangles.push([b00, b11, b01], [b00, b10, b11]);

      // Stitch perimeter skirt along any of the 4 quad edges bordering an inactive quad
      // Front CCW edge order around quad is: k00->k01 (left), k01->k11 (bottom), k11->k10 (right), k10->k00 (top)
      if (!activeQuad(qx - 1, qy)) addSkirt(k00, k01);
      if (!activeQuad(qx, qy + 1)) addSkirt(k01, k11);
      if (!activeQuad(qx + 1, qy)) addSkirt(k11, k10);
      if (!activeQuad(qx, qy - 1)) addSkirt(k10, k00);
    }
  }

  const manifold = computeManifoldMetrics(positions, triangles);
  const controlSurface: KhrCadSurfaceSpec = {
    positions: surfPos,
    triangles: surfTris,
    faceTags: surfTris.map(() => "poisson_shell"),
    minCos: 0.25,
  };
  return { manifold, controlSurface };
}

// ============================================================================
// 6. Topological ASCII+Emoji Segmentation & Kinetic Graph Compiler
// ============================================================================

interface CellToken {
  x: number;
  y: number;
  ch: string;
}

interface RawBlob {
  id: string;
  role: Asc2KhrComponentReport["kind"];
  cells: CellToken[];
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
  words: string[];
  emoji?: { glyph: string; def: DrawingMacro; x: number; y: number };
  jointGlyph?: "o" | "0" | "O" | "@" | "~" | "<->" | "[=]";
  hasBreakaway: boolean;
}

const WHEEL_CHARS = new Set(["o", "0", "@"]);
const FRAME_CHARS = new Set([..."+-|/=\\()<>[]{}'\".,_*#@~"]);

function isStructuralInk(ch: string): boolean {
  return FRAME_CHARS.has(ch) || WHEEL_CHARS.has(ch) || ch === "O" || ch === "!";
}

const COLOR_TAGS: Record<string, string> = {
  OSHA: "#ffb800",
  CAUTION: "#eab308",
  DUCK: "#ffd84d",
  KOALA: "#93a1b5",
  FIRE: "#ef4444",
  STEEL: "#94a3b8",
  CARBON: "#1e293b",
  GOLD: "#f59e0b",
  PINK: "#ff2d95",
};

export function createDrawingCompiler(library: Library = {}) {
  function lookupEmojiMacro(grapheme: string): DrawingMacro | undefined {
    if (Object.hasOwn(library, grapheme)) return library[grapheme];
    const stripped = grapheme.replace(/\uFE0F/g, "");
    return Object.hasOwn(library, stripped) ? library[stripped] : undefined;
  }

  /**
   * Expands every recognized emoji grapheme in an ASCII diagram into its pre-made
   * multi-line ASCII character macro, so any emoji drawing also has a pure-ASCII twin.
   */
  function expandEmojiMacrosToAscii(src: string): string {
    const lines = src.replace(/\r/g, "").split("\n");
    const out: string[] = [];
    for (const line of lines) {
      const tokens = splitGraphemes(line);
      const hasMacro = tokens.some((g) => lookupEmojiMacro(g) !== undefined);
      if (!hasMacro) {
        out.push(line);
        continue;
      }
      const maxH = Math.max(1, ...tokens.map((g) => lookupEmojiMacro(g)?.ascii.length ?? 1));
      const subRows = Array.from({ length: maxH }, () => "");
      for (const g of tokens) {
        const m = lookupEmojiMacro(g);
        if (!m) {
          for (let r = 0; r < maxH; r++) {
            subRows[r] += r === maxH - 1 ? g : " ";
          }
        } else {
          const w = Math.max(...m.ascii.map((row) => row.length));
          const offset = maxH - m.ascii.length;
          for (let r = 0; r < maxH; r++) {
            const rowText = r >= offset ? m.ascii[r - offset]! : "";
            subRows[r] += rowText.padEnd(w, " ");
          }
        }
      }
      out.push(...subRows.map((r) => r.trimEnd()));
    }
    return out.join("\n");
  }
  /**
   * Compiles arbitrary 2D ASCII + Emoji art into a parametric, physics-ready
   * `KhrCadDocument` plus detailed differential-geometry and kinematic diagnostics.
   */
  function compileAsc2KhrWithReport(
    source: string,
    options: Asc2KhrOptions = {},
  ): Asc2KhrReport {
    const cellW = options.cellWidthM ?? 0.12;
    const cellH = options.cellHeightM ?? 0.14;
    const S = options.supersample ?? 5;
    const inflationRatio = options.inflationRatio ?? 0.65;
    const poissonMaxIters = options.poissonMaxIters ?? 220;

    const rawLines = source.replace(/\r/g, "").split("\n");
    const H = rawLines.length;
    const graphemeLines = rawLines.map(splitGraphemes);
    const W = Math.max(1, ...graphemeLines.map((row) => row.length));

    // Build normalized 2D grapheme grid
    const grid: string[][] = graphemeLines.map((row) => {
      const padded = [...row];
      while (padded.length < W) padded.push(" ");
      return padded;
    });

    // 1. Parse right-margin / header parametric declarations (`PARAM_ID: 0.42m`)
    const params: KhrCadParam[] = [];
    const seenParamIds = new Set<string>();
    for (let r = 0; r < H; r++) {
      const lineText = rawLines[r]!;
      const match = lineText.match(/(?:^#|\s{3,})([A-Z][A-Z0-9_]{1,31})\s*:\s*(-?\d+(?:\.\d+)?)(m|deg|rad\/s|hz)?\s*$/i);
      if (!match) continue;
      const rawId = match[1]!.toLowerCase();
      if (seenParamIds.has(rawId)) continue;
      seenParamIds.add(rawId);
      const val = Number(match[2]);
      const unitRaw = match[3]?.toLowerCase();
      params.push({
        id: rawId,
        label: match[1]!,
        unit: unitRaw === "hz" ? "Hz" :
          unitRaw === "deg" || unitRaw === "rad/s" || unitRaw === "m" ? unitRaw :
          /drive|vel|hz/.test(rawId) ? "rad/s" : rawId.includes("wheel") ? "m" : "ratio",
        default: val,
        min: val >= 0 ? Math.max(0, Number((val * 0.25).toFixed(3))) : val * 2,
        max: val > 0 ? Number((val * 3).toFixed(3)) : 10,
        step: Math.abs(val) >= 1 ? 0.1 : 0.01,
      });
      // Erase margin parameter text from geometry grid so it isn't rasterized as solid ink
      const cutCol = splitGraphemes(lineText.slice(0, match.index ?? lineText.length)).length;
      for (let c = cutCol; c < W; c++) grid[r]![c] = " ";
    }

    // 2. Extract inline emoji macros first and replace them with structural bridge '_'
    // if horizontally flanked by structural link characters (e.g. `|o_🐨_0|`)!
    const emojiStamps: { glyph: string; def: DrawingMacro; x: number; y: number }[] = [];
    const emojiMacrosUsed: string[] = [];
    for (let r = 0; r < H; r++) {
      for (let c = 0; c < W; c++) {
        const g = grid[r]![c]!;
        const macro = lookupEmojiMacro(g);
        if (!macro) continue;
        emojiStamps.push({ glyph: g, def: macro, x: c, y: r });
        if (!emojiMacrosUsed.includes(`${g} (${macro.name})`)) {
          emojiMacrosUsed.push(`${g} (${macro.name})`);
        }
        const left = c > 0 ? grid[r]![c - 1]! : " ";
        const right = c + 1 < W ? grid[r]![c + 1]! : " ";
        const below = r + 1 < H ? grid[r + 1]![c]! : " ";
        const hasBridge =
          isStructuralInk(left) || isStructuralInk(right) || isStructuralInk(below);
        grid[r]![c] = hasBridge ? "_" : " ";
      }
    }

    // 3. Pre-tag horizontal ground/floor `===` lines so resting bodies on the row above
    // never fuse into the fixed ground slab during 8-connected segmentation.
    const isGroundRow = new Uint8Array(H);
    const isGroundCell = Array.from({ length: H }, () => new Uint8Array(W));
    for (let r = 0; r < H; r++) {
      let run = 0;
      for (let c = 0; c < W; c++) {
        if (grid[r]![c] === "=") {
          if (++run >= 3) isGroundRow[r] = 1;
        } else {
          run = 0;
        }
      }
      if (isGroundRow[r]) {
        for (let c = 0; c < W; c++) {
          if (grid[r]![c] === "=") isGroundCell[r]![c] = 1;
        }
      }
    }
    // Also include banner interiors sandwiched directly between two `===` rows (`|| CAUTION ||`)
    for (let r = 1; r < H - 1; r++) {
      if (isGroundRow[r - 1] && isGroundRow[r + 1]) {
        for (let c = 0; c < W; c++) {
          if (grid[r]![c] !== " ") isGroundCell[r]![c] = 1;
        }
      }
    }

    // Identify kinematic wheel/rotor tokens (`o`, `0`, `@`) that act as distinct rotating bodies
    // when attached to or bridging structural links (like `|o_🐨_0|`), vs internal eye details inside domes
    const visited = Array.from({ length: H }, () => new Uint8Array(W));
    const blobs: RawBlob[] = [];

    const isStandaloneWheelOrRotor = (x: number, y: number): boolean => {
      if (isGroundCell[y]![x]) return false;
      const ch = grid[y]![x]!;
      if (!WHEEL_CHARS.has(ch)) return false;
      // Check if inside a tight enclosed dome text span (letters immediately left/right)
      const l = x > 0 ? grid[y]![x - 1]! : " ";
      const r = x + 1 < W ? grid[y]![x + 1]! : " ";
      if (/[A-Za-z]/.test(l) && !WHEEL_CHARS.has(l)) return false;
      if (/[A-Za-z]/.test(r) && !WHEEL_CHARS.has(r)) return false;
      return true;
    };

    for (let r = 0; r < H; r++) {
      for (let c = 0; c < W; c++) {
        const ch = grid[r]![c]!;
        if (visited[r]![c] || ch === " ") continue;

        if (isGroundCell[r]![c]) {
          const gQueue: [number, number][] = [[c, r]];
          visited[r]![c] = 1;
          const cells: CellToken[] = [];
          let minX = c, maxX = c, minY = r, maxY = r;
          while (gQueue.length) {
            const [x, y] = gQueue.pop()!;
            cells.push({ x, y, ch: grid[y]![x]! });
            minX = Math.min(minX, x);
            maxX = Math.max(maxX, x);
            minY = Math.min(minY, y);
            maxY = Math.max(maxY, y);
            for (let dy = -1; dy <= 1; dy++) {
              for (let dx = -1; dx <= 1; dx++) {
                const nx = x + dx, ny = y + dy;
                if (nx >= 0 && nx < W && ny >= 0 && ny < H && !visited[ny]![nx] && isGroundCell[ny]![nx]) {
                  visited[ny]![nx] = 1;
                  gQueue.push([nx, ny]);
                }
              }
            }
          }
          blobs.push({
            id: `ground_${blobs.length}`,
            role: "ground",
            cells,
            minX,
            maxX,
            minY,
            maxY,
            words: ["GROUND"],
            hasBreakaway: false,
          });
          continue;
        }

        // Isolate wheel / rotor glyphs as their own hinged dynamic bodies!
        if (isStandaloneWheelOrRotor(c, r)) {
          visited[r]![c] = 1;
          const hasBreakaway =
            (c > 0 && grid[r]![c - 1] === "!") || (c + 1 < W && grid[r]![c + 1] === "!");
          blobs.push({
            id: `${ch === "@" ? "motor" : "wheel"}_${blobs.length}`,
            role: ch === "@" ? "rotor" : "wheel",
            cells: [{ x: c, y: r, ch }],
            minX: c,
            maxX: c,
            minY: r,
            maxY: r,
            words: [],
            jointGlyph: ch as "o" | "0" | "@",
            hasBreakaway,
          });
          continue;
        }

        if (!isStructuralInk(ch) && !/[A-Za-z0-9]/.test(ch)) continue;

        // 8-connected flood-fill of structural component (stopping at wheel tokens!)
        const queue: [number, number][] = [[c, r]];
        visited[r]![c] = 1;
        const cells: CellToken[] = [];
        let minX = c, maxX = c, minY = r, maxY = r;
        let hasBreakaway = false;
        let eqRunMax = 0;

        while (queue.length) {
          const [x, y] = queue.pop()!;
          const cur = grid[y]![x]!;
          if (cur === "!") hasBreakaway = true;
          cells.push({ x, y, ch: cur });
          minX = Math.min(minX, x);
          maxX = Math.max(maxX, x);
          minY = Math.min(minY, y);
          maxY = Math.max(maxY, y);

          for (let dy = -1; dy <= 1; dy++) {
            for (let dx = -1; dx <= 1; dx++) {
              const nx = x + dx;
              const ny = y + dy;
              if (nx < 0 || nx >= W || ny < 0 || ny >= H || visited[ny]![nx]) continue;
              if (isGroundCell[ny]![nx]) continue;
              const nb = grid[ny]![nx]!;
              if (nb === " ") continue;
              // Allow chassis flood-fill to bridge horizontally across wheel/rotor axles (`|o_🐨_0|`)
              if (isStandaloneWheelOrRotor(nx, ny)) {
                const bx = nx + dx;
                if (dx !== 0 && dy === 0 && bx >= 0 && bx < W && !visited[ny]![bx]) {
                  const across = grid[ny]![bx]!;
                  if (across !== " " && !isStandaloneWheelOrRotor(bx, ny)) {
                    visited[ny]![bx] = 1;
                    queue.push([bx, ny]);
                  }
                }
                continue;
              }
              visited[ny]![nx] = 1;
              queue.push([nx, ny]);
            }
          }
        }

        // Scan words & semantic markers inside component bounding box
        const words: string[] = [];
        for (let y = minY; y <= maxY; y++) {
          let eqRun = 0;
          let rowWord = "";
          for (let x = minX; x <= maxX; x++) {
            const v = grid[y]![x]!;
            if (v === "=") {
              eqRun++;
              if (eqRun > eqRunMax) eqRunMax = eqRun;
            } else {
              eqRun = 0;
            }
            rowWord += /[A-Za-z]/.test(v) ? v : " ";
          }
          for (const w of rowWord.match(/[A-Za-z]{2,}/g) ?? []) words.push(w.toUpperCase());
        }

        const spanW = maxX - minX + 1;
        const spanH = maxY - minY + 1;
        const topChars = grid[minY]!.slice(minX, maxX + 1).join("");
        const isGround =
          eqRunMax >= 4 ||
          words.includes("GROUND") ||
          words.includes("FLOOR") ||
          words.includes("CAUTION");
        const isDome =
          !isGround &&
          spanW >= 4 &&
          spanH >= 3 &&
          !topChars.includes("+") &&
          (topChars.includes('""') || topChars.includes(".-") || words.includes("OSHA"));

        let role: Asc2KhrComponentReport["kind"] = "strut";
        if (isGround) role = "ground";
        else if (isDome) role = "dome";
        else if (spanW >= 3 && spanH >= 3) role = "perforated_frame";
        else if (spanW >= 4 && spanH >= 2) role = "organic_inflated";

        const tag = words[0]?.toLowerCase();
        blobs.push({
          id: tag ? `${tag}_${blobs.length}` : `${role}_${blobs.length}`,
          role,
          cells,
          minX,
          maxX,
          minY,
          maxY,
          words,
          hasBreakaway,
        });
      }
    }

    // Add emoji macro bodies as first-class blobs anchored at their exact (x, y) cells
    for (const stamp of emojiStamps) {
      blobs.push({
        id: `${stamp.def.name}_${blobs.length}`,
        role: "emoji_macro",
        cells: [{ x: stamp.x, y: stamp.y, ch: stamp.glyph }],
        minX: stamp.x,
        maxX: stamp.x,
        minY: stamp.y,
        maxY: stamp.y,
        words: [stamp.def.name.toUpperCase()],
        emoji: stamp,
        hasBreakaway: false,
      });
    }

    // 4. Lower every blob through the Hard-Math Geometry + Surface/Profile pipeline
    const centerCol = (W - 1) * 0.5;
    const centerRow = (H - 1) * 0.5;
    const toWorldX = (gx: number) => (gx - centerCol) * cellW;
    const toWorldY = (gy: number) => (centerRow - gy) * cellH;

    const surfaces: Record<string, KhrCadSurfaceSpec> = {};
    const bodies: KhrCadBodySpec[] = [];
    const componentReports: Asc2KhrComponentReport[] = [];

    const frameParamDrive = params.find((p) => p.id.includes("drive") || p.id.includes("hz") || p.id.includes("vel"));
    const frameParamWheelR = params.find((p) => p.id.includes("wheel"));

    // Find structural bodies for joint attachment
    const structuralBlobs = blobs.filter(
      (b) => b.role !== "wheel" && b.role !== "rotor" && b.role !== "emoji_macro" && b.role !== "ground",
    );
    const primaryChassis = structuralBlobs[0] ?? blobs.find((b) => b.role !== "ground");

    let revoluteJoints = 0;
    let prismaticJoints = 0;
    let sphericalJoints = 0;
    let fixedJoints = 0;
    let totalSignedVolumeM3 = 0;
    let watertightComponents = 0;
    let totalHoleContours = 0;

    for (const b of blobs) {
      const bwCells = b.maxX - b.minX + 1;
      const bhCells = b.maxY - b.minY + 1;
      const cx = (b.minX + b.maxX) * 0.5;
      const cy = (b.minY + b.maxY) * 0.5;
      const wx = toWorldX(cx);
      const wy = toWorldY(cy);
      const widthM = Math.max(cellW * 0.5, bwCells * cellW);
      const heightM = Math.max(cellH * 0.5, bhCells * cellH);

      const matchedColor =
        b.words.map((w) => COLOR_TAGS[w]).find(Boolean) ??
        (b.role === "ground" ? "#334155" : b.role === "dome" ? "#ffb800" : "#64748b");

      const solids: KhrCadSolid[] = [];
      let joint: KhrCadJointSpec | undefined;
      let manifold: ManifoldMetrics | undefined;
      let holeCount = 0;
      let maxEdtRadiusM = 0;
      let maxPoissonZ = 0;
      let contourVertices = 0;

      if (b.role === "wheel" || b.role === "rotor") {
        const baseScale = b.jointGlyph === "o" ? 0.65 : b.jointGlyph === "@" ? 0.95 : 0.9;
        const radiusExpr = frameParamWheelR ? `$${frameParamWheelR.id}` : Number((cellW * baseScale).toFixed(4));
        const radiusNum = cellW * baseScale;
        maxEdtRadiusM = radiusNum;
        solids.push({
          kind: "cylinder",
          name: "tire",
          height: cellW * 0.72,
          radiusBottom: radiusExpr,
          radiusTop: radiusExpr,
          quat: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
          color: b.role === "rotor" ? "#f59e0b" : "#1e293b",
          roughness: 0.8,
        });
        solids.push({
          kind: "cylinder",
          name: "hub",
          height: cellW * 0.78,
          radiusBottom: radiusNum * 0.45,
          radiusTop: radiusNum * 0.45,
          quat: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
          color: "#cbd5e1",
          metalness: 0.7,
        });
        if (primaryChassis && primaryChassis.id !== b.id) {
          revoluteJoints++;
          joint = {
            parent: primaryChassis.id,
            kind: "revolute",
            enableCollision: false,
            anchor: {
              worldPivot: [wx, wy, 0],
              worldAxis: [0, 0, 1],
            },
            drive: {
              velocityTarget:
                b.role === "rotor" || frameParamDrive
                  ? frameParamDrive
                    ? frameParamDrive.unit === "Hz" ? `tau * rad(1) * $${frameParamDrive.id}` : `$${frameParamDrive.id}`
                    : 6.0
                  : 4.0,
              maxForce: 40,
            },
            ...(b.hasBreakaway ? { breakaway: { maxForceN: 450, maxTorqueNm: 120 } } : {}),
          };
        }
      } else if (b.role === "emoji_macro" && b.emoji) {
        const def = b.emoji.def;
        const macroScale = cellW * 1.15;
        maxEdtRadiusM = macroScale;
        solids.push(...def.solids(macroScale));
        if (primaryChassis && primaryChassis.id !== b.id) {
          const useRevolute = def.jointKind === "revolute";
          if (useRevolute) revoluteJoints++;
          else fixedJoints++;
          joint = {
            parent: primaryChassis.id,
            kind: useRevolute ? "revolute" : "fixed",
            enableCollision: false,
            anchor: {
              worldPivot: [wx, wy - cellH * 0.15, 0],
              worldAxis: [0, 0, 1],
            },
            ...(useRevolute
              ? {
                  rangeDeg: def.role === "rotor" ? null : [-25, 25],
                  drive:
                    def.driveVel !== undefined
                      ? { velocityTarget: def.driveVel, maxForce: 30 }
                      : { positionTargetDeg: 0, stiffness: 18, damping: 2.5 },
                }
              : {}),
          };
        }
      } else if (b.role === "ground") {
        solids.push({
          kind: "box",
          name: "floor_slab",
          size: [widthM, heightM, Math.max(cellW * 4, widthM * 0.35)],
          color: matchedColor,
          roughness: 0.9,
        });
      } else if (b.role === "dome") {
        // Analyze with exact EDT + Poisson PDE + 360-deg revolved profile!
        const raster = analyzeAsciiShapeField(b.cells, b.minX, b.minY, bwCells, bhCells, S, poissonMaxIters, true);
        const scaleX = cellW / S;
        const scaleY = cellH / S;
        maxEdtRadiusM = raster.maxEdt * Math.min(scaleX, scaleY);
        maxPoissonZ = Math.min(widthM * 0.45, Math.max(cellW * 0.5, maxEdtRadiusM * inflationRatio));
        const pad = 2 * S;
        const { manifold: mMetrics } = buildPoissonInflatedManifold(
          raster,
          pad + (bwCells * S) * 0.5,
          pad + (bhCells * S) * 0.5,
          scaleX,
          scaleY,
          maxPoissonZ,
        );
        manifold = mMetrics;
        if (manifold.watertight) watertightComponents++;
        totalSignedVolumeM3 += manifold.signedVolumeM3;

        const rOuter = widthM * 0.5;
        solids.push({
          kind: "revolve",
          name: "revolved_dome",
          segments: 28,
          color: matchedColor,
          roughness: 0.4,
          profile: [
            [0, heightM * 0.5],
            [rOuter * 0.78, heightM * 0.42],
            [rOuter * 0.94, -heightM * 0.32],
            [rOuter * 1.15, -heightM * 0.5],
            [rOuter * 0.82, -heightM * 0.5],
            [rOuter * 0.74, heightM * 0.3],
            [0, heightM * 0.36],
          ],
        });
      } else {
        // Run full EDT + Poisson PDE + Marching Squares contour extraction (with hole perforation!)
        const fillInterior = b.role !== "perforated_frame";
        const raster = analyzeAsciiShapeField(
          b.cells,
          b.minX,
          b.minY,
          bwCells,
          bhCells,
          S,
          poissonMaxIters,
          fillInterior,
        );
        const scaleX = cellW / S;
        const scaleY = cellH / S;
        const padPx = 2 * S;
        const originPxX = padPx + bwCells * S * 0.5;
        const originPxY = padPx + bhCells * S * 0.5;

        maxEdtRadiusM = raster.maxEdt * Math.min(scaleX, scaleY);
        maxPoissonZ = Math.min(
          Math.max(cellW, cellH) * 1.2,
          Math.max(cellW * 0.45, maxEdtRadiusM * inflationRatio),
        );
        const { manifold: mMetrics, controlSurface } = buildPoissonInflatedManifold(
          raster,
          originPxX,
          originPxY,
          scaleX,
          scaleY,
          maxPoissonZ,
        );
        manifold = mMetrics;
        if (manifold.watertight) watertightComponents++;
        totalSignedVolumeM3 += manifold.signedVolumeM3;

        const contours = extractMarchingSquaresContours(
          raster.omega,
          raster.width,
          raster.height,
          originPxX,
          originPxY,
          scaleX,
          scaleY,
        );
        holeCount = Math.max(raster.holeCount, contours.holes.length);
        totalHoleContours += holeCount;

        if (contours.outer.length > 0 && contours.outer[0]!.length >= 3) {
          const depth = Math.max(cellW * 0.9, maxPoissonZ * 1.35);
          contours.outer.forEach((outerPoly, outerIdx) => {
            if (outerPoly.length < 3) return;
            contourVertices += outerPoly.length;
            const outlineExpr: KhrCadVec2Expr[] = outerPoly.map(([x, y]) => [
              Number(x.toFixed(4)),
              Number(y.toFixed(4)),
            ]);
            if (outerIdx === 0 && contours.holes.length > 0) {
              contourVertices += contours.holes.reduce((acc, h) => acc + h.length, 0);
              solids.push({
                kind: "profile",
                name: "perforated_mesh",
                depth,
                color: matchedColor,
                roughness: 0.45,
                profile: {
                  kind: "perforated",
                  outline: outlineExpr,
                  holes: contours.holes.map((hole) =>
                    hole.map(([x, y]): KhrCadVec2Expr => [Number(x.toFixed(4)), Number(y.toFixed(4))]),
                  ),
                },
              });
            } else {
              solids.push({
                kind: "profile",
                name: `contour_solid_${outerIdx}`,
                depth,
                color: matchedColor,
                roughness: 0.5,
                profile: {
                  kind: "polygon",
                  outline: outlineExpr,
                },
              });
            }
          });
        } else if (controlSurface.triangles.length > 0) {
          // Fallback to mitered Poisson control-surface panel shell if Marching Squares missed thin struts
          const surfId = `${b.id}_surf`;
          surfaces[surfId] = controlSurface;
          solids.push({
            kind: "panel",
            name: "poisson_panel",
            surface: surfId,
            tag: "poisson_shell",
            thickness: Math.max(cellW * 0.35, maxPoissonZ * 0.5),
            color: matchedColor,
          });
        } else {
          solids.push({
            kind: "box",
            name: "strut_box",
            size: [widthM, heightM, cellW * 0.9],
            color: matchedColor,
          });
        }

        // Check for internal kinematic markers (`~` spherical, `<->` prismatic)
        const textRow = b.cells.map((c) => c.ch).join("");
        if (textRow.includes("~") && primaryChassis && primaryChassis.id !== b.id) {
          sphericalJoints++;
          joint = {
            parent: primaryChassis.id,
            kind: "spherical",
            anchor: { worldPivot: [wx, wy, 0], worldAxis: [0, 0, 1] },
          };
        } else if (textRow.includes("<->") && primaryChassis && primaryChassis.id !== b.id) {
          prismaticJoints++;
          joint = {
            parent: primaryChassis.id,
            kind: "prismatic",
            anchor: { worldPivot: [wx, wy, 0], worldAxis: [1, 0, 0] },
            range: [-widthM * 0.5, widthM * 0.5],
          };
        }
      }

      // Offset emoji slightly forward (+Z) when riding on top of a chassis (`|o_🐨_0|`)
      const wz = b.role === "emoji_macro" ? cellW * 0.12 : 0;

      bodies.push({
        id: b.id,
        at: [Number(wx.toFixed(4)), Number(wy.toFixed(4)), wz],
        motion: b.role === "ground" ? "fixed" : "dynamic",
        colliderMaterial:
          b.role === "ground"
            ? { friction: 0.95, restitution: 0.05 }
            : b.role === "wheel"
              ? { friction: 1.1, restitution: 0.15 }
              : { friction: 0.6, restitution: 0.2 },
        solids,
        ...(joint ? { joint } : {}),
      });

      componentReports.push({
        id: b.id,
        kind: b.role,
        cellCount: b.cells.length,
        holeCount,
        maxEdtRadiusM: Number(maxEdtRadiusM.toFixed(4)),
        maxPoissonZ: Number(maxPoissonZ.toFixed(4)),
        contourVertices,
        ...(manifold ? { manifold } : {}),
      });
    }

    // Fallback empty guard so blank input produces a valid 1-body KHR doc instead of throwing
    if (bodies.length === 0) {
      bodies.push({
        id: "empty_marker",
        motion: "dynamic",
        solids: [{ kind: "box", size: [cellW, cellH, cellW], color: "#64748b" }],
      });
    }

    const fixedBodies = bodies.filter((b) => b.motion === "fixed").length;
    const dynamicBodies = bodies.length - fixedBodies;
    const j1 = revoluteJoints + prismaticJoints;
    const j2 = sphericalJoints;
    // Planar Grübler–Kutzbach mobility: M = 3(L - 1) - 2*J1 - J2 (taking fixed ground bodies as 1 ground link when present)
    const linkCount = Math.max(1, dynamicBodies + (fixedBodies > 0 ? 1 : 0));
    const grublerMobilityDof = 3 * (linkCount - 1) - 2 * j1 - j2;

    const document: KhrCadDocument = {
      name: options.name ?? (emojiMacrosUsed.length ? "asc2khr_emoji_machine" : "asc2khr_blueprint"),
      ...(params.length ? { params } : {}),
      ...(Object.keys(surfaces).length ? { surfaces } : {}),
      bodies,
    };

    return {
      document,
      expandedAscii: expandEmojiMacrosToAscii(source),
      emojiMacrosUsed,
      components: componentReports,
      kinematics: {
        totalBodies: bodies.length,
        fixedBodies,
        dynamicBodies,
        revoluteJoints,
        prismaticJoints,
        sphericalJoints,
        fixedJoints,
        grublerMobilityDof,
      },
      mathSummary: {
        totalSignedVolumeM3: Number(totalSignedVolumeM3.toFixed(6)),
        watertightComponents,
        totalHoleContours,
      },
    };
  }

  function compileAsc2Khr(source: string, options: Asc2KhrOptions = {}): KhrCadDocument {
    return compileAsc2KhrWithReport(source, options).document;
  }

  return { compileAsc2Khr, compileAsc2KhrWithReport, expandEmojiMacrosToAscii };
}
